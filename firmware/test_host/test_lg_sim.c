// Host tests for lg_sim, the model of the Alutech LG-800 drive, against the operator manual facts
// (spec, section "Привод Alutech Levigato LG-800") and the named variants of what the manual does not say.
// Every time is relative to g_t0; the whole file runs from t0 = 0 and from just before the uint32_t wrap.
#include <stdbool.h>
#include <stdint.h>

#include "lg_sim.h"
#include "minitest.h"

#define STEP_MS 10u
#define PULSE_MS 500u

static uint32_t g_t0;

typedef struct {
    lg_sim_t s;
    uint32_t now;  /* absolute time of the last call into the model */
} rig_t;

// Round numbers so positions are easy to compute: opening 100 permille/s, closing 1000/12 permille/s.
static lg_sim_config_t test_config(void)
{
    lg_sim_config_t c;
    lg_sim_default_config(&c);
    c.open_ms = 10000u;
    c.close_ms = 12000u;
    c.delay_ms = 2000u;
    c.autoclose_ms = 0u;
    c.reverse_pause_ms = 1000u;
    c.closed_zone_permille = 20u;
    c.open_zone_permille = 20u;
    c.soft_stop_permille = 0u;
    c.delay_pulse = LG_DELAY_PULSE_STOPS;
    c.pause_pulse = LG_PAUSE_PULSE_CLOSES;
    c.power_up = LG_POWER_UP_OPENS;
    c.homing = LG_HOMING_SAME;
    c.after_open_stop = LG_AFTER_OPEN_STOP_CLOSES;
    c.photocell_start = LG_PHOTOCELL_START_REFUSED;
    c.delay_before_reverse = false;
    return c;
}

static void rig_start(rig_t *r, const lg_sim_config_t *c, int32_t position_permille)
{
    r->now = g_t0;
    lg_sim_init(&r->s, c, position_permille, r->now);
}

// Ticks the model every STEP_MS, like the 10 ms loop of the test bench and the closed-loop test.
static void run_ms(rig_t *r, uint32_t ms)
{
    while (ms > 0u) {
        const uint32_t step = ms < STEP_MS ? ms : STEP_MS;
        r->now += step;
        lg_sim_tick(&r->s, r->now);
        ms -= step;
    }
}

// Runs the model until rel_ms after g_t0.
static void run_to(rig_t *r, uint32_t rel_ms)
{
    run_ms(r, (g_t0 + rel_ms) - r->now);
}

// Closes SBS for len_ms, as the relay, a remote or the wall button does.
static void close_sbs(rig_t *r, uint32_t len_ms)
{
    lg_sim_set_sbs(&r->s, true, r->now);
    run_ms(r, len_ms);
    lg_sim_set_sbs(&r->s, false, r->now);
}

// One relay pulse: SBS closed for PULSE_MS; the drive acts on the closing edge.
static void press(rig_t *r)
{
    close_sbs(r, PULSE_MS);
}

static int32_t pos(const rig_t *r)
{
    return lg_sim_position_permille(&r->s);
}

static void test_default_config_follows_the_manual(void)
{
    lg_sim_config_t c;
    lg_sim_default_config(&c);
    CHECK(c.open_ms == 30000u);
    // Closing is about 20 % slower than opening (manual p. 30).
    CHECK(c.close_ms == 36000u);
    CHECK(c.close_ms * 10u == c.open_ms * 12u);
    // P8-f2 delay before movement, top of 0..10 s (spec default D).
    CHECK(c.delay_ms == 10000u);
    // P4 auto-close is off by default (manual p. 30).
    CHECK(c.autoclose_ms == 0u);
    CHECK(c.closed_zone_permille > 0u && c.closed_zone_permille < 100u);
    CHECK(c.open_zone_permille > 0u && c.open_zone_permille < 100u);
    // The manual's SBS sequence: after a stop while opening the next step closes.
    CHECK(c.after_open_stop == LG_AFTER_OPEN_STOP_CLOSES);
}

static void test_sbs_sequence_open_stop_close_stop(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    CHECK(pos(&r) == 0);
    CHECK(!lg_sim_moving(&r.s));

    press(&r);  // OPEN: pulse at 0, motor from 2000
    run_to(&r, 5000);
    CHECK(pos(&r) == 300);
    CHECK(lg_sim_moving(&r.s));

    press(&r);  // STOP at 5000
    run_to(&r, 10000);
    CHECK(pos(&r) == 300);
    CHECK(!lg_sim_moving(&r.s));

    press(&r);  // CLOSE: pulse at 10000, motor from 12000, 1000/12 permille per s
    run_to(&r, 13200);
    CHECK(pos(&r) == 200);
    CHECK(lg_sim_moving(&r.s));

    press(&r);  // STOP at 13200
    run_to(&r, 20000);
    CHECK(pos(&r) == 200);
    CHECK(!lg_sim_moving(&r.s));

    press(&r);  // OPEN again: pulse at 20000, motor from 22000
    run_to(&r, 23000);
    CHECK(pos(&r) == 300);
    CHECK(lg_sim_moving(&r.s));
}

static void test_closing_is_slower_than_opening(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);  // motor from 2000, open_ms 10000
    run_to(&r, 11990);
    CHECK(pos(&r) < 1000);
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 12000);
    CHECK(pos(&r) == 1000);
    CHECK(!lg_sim_moving(&r.s));

    run_to(&r, 20000);
    press(&r);  // motor from 22000, close_ms 12000
    run_to(&r, 33990);
    CHECK(pos(&r) > 0);
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 34000);
    CHECK(pos(&r) == 0);
    CHECK(!lg_sim_moving(&r.s));
}

static void test_pre_move_delay_holds_position(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 1990);
    CHECK(pos(&r) == 0);
    CHECK(lg_sim_reed_closed(&r.s));
    // The delay counts as movement: the drive is busy, a pulse now goes into a moving drive.
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 3000);
    CHECK(pos(&r) == 100);

    // Without a delay the leaf moves at once.
    lg_sim_config_t no_delay = test_config();
    no_delay.delay_ms = 0u;
    rig_start(&r, &no_delay, 0);
    press(&r);
    CHECK(pos(&r) == 50);
}

static void test_obstacle_on_opening_stops(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 5000);
    CHECK(pos(&r) == 300);
    lg_sim_obstacle(&r.s, r.now);
    CHECK(!lg_sim_moving(&r.s));
    run_to(&r, 60000);
    // Immediate stop, no reversal.
    CHECK(pos(&r) == 300);
    CHECK(!lg_sim_moving(&r.s));
}

static void test_obstacle_on_closing_stops_then_fully_opens(void)
{
    // Without the delay before the reversal: stop, reverse_pause_ms, then open at once.
    lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 1000);
    press(&r);  // CLOSE: motor from 2000
    run_to(&r, 5000);
    CHECK(pos(&r) == 750);
    lg_sim_obstacle(&r.s, r.now);
    run_to(&r, 5990);
    CHECK(pos(&r) == 750);
    CHECK(lg_sim_moving(&r.s));  // the pause before the reversal counts as movement
    run_to(&r, 7000);
    CHECK(pos(&r) == 850);
    run_to(&r, 60000);
    CHECK(pos(&r) == 1000);
    CHECK(lg_sim_reed_open(&r.s));
    CHECK(!lg_sim_moving(&r.s));

    // With the delay before the reversal: stop, reverse_pause_ms, delay_ms, then open.
    c.delay_before_reverse = true;
    rig_start(&r, &c, 1000);
    press(&r);
    run_to(&r, 5000);
    lg_sim_obstacle(&r.s, r.now);
    run_to(&r, 7990);
    CHECK(pos(&r) == 750);
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 9000);
    CHECK(pos(&r) == 850);
    run_to(&r, 60000);
    CHECK(pos(&r) == 1000);
}

static void test_photocell_on_closing_reverses_only_when_closing(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 5000);
    // Opening: PH1 works only when closing (manual p. 22), the leaf keeps going.
    lg_sim_set_photocell(&r.s, true, r.now);
    run_to(&r, 12000);
    CHECK(pos(&r) == 1000);
    lg_sim_set_photocell(&r.s, false, r.now);

    run_to(&r, 20000);
    press(&r);  // CLOSE: motor from 22000
    run_to(&r, 25000);
    CHECK(pos(&r) == 750);
    // Closing: immediate stop, then full opening.
    lg_sim_set_photocell(&r.s, true, r.now);
    run_to(&r, 25990);
    CHECK(pos(&r) == 750);
    run_to(&r, 27000);
    CHECK(pos(&r) == 850);
    lg_sim_set_photocell(&r.s, false, r.now);
    run_to(&r, 60000);
    CHECK(pos(&r) == 1000);
    CHECK(!lg_sim_moving(&r.s));
}

static void test_stop_input_stops_and_prevents_start(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 3000);
    CHECK(pos(&r) == 100);
    lg_sim_set_stop_input(&r.s, true, r.now);
    CHECK(!lg_sim_moving(&r.s));
    run_to(&r, 5000);
    CHECK(pos(&r) == 100);

    // A pulse while S is active does not start the drive.
    press(&r);
    run_to(&r, 20000);
    CHECK(pos(&r) == 100);
    CHECK(!lg_sim_moving(&r.s));

    // Releasing S does not start it either; the next pulse does (the stop was the STOP step).
    lg_sim_set_stop_input(&r.s, false, r.now);
    run_to(&r, 30000);
    CHECK(pos(&r) == 100);
    press(&r);  // CLOSE: motor from 32000
    run_to(&r, 33200);
    CHECK(pos(&r) == 0);

    // S during the pre-move delay cancels the start.
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 1000);
    lg_sim_set_stop_input(&r.s, true, r.now);
    CHECK(!lg_sim_moving(&r.s));
    run_to(&r, 20000);
    CHECK(pos(&r) == 0);
}

static void test_autoclose_after_pause(void)
{
    lg_sim_config_t c = test_config();
    c.autoclose_ms = 5000u;
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 12000);
    CHECK(pos(&r) == 1000);
    run_to(&r, 16990);
    CHECK(pos(&r) == 1000);
    CHECK(!lg_sim_moving(&r.s));  // the auto-close pause is not movement
    // Pause over at 17000: the pre-move delay, then closing.
    run_to(&r, 17010);
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 18990);
    CHECK(pos(&r) == 1000);
    run_to(&r, 31000);
    CHECK(pos(&r) == 0);
    CHECK(!lg_sim_moving(&r.s));

    // P4 off: the gate stays open.
    c.autoclose_ms = 0u;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 600000);
    CHECK(pos(&r) == 1000);
    CHECK(!lg_sim_moving(&r.s));
}

static void test_power_off_stops_and_power_up_first_step_follows_variant(void)
{
    lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 5000);
    lg_sim_set_power(&r.s, false, r.now);
    CHECK(!lg_sim_moving(&r.s));
    press(&r);  // ignored without power
    run_to(&r, 20000);
    CHECK(pos(&r) == 300);
    CHECK(!lg_sim_moving(&r.s));
    lg_sim_set_power(&r.s, true, r.now);
    run_to(&r, 30000);
    CHECK(pos(&r) == 300);  // power-up alone does not move the leaf
    press(&r);              // LG_POWER_UP_OPENS: motor from 32000
    run_to(&r, 33000);
    CHECK(pos(&r) == 400);

    c.power_up = LG_POWER_UP_CLOSES;
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 5000);
    lg_sim_set_power(&r.s, false, r.now);
    lg_sim_set_power(&r.s, true, r.now);
    run_to(&r, 10000);
    press(&r);  // LG_POWER_UP_CLOSES: motor from 12000
    run_to(&r, 13200);
    CHECK(pos(&r) == 200);

    // Power lost during the pre-move delay cancels the start.
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 1000);
    lg_sim_set_power(&r.s, false, r.now);
    lg_sim_set_power(&r.s, true, r.now);
    run_to(&r, 20000);
    CHECK(pos(&r) == 0);
    CHECK(!lg_sim_moving(&r.s));
}

static void test_init_between_ends_takes_the_power_up_step(void)
{
    lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 500);
    press(&r);
    run_to(&r, 3000);
    CHECK(pos(&r) == 600);

    c.power_up = LG_POWER_UP_CLOSES;
    rig_start(&r, &c, 500);
    press(&r);
    run_to(&r, 3200);
    CHECK(pos(&r) == 400);

    // At an end the next step leaves it, whatever the power-up variant.
    rig_start(&r, &c, 0);
    press(&r);
    run_to(&r, 3000);
    CHECK(pos(&r) == 100);
}

static void test_reeds_follow_zones_and_soft_stop(void)
{
    lg_sim_config_t c = test_config();
    c.soft_stop_permille = 100u;
    rig_t r;
    rig_start(&r, &c, 0);
    CHECK(lg_sim_reed_closed(&r.s));
    CHECK(!lg_sim_reed_open(&r.s));
    press(&r);  // motor from 2000
    // Cruise speed with a soft stop: the full travel still takes open_ms, the last 100 permille at half
    // speed, so cruise is 1.1 permille/ms * 100 = 110 permille per s.
    run_to(&r, 2180);
    CHECK(lg_sim_reed_closed(&r.s));  // 19.8 permille: still in the 20 permille zone
    run_to(&r, 2190);
    CHECK(!lg_sim_reed_closed(&r.s));
    CHECK(!lg_sim_reed_open(&r.s));
    run_to(&r, 3000);
    const int32_t p1 = pos(&r);
    run_to(&r, 4000);
    CHECK(pos(&r) - p1 == 110);
    // Soft stop from 900 permille (2000 + 8181.8 ms): 55 permille per s.
    run_to(&r, 10500);
    const int32_t p2 = pos(&r);
    run_to(&r, 11500);
    CHECK(pos(&r) - p2 == 55);
    // The open reed closes only in the last 20 permille: 980 permille at 2000 + 9636.4 ms.
    run_to(&r, 11630);
    CHECK(!lg_sim_reed_open(&r.s));
    run_to(&r, 11640);
    CHECK(lg_sim_reed_open(&r.s));
    run_to(&r, 11990);
    CHECK(pos(&r) < 1000);
    run_to(&r, 12000);
    CHECK(pos(&r) == 1000);
    CHECK(lg_sim_reed_open(&r.s));
    CHECK(!lg_sim_moving(&r.s));

    // Closing ends at close_ms too, the closed reed only in its zone.
    run_to(&r, 20000);
    press(&r);  // motor from 22000
    run_to(&r, 33000);
    CHECK(!lg_sim_reed_closed(&r.s));
    CHECK(!lg_sim_reed_open(&r.s));
    run_to(&r, 33990);
    CHECK(lg_sim_reed_closed(&r.s));
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 34000);
    CHECK(pos(&r) == 0);
    CHECK(!lg_sim_moving(&r.s));
}

static void test_reed_faults(void)
{
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    CHECK(lg_sim_reed_closed(&r.s) && !lg_sim_reed_open(&r.s));
    lg_sim_set_reed_fault(&r.s, LG_REED_BOTH_CLOSED);
    CHECK(lg_sim_reed_closed(&r.s) && lg_sim_reed_open(&r.s));
    lg_sim_set_reed_fault(&r.s, LG_REED_CLOSED_CUT);
    CHECK(!lg_sim_reed_closed(&r.s) && !lg_sim_reed_open(&r.s));
    lg_sim_set_reed_fault(&r.s, LG_REED_OK);
    CHECK(lg_sim_reed_closed(&r.s) && !lg_sim_reed_open(&r.s));

    rig_start(&r, &c, 1000);
    CHECK(!lg_sim_reed_closed(&r.s) && lg_sim_reed_open(&r.s));
    lg_sim_set_reed_fault(&r.s, LG_REED_CLOSED_STUCK);
    CHECK(lg_sim_reed_closed(&r.s) && lg_sim_reed_open(&r.s));
    lg_sim_set_reed_fault(&r.s, LG_REED_OPEN_CUT);
    CHECK(!lg_sim_reed_closed(&r.s) && !lg_sim_reed_open(&r.s));
    lg_sim_set_reed_fault(&r.s, LG_REED_BOTH_CLOSED);
    CHECK(lg_sim_reed_closed(&r.s) && lg_sim_reed_open(&r.s));

    // A stuck closed reed stays closed in the middle of the travel; the drive itself is not affected.
    rig_start(&r, &c, 500);
    lg_sim_set_reed_fault(&r.s, LG_REED_CLOSED_STUCK);
    CHECK(lg_sim_reed_closed(&r.s) && !lg_sim_reed_open(&r.s));
    press(&r);
    run_to(&r, 3000);
    CHECK(pos(&r) == 600);
}

static void test_oracle_closure_lengths_and_1500_flag(void)
{
    lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    lg_sim_set_power(&r.s, false, r.now);  // the oracle watches SBS whatever the drive does
    lg_sim_oracle_t o = lg_sim_oracle(&r.s);
    CHECK(o.closures == 0u && o.last_closure_ms == 0u && o.longest_closure_ms == 0u);
    CHECK(!o.closure_over_1500_seen);

    close_sbs(&r, 500u);
    o = lg_sim_oracle(&r.s);
    CHECK(o.closures == 1u && o.last_closure_ms == 500u && o.longest_closure_ms == 500u);
    run_ms(&r, 1000u);
    close_sbs(&r, 1200u);
    run_ms(&r, 1000u);
    close_sbs(&r, 300u);
    o = lg_sim_oracle(&r.s);
    CHECK(o.closures == 3u && o.last_closure_ms == 300u && o.longest_closure_ms == 1200u);
    CHECK(!o.closure_over_1500_seen);

    run_ms(&r, 1000u);
    close_sbs(&r, 1500u);  // exactly 1.5 s is not longer than 1.5 s
    o = lg_sim_oracle(&r.s);
    CHECK(o.longest_closure_ms == 1500u);
    CHECK(!o.closure_over_1500_seen);

    // A closure still held is seen by the tick, before the release.
    run_ms(&r, 1000u);
    lg_sim_set_sbs(&r.s, true, r.now);
    run_ms(&r, 1510u);
    o = lg_sim_oracle(&r.s);
    CHECK(o.closure_over_1500_seen);
    CHECK(o.longest_closure_ms == 1510u);
    CHECK(o.closures == 5u);
    run_ms(&r, 490u);
    lg_sim_set_sbs(&r.s, false, r.now);
    o = lg_sim_oracle(&r.s);
    CHECK(o.last_closure_ms == 2000u && o.longest_closure_ms == 2000u);

    // Repeated "closed" and "open" levels are not new edges.
    run_ms(&r, 1000u);
    lg_sim_set_sbs(&r.s, false, r.now);
    o = lg_sim_oracle(&r.s);
    CHECK(o.closures == 5u && o.last_closure_ms == 2000u);
}

static void test_oracle_counts_pulses_into_a_moving_drive(void)
{
    lg_sim_config_t c = test_config();
    c.delay_pulse = LG_DELAY_PULSE_IGNORED;
    c.autoclose_ms = 5000u;
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);  // standing drive
    CHECK(lg_sim_oracle(&r.s).pulses_while_moving == 0u);
    run_to(&r, 1000);
    press(&r);  // into the pre-move delay
    CHECK(lg_sim_oracle(&r.s).pulses_while_moving == 1u);
    run_to(&r, 4000);
    press(&r);  // into the moving leaf: stop
    CHECK(lg_sim_oracle(&r.s).pulses_while_moving == 2u);
    run_to(&r, 6000);
    press(&r);  // standing drive: CLOSE, motor from 8000
    CHECK(lg_sim_oracle(&r.s).pulses_while_moving == 2u);
    run_to(&r, 9000);
    lg_sim_obstacle(&r.s, r.now);
    press(&r);  // into the pause before the reversal
    CHECK(lg_sim_oracle(&r.s).pulses_while_moving == 3u);
    run_to(&r, 20000);  // reopened at about 18833, auto-close pause until about 23833
    CHECK(pos(&r) == 1000);
    press(&r);  // into the auto-close pause: the leaf stands
    CHECK(lg_sim_oracle(&r.s).pulses_while_moving == 3u);
    CHECK(lg_sim_oracle(&r.s).closures == 6u);
}

// --- Variants of what the manual does not describe: each value of each enumeration. ---

static int32_t pulse_into_delay(lg_delay_pulse_t v)
{
    lg_sim_config_t c = test_config();
    c.delay_pulse = v;
    rig_t r;
    rig_start(&r, &c, 500);
    press(&r);  // OPEN, delay until 2000
    run_to(&r, 1000);
    press(&r);  // second pulse inside the delay
    run_to(&r, 4000);
    return pos(&r);
}

static void check_delay_pulse_variants(void)
{
    // Ignored: the first start goes on, motor from 2000.
    CHECK(pulse_into_delay(LG_DELAY_PULSE_IGNORED) == 700);
    // Stops: nothing moves; the stop is the STOP step, so the next pulse closes.
    CHECK(pulse_into_delay(LG_DELAY_PULSE_STOPS) == 500);
    lg_sim_config_t c = test_config();
    c.delay_pulse = LG_DELAY_PULSE_STOPS;
    rig_t r;
    rig_start(&r, &c, 500);
    press(&r);
    run_to(&r, 1000);
    press(&r);
    run_to(&r, 10000);
    CHECK(!lg_sim_moving(&r.s));
    press(&r);  // CLOSE, motor from 12000
    run_to(&r, 13200);
    CHECK(pos(&r) == 400);
    // Next step: the pulse skips the stop and starts closing with a new delay, motor from 3000.
    CHECK(pulse_into_delay(LG_DELAY_PULSE_NEXT_STEP) == 417);
}

static int32_t pulse_into_autoclose_pause(lg_pause_pulse_t v, uint32_t look_at_ms)
{
    lg_sim_config_t c = test_config();
    c.autoclose_ms = 5000u;
    c.pause_pulse = v;
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);  // open at 12000, pause until 17000
    run_to(&r, 13000);
    press(&r);  // pulse inside the auto-close pause
    run_to(&r, look_at_ms);
    return pos(&r);
}

static void check_pause_pulse_variants(void)
{
    // Closes: delay from the pulse, closing from 15000.
    CHECK(pulse_into_autoclose_pause(LG_PAUSE_PULSE_CLOSES, 16200) == 900);
    // Restarts the pause: pause until 18000, delay, closing from 20000 (without the pulse: from 19000).
    CHECK(pulse_into_autoclose_pause(LG_PAUSE_PULSE_RESTARTS_PAUSE, 19990) == 1000);
    CHECK(pulse_into_autoclose_pause(LG_PAUSE_PULSE_RESTARTS_PAUSE, 21200) == 900);
    // Stops: auto-close cancelled, the gate stays open; the next pulse closes.
    CHECK(pulse_into_autoclose_pause(LG_PAUSE_PULSE_STOPS, 120000) == 1000);
}

static void check_power_up_variants(void)
{
    const lg_power_up_t values[2] = {LG_POWER_UP_OPENS, LG_POWER_UP_CLOSES};
    const int32_t expected[2] = {400, 200};
    for (unsigned i = 0; i < 2u; i++) {
        lg_sim_config_t c = test_config();
        c.power_up = values[i];
        rig_t r;
        rig_start(&r, &c, 300);
        lg_sim_set_power(&r.s, false, r.now);
        lg_sim_set_power(&r.s, true, r.now);
        press(&r);  // motor from 2000
        run_to(&r, i == 0u ? 3000u : 3200u);
        CHECK(pos(&r) == expected[i]);
    }
}

// Power cycle at the closed end, then open: the homing variant shapes this first travel only.
static void power_cycle_and_open(rig_t *r, lg_homing_t v)
{
    lg_sim_config_t c = test_config();
    c.homing = v;
    rig_start(r, &c, 0);
    lg_sim_set_power(&r->s, false, r->now);
    lg_sim_set_power(&r->s, true, r->now);
    press(r);  // OPEN, motor from 2000
}

static void check_homing_variants(void)
{
    rig_t r;
    // Same: a normal travel to the end.
    power_cycle_and_open(&r, LG_HOMING_SAME);
    run_to(&r, 12000);
    CHECK(pos(&r) == 1000);
    CHECK(lg_sim_reed_open(&r.s));

    // Slow: the first travel takes twice as long.
    power_cycle_and_open(&r, LG_HOMING_SLOW);
    run_to(&r, 12000);
    CHECK(pos(&r) == 500);
    run_to(&r, 21980);
    CHECK(pos(&r) < 1000);
    run_to(&r, 21990);
    CHECK(lg_sim_moving(&r.s));
    run_to(&r, 22000);
    CHECK(pos(&r) == 1000);
    CHECK(!lg_sim_moving(&r.s));
    // Later travels are normal again.
    run_to(&r, 30000);
    press(&r);  // CLOSE, motor from 32000
    run_to(&r, 44000);
    CHECK(pos(&r) == 0);

    // Shifted: the first travel stops short of the end, outside the reed zone (twice the zone).
    power_cycle_and_open(&r, LG_HOMING_SHIFTED);
    run_to(&r, 60000);
    CHECK(pos(&r) == 960);
    CHECK(!lg_sim_reed_open(&r.s));
    CHECK(!lg_sim_moving(&r.s));
    press(&r);  // CLOSE from 960 reaches the real end
    run_to(&r, 120000);
    CHECK(pos(&r) == 0);
    CHECK(lg_sim_reed_closed(&r.s));
    press(&r);  // and the next opening too
    run_to(&r, 180000);
    CHECK(pos(&r) == 1000);
}

static void check_after_open_stop_variants(void)
{
    const lg_after_open_stop_t values[2] = {LG_AFTER_OPEN_STOP_CLOSES, LG_AFTER_OPEN_STOP_OPENS};
    const int32_t expected[2] = {200, 400};
    for (unsigned i = 0; i < 2u; i++) {
        lg_sim_config_t c = test_config();
        c.after_open_stop = values[i];
        rig_t r;
        rig_start(&r, &c, 0);
        press(&r);
        run_to(&r, 5000);
        lg_sim_obstacle(&r.s, r.now);  // stop at 300
        run_to(&r, 10000);
        press(&r);  // motor from 12000
        run_to(&r, i == 0u ? 13200u : 13000u);
        CHECK(pos(&r) == expected[i]);
    }
}

static void check_photocell_start_variants(void)
{
    lg_sim_config_t c = test_config();
    c.photocell_start = LG_PHOTOCELL_START_REFUSED;
    rig_t r;
    rig_start(&r, &c, 1000);
    lg_sim_set_photocell(&r.s, true, r.now);
    press(&r);
    run_to(&r, 2010);
    CHECK(!lg_sim_moving(&r.s));  // refused at the end of the delay
    run_to(&r, 30000);
    CHECK(pos(&r) == 1000);
    CHECK(lg_sim_reed_open(&r.s));

    // Starts, leaves the open reed, then stops and opens fully.
    c.photocell_start = LG_PHOTOCELL_START_THEN_REVERSE;
    rig_start(&r, &c, 1000);
    lg_sim_set_photocell(&r.s, true, r.now);
    press(&r);
    int32_t lowest = pos(&r);
    bool left_open_reed = false;
    for (uint32_t t = 600u; t <= 30000u; t += STEP_MS) {
        run_to(&r, t);
        if (pos(&r) < lowest) {
            lowest = pos(&r);
        }
        if (!lg_sim_reed_open(&r.s)) {
            left_open_reed = true;
        }
    }
    CHECK(left_open_reed);
    CHECK(lowest < 1000 - (int32_t)c.open_zone_permille);
    CHECK(lowest > 0);
    CHECK(pos(&r) == 1000);
    CHECK(lg_sim_reed_open(&r.s));
    CHECK(!lg_sim_moving(&r.s));
}

static void check_delay_before_reverse_variants(void)
{
    const bool values[2] = {false, true};
    const int32_t expected_at_8000[2] = {950, 750};
    for (unsigned i = 0; i < 2u; i++) {
        lg_sim_config_t c = test_config();
        c.delay_before_reverse = values[i];
        rig_t r;
        rig_start(&r, &c, 1000);
        press(&r);
        run_to(&r, 5000);
        lg_sim_obstacle(&r.s, r.now);  // stop at 750, pause until 6000
        run_to(&r, 8000);
        CHECK(pos(&r) == expected_at_8000[i]);
    }
}

static void test_each_unknown_variant_changes_behaviour_as_named(void)
{
    check_delay_pulse_variants();
    check_pause_pulse_variants();
    check_power_up_variants();
    check_homing_variants();
    check_after_open_stop_variants();
    check_photocell_start_variants();
    check_delay_before_reverse_variants();
}

// Runs one SBS step and the travel it starts for 40 s, tick by tick. Counts ticks where the leaf moved
// against dir (+1 opening, -1 closing) or by more than the fastest speed allows in one tick.
static unsigned travel_violations(rig_t *r, int dir)
{
    unsigned violations = 0u;
    int32_t prev = pos(r);
    lg_sim_set_sbs(&r->s, true, r->now);
    for (unsigned i = 0u; i < 4000u; i++) {
        if (i == PULSE_MS / STEP_MS) {
            lg_sim_set_sbs(&r->s, false, r->now);
        }
        run_ms(r, STEP_MS);
        const int32_t delta = pos(r) - prev;
        // 10 ms at the cruise speed of a 10 s travel with a 100 permille soft stop is 1.1 permille; +1 rounding.
        if (delta * dir < 0 || delta > 2 || delta < -2) {
            violations++;
        }
        prev = pos(r);
    }
    if (lg_sim_moving(&r->s)) {
        violations++;
    }
    return violations;
}

static void test_leaf_never_moves_backwards_or_jumps_after_power_up(void)
{
    const lg_homing_t homings[3] = {LG_HOMING_SAME, LG_HOMING_SLOW, LG_HOMING_SHIFTED};
    const lg_power_up_t power_ups[2] = {LG_POWER_UP_OPENS, LG_POWER_UP_CLOSES};
    const uint32_t delays[2] = {0u, 2000u};
    const int32_t starts[7] = {0, 10, 40, 500, 960, 990, 1000};
    for (unsigned h = 0u; h < 3u; h++) {
        for (unsigned p = 0u; p < 2u; p++) {
            for (unsigned d = 0u; d < 2u; d++) {
                for (unsigned k = 0u; k < 7u; k++) {
                    lg_sim_config_t c = test_config();
                    c.soft_stop_permille = 100u;
                    c.homing = homings[h];
                    c.power_up = power_ups[p];
                    c.delay_ms = delays[d];
                    rig_t r;
                    rig_start(&r, &c, starts[k]);
                    lg_sim_set_power(&r.s, false, r.now);
                    lg_sim_set_power(&r.s, true, r.now);
                    const int dir = power_ups[p] == LG_POWER_UP_OPENS ? 1 : -1;
                    // The first travel after power-up, then the next step, which goes the other way.
                    const unsigned first = travel_violations(&r, dir);
                    const unsigned second = travel_violations(&r, -dir);
                    if (first != 0u || second != 0u) {
                        printf("  homing %u power_up %u delay %u start %d: %u, %u violations\n", h, p,
                               (unsigned)delays[d], (int)starts[k], first, second);
                    }
                    CHECK(first == 0u);
                    CHECK(second == 0u);
                }
            }
        }
    }
}

static void test_shifted_homing_from_past_the_stop_point_stands(void)
{
    lg_sim_config_t c = test_config();
    c.homing = LG_HOMING_SHIFTED;
    c.delay_ms = 0u;
    rig_t r;
    // Open end, power blink, OPENS: the shifted stop (960) lies behind the leaf; it stays open.
    rig_start(&r, &c, 1000);
    lg_sim_set_power(&r.s, false, r.now);
    lg_sim_set_power(&r.s, true, r.now);
    press(&r);
    CHECK(pos(&r) == 1000);
    CHECK(lg_sim_reed_open(&r.s));
    CHECK(!lg_sim_moving(&r.s));
    run_to(&r, 10000);
    CHECK(pos(&r) == 1000);
    press(&r);  // the travel counted as done: the next step closes
    run_to(&r, 11000);
    CHECK(pos(&r) < 1000);

    // Near the closed end, CLOSES: the shifted stop (40) lies behind the leaf at 10; it stays there.
    c.power_up = LG_POWER_UP_CLOSES;
    rig_start(&r, &c, 10);
    lg_sim_set_power(&r.s, false, r.now);
    lg_sim_set_power(&r.s, true, r.now);
    press(&r);
    CHECK(pos(&r) == 10);
    CHECK(lg_sim_reed_closed(&r.s));
    CHECK(!lg_sim_moving(&r.s));
    run_to(&r, 10000);
    CHECK(pos(&r) == 10);
}

static void test_events_bring_the_model_up_to_their_time(void)
{
    // An event between ticks first advances the leaf to its own time.
    const lg_sim_config_t c = test_config();
    rig_t r;
    rig_start(&r, &c, 0);
    press(&r);
    lg_sim_obstacle(&r.s, g_t0 + 5000u);  // no tick since 500
    CHECK(pos(&r) == 300);
    lg_sim_tick(&r.s, g_t0 + 9000u);
    CHECK(pos(&r) == 300);
}

int main(void)
{
    const uint32_t starts[2] = {0u, UINT32_MAX - 3000u};
    for (unsigned i = 0; i < 2u; i++) {
        g_t0 = starts[i];
        RUN_TEST(test_default_config_follows_the_manual);
        RUN_TEST(test_sbs_sequence_open_stop_close_stop);
        RUN_TEST(test_closing_is_slower_than_opening);
        RUN_TEST(test_pre_move_delay_holds_position);
        RUN_TEST(test_obstacle_on_opening_stops);
        RUN_TEST(test_obstacle_on_closing_stops_then_fully_opens);
        RUN_TEST(test_photocell_on_closing_reverses_only_when_closing);
        RUN_TEST(test_stop_input_stops_and_prevents_start);
        RUN_TEST(test_autoclose_after_pause);
        RUN_TEST(test_power_off_stops_and_power_up_first_step_follows_variant);
        RUN_TEST(test_init_between_ends_takes_the_power_up_step);
        RUN_TEST(test_reeds_follow_zones_and_soft_stop);
        RUN_TEST(test_reed_faults);
        RUN_TEST(test_oracle_closure_lengths_and_1500_flag);
        RUN_TEST(test_oracle_counts_pulses_into_a_moving_drive);
        RUN_TEST(test_each_unknown_variant_changes_behaviour_as_named);
        RUN_TEST(test_events_bring_the_model_up_to_their_time);
        RUN_TEST(test_leaf_never_moves_backwards_or_jumps_after_power_up);
        RUN_TEST(test_shifted_homing_from_past_the_stop_point_stands);
    }
    return MINITEST_RESULT();
}
