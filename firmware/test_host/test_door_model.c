// Host tests for the door model: door states from the two reed switches, our pulses, time and settings.
// Every time is relative to g_t0; the whole file runs from t0 = 0 and from just before the uint32_t wrap.
#include <stdbool.h>
#include <stdint.h>

#include "door_model.h"
#include "gate_settings.h"
#include "minitest.h"

static uint32_t g_t0;

// Settle time of an end reed with the default settings: 3 s + D 10 s + 2 s.
#define SETTLE_MS 15000u
// Confirmation time of a pulse with the default settings: 0.5 s + D 10 s + 3 s.
#define CONFIRM_MS 13500u

static uint32_t at(uint32_t ms)
{
    return g_t0 + ms;
}

// Starts a model with the default settings (30, 30, 10) and gives it its first levels at t0.
static void start(door_model_t *m, bool closed_active, bool open_active)
{
    gate_settings_t s;
    gate_settings_defaults(&s);
    door_model_init(m, &s, at(0));
    door_model_on_reeds(m, closed_active, open_active, true, at(0));
}

static void reeds(door_model_t *m, uint32_t ms, bool closed_active, bool open_active)
{
    door_model_on_reeds(m, closed_active, open_active, true, at(ms));
}

static door_snapshot_t tick(door_model_t *m, uint32_t ms)
{
    door_model_tick(m, at(ms));
    return door_model_snapshot(m);
}

static void test_unknown_until_first_levels(void)
{
    gate_settings_t s;
    gate_settings_defaults(&s);
    door_model_t m;
    door_model_init(&m, &s, at(0));

    door_snapshot_t d = tick(&m, 5000);
    CHECK(d.state == GATE_STATE_UNKNOWN);
    CHECK(!d.settled);
    CHECK(!door_snapshot_at_rest(&d));

    door_model_on_pulse(&m, at(5000));
    d = tick(&m, 5010);
    CHECK(d.state == GATE_STATE_UNKNOWN);
    CHECK(!d.awaiting_departure);

    reeds(&m, 5020, true, false);
    CHECK(door_model_snapshot(&m).state == GATE_STATE_CLOSED);
}

static void test_end_position_published_before_settle(void)
{
    door_model_t m;
    start(&m, true, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.settled);
    d = tick(&m, SETTLE_MS - 10u);  // an end reed settles after 3 s + D + 2 s, see the test below
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.settled);
    d = tick(&m, SETTLE_MS);
    CHECK(d.settled);

    start(&m, false, true);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(!d.settled);
    d = tick(&m, SETTLE_MS - 10u);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(!d.settled);
    d = tick(&m, SETTLE_MS);
    CHECK(d.settled);
}

// An obstacle or the photocell stops the door inside an end reed zone (the last centimetres of closing, or the
// first ones of a closing from "open"), and the drive stands there for its reversal pause and maybe D before it
// reverses: both end reeds settle after DOOR_END_SETTLE_MS + D + DOOR_REVERSE_MARGIN_MS (spec, "Усталення
// кінцевого положення").
static void test_end_reeds_settle_after_delay_and_reverse_margin(void)
{
    const bool closed_end[2] = {true, false};
    for (unsigned i = 0; i < 2u; i++) {
        door_model_t m;
        gate_settings_t s = {30, 30, 0};
        door_model_init(&m, &s, at(0));
        door_model_on_reeds(&m, closed_end[i], !closed_end[i], true, at(0));
        CHECK(!tick(&m, 4990).settled);  // 3 s + 0 s + 2 s
        CHECK(tick(&m, 5000).settled);

        start(&m, closed_end[i], !closed_end[i]);  // D = 10 s
        CHECK(!tick(&m, SETTLE_MS - 10u).settled);
        door_snapshot_t d = tick(&m, SETTLE_MS);
        CHECK(d.state == (closed_end[i] ? GATE_STATE_CLOSED : GATE_STATE_OPEN));
        CHECK(d.settled);
    }
}

// Our pulse ends without a departure: the drive may still stand in its reversal pause or repeated delay with
// the leaf in the reed zone, so the settle time starts again when the model returns to CLOSED or OPEN.
static void test_unconfirmed_pulse_restarts_the_settle_time(void)
{
    const bool closed_end[2] = {true, false};
    for (unsigned i = 0; i < 2u; i++) {
        door_model_t m;
        start(&m, closed_end[i], !closed_end[i]);
        CHECK(tick(&m, SETTLE_MS).settled);
        door_model_on_pulse(&m, at(20000));
        door_snapshot_t d = tick(&m, 20000u + CONFIRM_MS);  // the confirmation time ran out
        CHECK(d.state == (closed_end[i] ? GATE_STATE_CLOSED : GATE_STATE_OPEN));
        CHECK(!d.awaiting_departure);
        CHECK(!d.settled);
        CHECK(!door_snapshot_at_rest(&d));
        CHECK(!tick(&m, 20000u + CONFIRM_MS + SETTLE_MS - 10u).settled);
        CHECK(tick(&m, 20000u + CONFIRM_MS + SETTLE_MS).settled);
    }
}

static void test_pulse_from_closed_is_opening_at_once(void)
{
    door_model_t m;
    start(&m, true, false);
    (void)tick(&m, 3000);

    door_model_on_pulse(&m, at(4000));
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(d.awaiting_departure);
    CHECK(!d.settled);
    CHECK(d.departures == 0u);
    // Before the departure the window can end no later than confirm + W after the pulse.
    CHECK(d.window_end_ms == at(4000u + 13500u + 97000u));

    reeds(&m, 13000, false, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 1u);
    CHECK(d.window_end_ms == at(13000u + 97000u));
    CHECK(d.depart_ms == 9000u);
}

static void test_pulse_from_open_is_closing_at_once(void)
{
    door_model_t m;
    start(&m, false, true);
    (void)tick(&m, 3000);

    door_model_on_pulse(&m, at(4000));
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSING);
    CHECK(d.awaiting_departure);

    reeds(&m, 6000, false, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSING);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 1u);
    CHECK(d.window_end_ms == at(6000u + 97000u));
    CHECK(d.depart_ms == 2000u);
}

static void test_no_departure_within_confirm_returns_to_closed(void)
{
    door_model_t m;
    start(&m, true, false);
    (void)tick(&m, 3000);
    door_model_on_pulse(&m, at(4000));

    door_snapshot_t d = tick(&m, 17490);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(d.awaiting_departure);

    d = tick(&m, 17500);  // the settle time starts again here
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.settled);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 0u);
    CHECK(d.depart_ms == 0u);
    CHECK(tick(&m, 17500u + SETTLE_MS).settled);

    // The same from the open reed.
    start(&m, false, true);
    (void)tick(&m, 3000);
    door_model_on_pulse(&m, at(4000));
    d = tick(&m, 17500);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(!d.settled);
    CHECK(tick(&m, 17500u + SETTLE_MS).settled);
}

static void test_remote_departure_is_opening_until_the_window(void)
{
    door_model_t m;
    start(&m, true, false);
    reeds(&m, 5000, false, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 1u);
    CHECK(d.window_end_ms == at(102000));
    CHECK(d.depart_ms == 0u);

    d = tick(&m, 101990);
    CHECK(d.state == GATE_STATE_OPENING);
    d = tick(&m, 102000);
    CHECK(d.state == GATE_STATE_PARTIAL);

    start(&m, false, true);
    reeds(&m, 5000, false, false);
    CHECK(door_model_snapshot(&m).state == GATE_STATE_CLOSING);
    CHECK(tick(&m, 102000).state == GATE_STATE_PARTIAL);
}

static void test_arrival_at_open_is_open_and_measures_travel(void)
{
    door_model_t m;
    start(&m, true, false);
    reeds(&m, 5000, false, false);
    reeds(&m, 35000, false, true);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(!d.settled);
    CHECK(d.open_travel_ms == 30000u);
    CHECK(d.close_travel_ms == 0u);
    CHECK(d.travels == 1u);

    reeds(&m, 40000, false, false);
    CHECK(door_model_snapshot(&m).departures == 2u);
    reeds(&m, 76000, true, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(d.close_travel_ms == 36000u);
    CHECK(d.open_travel_ms == 30000u);
    CHECK(d.travels == 2u);
}

static void test_return_to_the_same_reed_counts_as_arrival(void)
{
    door_model_t m;
    start(&m, true, false);
    reeds(&m, 5000, false, false);
    reeds(&m, 35000, false, true);

    reeds(&m, 40000, false, false);
    CHECK(door_model_snapshot(&m).state == GATE_STATE_CLOSING);
    reeds(&m, 50000, false, true);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(!d.settled);
    CHECK(d.travels == 1u);
    CHECK(d.open_travel_ms == 30000u);
    CHECK(d.close_travel_ms == 0u);
    CHECK(!tick(&m, 50000u + SETTLE_MS - 10u).settled);
    CHECK(tick(&m, 50000u + SETTLE_MS).settled);
}

static void test_pulse_from_partial_is_moving_with_window_from_pulse(void)
{
    door_model_t m;
    start(&m, true, false);
    reeds(&m, 5000, false, false);
    CHECK(tick(&m, 102000).state == GATE_STATE_PARTIAL);

    door_model_on_pulse(&m, at(110000));
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(!d.awaiting_departure);
    CHECK(d.window_end_ms == at(207000));
    CHECK(d.departures == 1u);
    CHECK(tick(&m, 206990).state == GATE_STATE_MOVING);
    CHECK(tick(&m, 207000).state == GATE_STATE_PARTIAL);

    // An arrival after a stop between the reeds is not a reed-to-reed travel.
    door_model_on_pulse(&m, at(210000));
    reeds(&m, 240000, false, true);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(d.travels == 0u);
    CHECK(d.open_travel_ms == 0u);
}

static void test_start_between_reeds_is_moving_then_partial(void)
{
    door_model_t m;
    start(&m, false, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(d.window_end_ms == at(97000));
    CHECK(tick(&m, 96990).state == GATE_STATE_MOVING);
    d = tick(&m, 97000);
    CHECK(d.state == GATE_STATE_PARTIAL);
    CHECK(d.departures == 0u);
}

static void test_both_reeds_shorter_than_fault_is_moving(void)
{
    door_model_t m;
    start(&m, true, false);
    (void)tick(&m, 3000);
    reeds(&m, 4000, true, true);
    CHECK(door_model_snapshot(&m).state == GATE_STATE_MOVING);
    CHECK(tick(&m, 4990).state == GATE_STATE_MOVING);

    reeds(&m, 4990, true, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.settled);
    CHECK(d.departures == 0u);
    CHECK(!tick(&m, 4980u + SETTLE_MS).settled);
    CHECK(tick(&m, 4990u + SETTLE_MS).settled);

    // Leaving both for the space between the reeds: moving, the window from that moment.
    reeds(&m, 10000, true, true);
    reeds(&m, 10500, false, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(d.window_end_ms == at(10500u + 97000u));
    CHECK(tick(&m, 107500).state == GATE_STATE_PARTIAL);
}

static void test_both_reeds_for_fault_ms_is_fault(void)
{
    door_model_t m;
    start(&m, true, false);
    reeds(&m, 4000, true, true);
    CHECK(tick(&m, 4990).state == GATE_STATE_MOVING);
    door_snapshot_t d = tick(&m, 5000);
    CHECK(d.state == GATE_STATE_FAULT);
    CHECK(!d.settled);

    door_model_on_pulse(&m, at(6000));
    d = tick(&m, 6010);
    CHECK(d.state == GATE_STATE_FAULT);
    CHECK(!d.awaiting_departure);

    // Both closed at the first levels.
    start(&m, true, true);
    CHECK(door_model_snapshot(&m).state == GATE_STATE_MOVING);
    CHECK(tick(&m, 1000).state == GATE_STATE_FAULT);
}

// On the given end reed from 0, our pulse at 4000 (before the reed settled, which the model does not check at a
// pulse).
static void pulse_from_end(door_model_t *m, bool closed_end)
{
    start(m, closed_end, !closed_end);
    (void)tick(m, 3000);
    door_model_on_pulse(m, at(4000));
}

static void test_short_both_during_the_delay_keeps_our_pulse(void)
{
    // Our pulse from CLOSED, then the open reed reads closed for 500 ms inside the pre-movement delay.
    door_model_t m;
    pulse_from_end(&m, true);
    reeds(&m, 6000, true, true);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(!door_snapshot_at_rest(&d));

    reeds(&m, 6500, true, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(d.awaiting_departure);
    CHECK(!d.settled);
    CHECK(d.window_end_ms == at(4000u + 13500u + 97000u));
    d = tick(&m, 9500);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(d.awaiting_departure);
    CHECK(!door_snapshot_at_rest(&d));

    // The door leaves the reed later in the confirmation time: that is the departure of our pulse.
    reeds(&m, 12000, false, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 1u);
    CHECK(d.depart_ms == 8000u);
    CHECK(d.window_end_ms == at(12000u + 97000u));

    // No departure: back to CLOSED at the end of the confirmation time (17500), the settle time from there.
    pulse_from_end(&m, true);
    reeds(&m, 6000, true, true);
    reeds(&m, 6500, true, false);
    d = tick(&m, 17500);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.awaiting_departure);
    CHECK(!d.settled);
    CHECK(d.departures == 0u);
    CHECK(!tick(&m, 17490u + SETTLE_MS).settled);
    CHECK(tick(&m, 17500u + SETTLE_MS).settled);

    // Back on the reed 2900 ms before the confirmation time ends: the settle time still starts at its end.
    pulse_from_end(&m, true);
    reeds(&m, 14000, true, true);
    reeds(&m, 14600, true, false);
    d = tick(&m, 17500);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.settled);
    CHECK(!tick(&m, 17490u + SETTLE_MS).settled);
    CHECK(tick(&m, 17500u + SETTLE_MS).settled);

    // The same from OPEN.
    pulse_from_end(&m, false);
    reeds(&m, 6000, true, true);
    reeds(&m, 6500, false, true);
    d = tick(&m, 9500);
    CHECK(d.state == GATE_STATE_CLOSING);
    CHECK(d.awaiting_departure);
    CHECK(!d.settled);
    CHECK(tick(&m, 17500).state == GATE_STATE_OPEN);
}

static void test_short_both_ending_after_the_confirmation_time(void)
{
    // Both closed from 17000 to 17900; the confirmation time of the pulse at 4000 ends at 17500.
    door_model_t m;
    pulse_from_end(&m, true);
    reeds(&m, 17000, true, true);
    CHECK(tick(&m, 17500).state == GATE_STATE_MOVING);
    reeds(&m, 17900, true, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.awaiting_departure);
    CHECK(!d.settled);
    CHECK(d.departures == 0u);
    CHECK(!tick(&m, 17890u + SETTLE_MS).settled);
    CHECK(tick(&m, 17900u + SETTLE_MS).settled);

    // Leaving the reed after that is not the departure of our pulse: by the levels, MOVING from 17900.
    pulse_from_end(&m, true);
    reeds(&m, 17000, true, true);
    reeds(&m, 17900, false, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 0u);
    CHECK(d.depart_ms == 0u);
    CHECK(d.window_end_ms == at(17900u + 97000u));
}

static void test_short_both_then_leaving_the_reed_is_our_departure(void)
{
    door_model_t m;
    pulse_from_end(&m, true);
    reeds(&m, 6000, true, true);
    reeds(&m, 6500, false, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(!d.awaiting_departure);
    CHECK(d.departures == 1u);
    CHECK(d.depart_ms == 2500u);
    CHECK(d.window_end_ms == at(6500u + 97000u));

    // Both closed until the fault time ends the wait for the departure.
    pulse_from_end(&m, true);
    reeds(&m, 6000, true, true);
    d = tick(&m, 7000);
    CHECK(d.state == GATE_STATE_FAULT);
    CHECK(!d.awaiting_departure);
}

static void test_pulse_ignored_while_both_reeds_closed(void)
{
    door_model_t m;
    start(&m, true, false);
    (void)tick(&m, 3000);
    reeds(&m, 4000, true, true);
    door_model_on_pulse(&m, at(4100));
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(!d.awaiting_departure);

    reeds(&m, 4500, true, false);
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.awaiting_departure);
}

static void test_second_pulse_restarts_the_confirmation_time(void)
{
    door_model_t m;
    pulse_from_end(&m, true);
    door_model_on_pulse(&m, at(10000));
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(d.awaiting_departure);
    CHECK(d.window_end_ms == at(10000u + 13500u + 97000u));
    CHECK(tick(&m, 17500).state == GATE_STATE_OPENING);
    CHECK(tick(&m, 23490).state == GATE_STATE_OPENING);
    CHECK(tick(&m, 23500).state == GATE_STATE_CLOSED);

    // The departure time counts from the latest pulse.
    pulse_from_end(&m, true);
    door_model_on_pulse(&m, at(10000));
    reeds(&m, 12000, false, false);
    CHECK(door_model_snapshot(&m).depart_ms == 2000u);
}

static void test_fault_clears_by_levels_without_unknown(void)
{
    door_model_t m;
    start(&m, true, true);
    CHECK(tick(&m, 1000).state == GATE_STATE_FAULT);

    reeds(&m, 2000, true, false);
    CHECK(tick(&m, 2990).state == GATE_STATE_FAULT);
    door_snapshot_t d = tick(&m, 3000);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(!d.settled);
    CHECK(!tick(&m, 2990u + SETTLE_MS).settled);
    CHECK(tick(&m, 3000u + SETTLE_MS).settled);

    // Between the reeds; both closed again restarts the exit time.
    start(&m, true, true);
    CHECK(tick(&m, 1000).state == GATE_STATE_FAULT);
    reeds(&m, 2000, false, false);
    reeds(&m, 2500, true, true);
    reeds(&m, 2600, false, false);
    CHECK(tick(&m, 3590).state == GATE_STATE_FAULT);
    d = tick(&m, 3600);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(d.window_end_ms == at(3600u + 97000u));
}

static void test_fault_clears_only_when_one_reed_stays_open(void)
{
    // The open reed opens at 2000 and closes at 2500, when the closed reed opens: neither reed has been
    // open for DOOR_FAULT_MS until 3500.
    door_model_t m;
    start(&m, true, true);
    CHECK(tick(&m, 1000).state == GATE_STATE_FAULT);
    reeds(&m, 2000, true, false);
    reeds(&m, 2500, false, true);
    CHECK(tick(&m, 3490).state == GATE_STATE_FAULT);
    door_snapshot_t d = tick(&m, 3500);
    CHECK(d.state == GATE_STATE_OPEN);
    CHECK(!d.settled);

    // The open reed stays open from 2000 while the closed reed opens at 2500: the exit counts from 2000.
    start(&m, true, true);
    CHECK(tick(&m, 1000).state == GATE_STATE_FAULT);
    reeds(&m, 2000, true, false);
    reeds(&m, 2500, false, false);
    CHECK(tick(&m, 2990).state == GATE_STATE_FAULT);
    d = tick(&m, 3000);
    CHECK(d.state == GATE_STATE_MOVING);
    CHECK(d.window_end_ms == at(3000u + 97000u));
}

static void test_window_follows_settings(void)
{
    door_model_t m;
    const gate_settings_t fast = {5, 5, 0};
    door_model_init(&m, &fast, at(0));
    reeds(&m, 0, true, false);
    reeds(&m, 1000, false, false);
    CHECK(door_model_snapshot(&m).window_end_ms == at(1000u + 17000u));

    const gate_settings_t slow = {90, 90, 10};
    door_model_init(&m, &slow, at(0));
    reeds(&m, 0, true, false);
    reeds(&m, 1000, false, false);
    CHECK(door_model_snapshot(&m).window_end_ms == at(1000u + 241000u));
}

static void test_confirm_follows_settings(void)
{
    // (5, 5, 0): confirm is 500 + 0 + 3000 ms.
    door_model_t m;
    const gate_settings_t fast = {5, 5, 0};
    door_model_init(&m, &fast, at(0));
    reeds(&m, 0, true, false);
    door_model_on_pulse(&m, at(4000));
    CHECK(tick(&m, 7490).state == GATE_STATE_OPENING);
    CHECK(tick(&m, 7500).state == GATE_STATE_CLOSED);
}

static void test_settings_change_applies_from_next_motion(void)
{
    door_model_t m;
    start(&m, true, false);
    reeds(&m, 5000, false, false);
    CHECK(door_model_snapshot(&m).window_end_ms == at(102000));

    const gate_settings_t fast = {5, 5, 0};
    door_model_set_settings(&m, &fast);
    door_snapshot_t d = tick(&m, 22000);
    CHECK(d.state == GATE_STATE_OPENING);
    CHECK(d.window_end_ms == at(102000));

    reeds(&m, 35000, false, true);
    reeds(&m, 40000, false, false);
    CHECK(door_model_snapshot(&m).window_end_ms == at(40000u + 17000u));
}

static void test_at_rest(void)
{
    static const struct {
        gate_state_t state;
        bool settled;
        bool at_rest;
    } cases[] = {
        {GATE_STATE_CLOSED, true, true},     {GATE_STATE_CLOSED, false, false},
        {GATE_STATE_OPEN, true, true},       {GATE_STATE_OPEN, false, false},
        {GATE_STATE_PARTIAL, false, true},   {GATE_STATE_UNKNOWN, false, false},
        {GATE_STATE_OPENING, false, false},  {GATE_STATE_CLOSING, false, false},
        {GATE_STATE_MOVING, false, false},   {GATE_STATE_FAULT, false, false},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        door_snapshot_t d = {0};
        d.state = cases[i].state;
        d.settled = cases[i].settled;
        d.reeds_steady = true;
        CHECK(door_snapshot_at_rest(&d) == cases[i].at_rest);
        d.reeds_steady = false;  // a reed level change under way: never at rest
        CHECK(!door_snapshot_at_rest(&d));
    }

    // The same through the model.
    door_model_t m;
    start(&m, true, false);
    door_snapshot_t d = door_model_snapshot(&m);
    CHECK(!door_snapshot_at_rest(&d));
    d = tick(&m, SETTLE_MS - 10u);
    CHECK(!door_snapshot_at_rest(&d));
    d = tick(&m, SETTLE_MS);
    CHECK(door_snapshot_at_rest(&d));
}

// A reed filter off the edge of its level: the magnet may have just left, and the level the model has is up
// to REED_STABLE_MS old. The door is not at rest then, settled end or PARTIAL alike; the settle time goes on.
static void test_unsteady_reeds_are_not_at_rest(void)
{
    door_model_t m;
    start(&m, true, false);
    door_snapshot_t d = tick(&m, SETTLE_MS);
    CHECK(d.reeds_steady);
    CHECK(door_snapshot_at_rest(&d));

    door_model_on_reeds(&m, true, false, false, at(SETTLE_MS + 10u));
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_CLOSED);
    CHECK(d.settled);
    CHECK(!d.reeds_steady);
    CHECK(!door_snapshot_at_rest(&d));
    d = tick(&m, SETTLE_MS + 20u);
    CHECK(!door_snapshot_at_rest(&d));

    reeds(&m, SETTLE_MS + 30u, true, false);  // back on the edge: a glitch, not a departure
    d = door_model_snapshot(&m);
    CHECK(d.reeds_steady);
    CHECK(door_snapshot_at_rest(&d));

    start(&m, false, false);
    d = tick(&m, 97000u);  // the travel window of the default settings
    CHECK(d.state == GATE_STATE_PARTIAL);
    CHECK(door_snapshot_at_rest(&d));
    door_model_on_reeds(&m, false, false, false, at(97010u));
    d = door_model_snapshot(&m);
    CHECK(d.state == GATE_STATE_PARTIAL);
    CHECK(!door_snapshot_at_rest(&d));
}

// A door standing on an end reed stays settled however long it stands: the uint32_t clock wraps after 2^32 ms
// (about 49.7 days), and the settle time must not count again from there. Settings changed meanwhile, a longer
// D included, do not unsettle it either: it has stood far longer than any settle time.
static void test_end_stays_settled_across_the_clock_wrap(void)
{
    const bool closed_end[2] = {true, false};
    for (unsigned i = 0; i < 2u; i++) {
        door_model_t m;
        gate_settings_t s = {30, 30, 0};
        door_model_init(&m, &s, at(0));
        door_model_on_reeds(&m, closed_end[i], !closed_end[i], true, at(0));
        CHECK(tick(&m, 5000).settled);

        // The gate task steps every 10 ms; here every 2^20 ms is enough to cross the wrap twice.
        const uint64_t step_ms = 1u << 20;
        const uint64_t end_ms = 2u * ((uint64_t)UINT32_MAX + 1u) + 30000u;
        bool always_settled = true;
        bool changed = false;
        for (uint64_t t = 5000u + step_ms; t <= end_ms; t += step_ms) {
            if (!changed && t > (uint64_t)UINT32_MAX - 100000u) {
                const gate_settings_t longest = {GATE_TRAVEL_MAX_S, GATE_TRAVEL_MAX_S, GATE_DELAY_MAX_S};
                door_model_set_settings(&m, &longest);
                changed = true;
            }
            const uint32_t now = (uint32_t)t;  // the clock wraps
            door_model_on_reeds(&m, closed_end[i], !closed_end[i], true, at(now));
            door_model_tick(&m, at(now));
            const door_snapshot_t d = door_model_snapshot(&m);
            always_settled = always_settled && d.settled && door_snapshot_at_rest(&d);
        }
        CHECK(changed);
        CHECK(always_settled);
    }
}

int main(void)
{
    const uint32_t starts[2] = {0u, UINT32_MAX - 3000u};
    for (unsigned i = 0; i < 2u; i++) {
        g_t0 = starts[i];
        RUN_TEST(test_unknown_until_first_levels);
        RUN_TEST(test_end_position_published_before_settle);
        RUN_TEST(test_end_reeds_settle_after_delay_and_reverse_margin);
        RUN_TEST(test_unconfirmed_pulse_restarts_the_settle_time);
        RUN_TEST(test_pulse_from_closed_is_opening_at_once);
        RUN_TEST(test_pulse_from_open_is_closing_at_once);
        RUN_TEST(test_no_departure_within_confirm_returns_to_closed);
        RUN_TEST(test_remote_departure_is_opening_until_the_window);
        RUN_TEST(test_arrival_at_open_is_open_and_measures_travel);
        RUN_TEST(test_return_to_the_same_reed_counts_as_arrival);
        RUN_TEST(test_pulse_from_partial_is_moving_with_window_from_pulse);
        RUN_TEST(test_start_between_reeds_is_moving_then_partial);
        RUN_TEST(test_both_reeds_shorter_than_fault_is_moving);
        RUN_TEST(test_both_reeds_for_fault_ms_is_fault);
        RUN_TEST(test_short_both_during_the_delay_keeps_our_pulse);
        RUN_TEST(test_short_both_ending_after_the_confirmation_time);
        RUN_TEST(test_short_both_then_leaving_the_reed_is_our_departure);
        RUN_TEST(test_pulse_ignored_while_both_reeds_closed);
        RUN_TEST(test_second_pulse_restarts_the_confirmation_time);
        RUN_TEST(test_fault_clears_by_levels_without_unknown);
        RUN_TEST(test_fault_clears_only_when_one_reed_stays_open);
        RUN_TEST(test_window_follows_settings);
        RUN_TEST(test_confirm_follows_settings);
        RUN_TEST(test_settings_change_applies_from_next_motion);
        RUN_TEST(test_at_rest);
        RUN_TEST(test_unsteady_reeds_are_not_at_rest);
        RUN_TEST(test_end_stays_settled_across_the_clock_wrap);
    }
    return MINITEST_RESULT();
}
