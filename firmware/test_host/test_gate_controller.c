// Host tests for gate_controller: at most one relay pulse per Home command, by the commands table and the
// errors section of the spec. A rig feeds the real door model with scripted reed levels every 10 ms, steps
// the controller with the model's snapshot, gives each started pulse back to the model in the same step and
// records the pulses. Every time is relative to g_t0; the whole file runs from t0 = 0 and from just before
// the uint32_t wrap.
#include <stdbool.h>
#include <stdint.h>

#include "door_model.h"
#include "gate_config.h"
#include "gate_controller.h"
#include "gate_settings.h"
#include "minitest.h"

// Windows of the default settings (30, 30, 10), spec "Таймінги".
#define CONFIRM_MS 13500u
#define WINDOW_MS 97000u
#define MAX_WAIT_MS 125500u
#define MAX_COMMAND_MS 264500u
// An end reed settles after DOOR_END_SETTLE_MS + D + DOOR_REVERSE_MARGIN_MS.
#define SETTLE_MS 15000u
#define SETTLED_AT_MS 3000u

static uint32_t g_t0;

static uint32_t at(uint32_t ms)
{
    return g_t0 + ms;
}

typedef struct rig {
    door_model_t model;
    gate_controller_t ctrl;
    bool levels_known;  // the reed filters have given their levels
    bool closed_reed;
    bool open_reed;
    bool unsteady;      // a reed filter is off the edge of its level: a level change may be under way
    bool refuse;        // the relay refuses every pulse
    uint32_t now;       // relative time of the last step
    unsigned asked;     // pulse requests to the relay, accepted or refused
    unsigned accepted;  // requests the relay accepted
    unsigned pulses;    // steps that reported a started pulse
    uint32_t last_pulse;
} rig_t;

static bool relay(void *ctx)
{
    rig_t *r = ctx;
    r->asked++;
    if (r->refuse) {
        return false;
    }
    r->accepted++;
    return true;
}

static void rig_init(rig_t *r)
{
    *r = (rig_t){.levels_known = false};
    gate_settings_t s;
    gate_settings_defaults(&s);
    door_model_init(&r->model, &s, at(0));
    gate_controller_init(&r->ctrl, at(0), relay, r);
}

// A rig whose reed filters give their first levels at `start` (relative; it may be below 0 and wrap).
static void rig_start_at(rig_t *r, bool closed_reed, bool open_reed, uint32_t start)
{
    rig_init(r);
    r->now = start;
    r->levels_known = true;
    r->closed_reed = closed_reed;
    r->open_reed = open_reed;
    door_model_on_reeds(&r->model, closed_reed, open_reed, true, at(start));
}

// A rig whose reed filters give their first levels at t0.
static void rig_start(rig_t *r, bool closed_reed, bool open_reed)
{
    rig_start_at(r, closed_reed, open_reed, 0u);
}

// One task step, in the order of the gate task: levels, model tick, controller, pulse back to the model.
static void step(rig_t *r)
{
    r->now += GATE_STEP_MS;
    const uint32_t now = at(r->now);
    if (r->levels_known) {
        door_model_on_reeds(&r->model, r->closed_reed, r->open_reed, !r->unsteady, now);
    }
    door_model_tick(&r->model, now);
    const door_snapshot_t door = door_model_snapshot(&r->model);
    const unsigned accepted_before = r->accepted;
    const bool started = gate_controller_step(&r->ctrl, &door, now);
    CHECK(started == (r->accepted != accepted_before));
    if (started) {
        r->pulses++;
        r->last_pulse = r->now;
        door_model_on_pulse(&r->model, now);
    }
}

// Steps up to `ms`; by subtraction, so a rig started below 0 runs through the wrap.
static void run_to(rig_t *r, uint32_t ms)
{
    while ((int32_t)(ms - r->now) > 0) {
        step(r);
    }
}

// Sets the reed levels from the next step on.
static void reeds(rig_t *r, bool closed_reed, bool open_reed)
{
    r->levels_known = true;
    r->closed_reed = closed_reed;
    r->open_reed = open_reed;
}

// Runs to `ms` with the door bouncing on one reed: 2 s on it, 1 s off, so it never settles there and never
// stays between the reeds for a travel window.
static void run_bouncing_to(rig_t *r, uint32_t ms, bool on_closed_reed)
{
    while (r->now < ms) {
        const bool on = (r->now + GATE_STEP_MS) % 3000u < 2000u;
        reeds(r, on_closed_reed && on, !on_closed_reed && on);
        step(r);
    }
}

// A settings change on the page reaches the model and the controller together, as in the gate task.
static void set_settings(rig_t *r, const gate_settings_t *s)
{
    door_model_set_settings(&r->model, s);
    gate_controller_set_settings(&r->ctrl, s);
}

static void command(rig_t *r, gate_cmd_t cmd)
{
    gate_controller_command(&r->ctrl, cmd, at(r->now));
}

static bool busy(const rig_t *r)
{
    return gate_controller_busy(&r->ctrl);
}

static gate_error_t error(const rig_t *r)
{
    return gate_controller_last_error(&r->ctrl);
}

// The door settled on one reed at 3000: its levels come the settle time earlier (default settings).
static void settled_on(rig_t *r, bool closed_reed)
{
    rig_start_at(r, closed_reed, !closed_reed, SETTLED_AT_MS - SETTLE_MS);
    run_to(r, SETTLED_AT_MS);
}

// The door started between the reeds and stood there for a travel window: PARTIAL at 97000.
static void partial(rig_t *r)
{
    rig_start(r, false, false);
    run_to(r, WINDOW_MS);
    CHECK(door_model_snapshot(&r->model).state == GATE_STATE_PARTIAL);
}

static void test_open_from_settled_closed_pulses_once(void)
{
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == 3010);
    CHECK(busy(&r));

    run_to(&r, 13010);  // the pre-motion delay
    reeds(&r, false, false);
    run_to(&r, 43000);
    CHECK(busy(&r));
    reeds(&r, false, true);  // on "open" from 43010
    run_to(&r, 43000u + SETTLE_MS);
    CHECK(busy(&r));
    run_to(&r, 43010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_to(&r, 100000);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 1);
}

static void test_close_from_settled_closed_succeeds_without_pulse(void)
{
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_CLOSE);
    CHECK(busy(&r));
    run_to(&r, 3010);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_to(&r, 60000);
    CHECK(r.asked == 0);
}

static void test_close_from_settled_open_pulses_once(void)
{
    rig_t r;
    settled_on(&r, false);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 3010);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == 3010);

    run_to(&r, 13010);
    reeds(&r, false, false);
    run_to(&r, 43000);
    reeds(&r, true, false);  // on "closed" from 43010
    run_to(&r, 43000u + SETTLE_MS);
    CHECK(busy(&r));
    run_to(&r, 43010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_to(&r, 100000);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 1);
}

static void test_open_from_settled_open_succeeds_without_pulse(void)
{
    rig_t r;
    settled_on(&r, false);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_to(&r, 60000);
    CHECK(r.asked == 0);
}

// CLOSED or OPEN before the settle time: the command waits for it, then follows the table.
static void check_waits_before_settle(void)
{
    rig_t r;
    rig_start(&r, true, false);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, SETTLE_MS - 10u);
    CHECK(r.asked == 0);
    CHECK(busy(&r));
    run_to(&r, SETTLE_MS);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == SETTLE_MS);

    rig_start(&r, true, false);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, SETTLE_MS - 10u);
    CHECK(busy(&r));
    run_to(&r, SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.asked == 0);

    rig_start(&r, false, true);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, SETTLE_MS - 10u);
    CHECK(r.asked == 0);
    run_to(&r, SETTLE_MS);
    CHECK(r.pulses == 1);
}

// OPENING after the remote took the door off "closed": both commands wait for the travel to end.
static void check_waits_while_opening(void)
{
    rig_t r;
    settled_on(&r, true);
    reeds(&r, false, false);
    run_to(&r, 5000);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_OPENING);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 35000);
    CHECK(r.asked == 0);
    reeds(&r, false, true);  // on "open" from 35010
    run_to(&r, 35000u + SETTLE_MS);
    CHECK(r.asked == 0);
    CHECK(busy(&r));
    run_to(&r, 35010u + SETTLE_MS);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == 35010u + SETTLE_MS);

    settled_on(&r, true);
    reeds(&r, false, false);
    run_to(&r, 5000);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 35000);
    reeds(&r, false, true);
    run_to(&r, 35000u + SETTLE_MS);
    CHECK(busy(&r));
    run_to(&r, 35010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.asked == 0);
}

static void check_waits_while_closing(void)
{
    rig_t r;
    settled_on(&r, false);
    reeds(&r, false, false);
    run_to(&r, 5000);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_CLOSING);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 35000);
    CHECK(r.asked == 0);
    reeds(&r, true, false);  // on "closed" from 35010
    run_to(&r, 35000u + SETTLE_MS);
    CHECK(r.asked == 0);
    CHECK(busy(&r));
    run_to(&r, 35010u + SETTLE_MS);
    CHECK(r.pulses == 1);
}

// MOVING after a start between the reeds: the command waits until PARTIAL.
static void check_waits_while_moving(void)
{
    rig_t r;
    rig_start(&r, false, false);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, WINDOW_MS - 10u);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_MOVING);
    CHECK(r.asked == 0);
    CHECK(busy(&r));
    run_to(&r, WINDOW_MS);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == WINDOW_MS);
}

// UNKNOWN before the first reed levels: the command waits, then settles on the levels it gets.
static void check_waits_while_unknown(void)
{
    rig_t r;
    rig_init(&r);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 5000);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_UNKNOWN);
    CHECK(r.asked == 0);
    CHECK(busy(&r));
    reeds(&r, true, false);  // first levels at 5010
    run_to(&r, 5000u + SETTLE_MS);
    CHECK(r.asked == 0);
    run_to(&r, 5010u + SETTLE_MS);
    CHECK(r.pulses == 1);
}

static void test_commands_wait_before_settle_and_while_opening_closing_moving_unknown(void)
{
    check_waits_before_settle();
    check_waits_while_opening();
    check_waits_while_closing();
    check_waits_while_moving();
    check_waits_while_unknown();
}

static void test_partial_pulses_once_for_both_commands(void)
{
    const gate_cmd_t cmds[2] = {GATE_CMD_OPEN, GATE_CMD_CLOSE};
    for (unsigned i = 0; i < 2u; i++) {
        rig_t r;
        partial(&r);
        command(&r, cmds[i]);
        run_to(&r, WINDOW_MS + 10u);
        CHECK(r.pulses == 1);
        CHECK(busy(&r));
        run_to(&r, WINDOW_MS + 60000u);  // the door does not reach a reed yet
        CHECK(r.pulses == 1);
        CHECK(r.asked == 1);
    }
}

static void test_fault_refuses_with_sensor_fault(void)
{
    const gate_cmd_t cmds[2] = {GATE_CMD_OPEN, GATE_CMD_CLOSE};
    for (unsigned i = 0; i < 2u; i++) {
        rig_t r;
        settled_on(&r, true);
        reeds(&r, true, true);
        run_to(&r, 5000);
        CHECK(door_model_snapshot(&r.model).state == GATE_STATE_FAULT);
        command(&r, cmds[i]);
        run_to(&r, 5010);
        CHECK(!busy(&r));
        CHECK(error(&r) == GATE_ERR_SENSOR_FAULT);
        run_to(&r, 20000);
        CHECK(r.asked == 0);
    }

    // A command waiting for the door ends at the entry into FAULT.
    rig_t r;
    rig_start(&r, false, false);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 5000);
    reeds(&r, true, true);
    run_to(&r, 5000 + DOOR_FAULT_MS);
    CHECK(busy(&r));
    run_to(&r, 5010 + DOOR_FAULT_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_SENSOR_FAULT);
    CHECK(r.asked == 0);
}

static void test_close_right_after_open_waits_through_delay(void)
{
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010);
    CHECK(r.pulses == 1);
    run_to(&r, 3210);
    command(&r, GATE_CMD_CLOSE);
    // The door stays on "closed" through the pre-motion delay: no success there, no pulse.
    while (r.now < 13010) {
        step(&r);
        CHECK(busy(&r));
        CHECK(error(&r) == GATE_ERR_NONE);
    }
    reeds(&r, false, false);
    run_to(&r, 43000);
    reeds(&r, false, true);  // on "open" from 43010
    while (r.now < 43000u + SETTLE_MS) {
        step(&r);
        CHECK(busy(&r));
    }
    CHECK(r.pulses == 1);
    run_to(&r, 43010u + SETTLE_MS);  // settled OPEN
    CHECK(r.pulses == 2);
    CHECK(r.last_pulse == 43010u + SETTLE_MS);
    run_to(&r, 47010u + SETTLE_MS);
    CHECK(r.pulses == 2);
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_CLOSED);
}

static void test_wait_longer_than_max_wait_is_travel_timeout_without_pulse(void)
{
    rig_t r;
    rig_start(&r, false, false);
    command(&r, GATE_CMD_OPEN);
    run_bouncing_to(&r, MAX_WAIT_MS - 10u, true);
    CHECK(busy(&r));
    run_bouncing_to(&r, MAX_WAIT_MS, true);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    run_bouncing_to(&r, MAX_WAIT_MS + 60000u, true);
    CHECK(r.asked == 0);
}

static void test_leaving_target_during_settle_until_max_length_is_travel_timeout(void)
{
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);  // arrives at 3000
    run_to(&r, 5000);
    CHECK(r.pulses == 1);
    reeds(&r, false, false);
    run_to(&r, 35000);
    // On "open", but the door keeps leaving it before the settle time.
    run_bouncing_to(&r, 3000u + MAX_COMMAND_MS - 10u, false);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_bouncing_to(&r, 3000u + MAX_COMMAND_MS, false);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    run_to(&r, 3000u + MAX_COMMAND_MS + 60000u);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 1);
}

// CLOSE pulsed from settled OPEN at 3010; the door touches "closed" for 2 s and comes back to "open",
// where it settles at 70010 + SETTLE_MS.
static void run_obstacle(rig_t *r)
{
    settled_on(r, false);
    command(r, GATE_CMD_CLOSE);
    run_to(r, 10000);
    CHECK(r->pulses == 1);
    reeds(r, false, false);
    run_to(r, 40000);
    reeds(r, true, false);
    run_to(r, 42000);
    CHECK(busy(r));
    CHECK(error(r) == GATE_ERR_NONE);
    reeds(r, false, false);
    run_to(r, 70000);
    CHECK(busy(r));
    reeds(r, false, true);
    run_to(r, 70000u + SETTLE_MS);
    CHECK(busy(r));
    run_to(r, 70010u + SETTLE_MS);
}

static void test_close_from_open_touch_closed_and_back_is_obstacle(void)
{
    rig_t r;
    run_obstacle(&r);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_OBSTACLE);
    run_to(&r, 150000);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 1);
}

static void test_command_without_own_pulse_follows_the_table_on_return(void)
{
    rig_t r;
    settled_on(&r, false);
    reeds(&r, false, false);  // the remote closes the door
    run_to(&r, 5000);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 20000);
    CHECK(r.asked == 0);
    reeds(&r, false, true);  // back on "open" from 20010: the drive reversed
    run_to(&r, 20000u + SETTLE_MS);
    CHECK(r.asked == 0);
    CHECK(busy(&r));
    run_to(&r, 20010u + SETTLE_MS);
    CHECK(r.pulses == 1);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);

    run_to(&r, 40000);
    reeds(&r, false, false);
    run_to(&r, 70000);
    reeds(&r, true, false);  // on "closed" from 70010
    run_to(&r, 70000u + SETTLE_MS);
    CHECK(busy(&r));
    run_to(&r, 70010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.pulses == 1);
}

static void test_no_confirm_when_departures_do_not_grow(void)
{
    const bool on_closed[2] = {true, false};
    for (unsigned i = 0; i < 2u; i++) {
        rig_t r;
        settled_on(&r, on_closed[i]);
        command(&r, on_closed[i] ? GATE_CMD_OPEN : GATE_CMD_CLOSE);
        run_to(&r, 3010);
        CHECK(r.pulses == 1);
        run_to(&r, 3010u + CONFIRM_MS - 10u);
        CHECK(busy(&r));
        run_to(&r, 3010u + CONFIRM_MS);
        CHECK(!busy(&r));
        CHECK(error(&r) == GATE_ERR_NO_CONFIRM);
        run_to(&r, 60000);
        CHECK(r.pulses == 1);
        CHECK(r.asked == 1);
    }
}

static void test_wrong_direction_from_partial(void)
{
    // OPEN from PARTIAL, and the drive closes the door.
    rig_t r;
    partial(&r);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 100000);
    CHECK(r.pulses == 1);
    reeds(&r, true, false);  // on "closed" from 100010
    run_to(&r, 100000u + SETTLE_MS);
    CHECK(busy(&r));
    run_to(&r, 100010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_WRONG_DIRECTION);

    // CLOSE from PARTIAL that ends on "open" is a wrong direction too, not an obstacle.
    partial(&r);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 100000);
    CHECK(r.pulses == 1);
    reeds(&r, false, true);  // on "open" from 100010
    run_to(&r, 100010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_WRONG_DIRECTION);
    run_to(&r, 150000);
    CHECK(r.pulses == 1);
}

static void test_travel_timeout_when_window_expires_after_pulse(void)
{
    // Left "closed" after the pulse and never reached a reed.
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 5000);
    reeds(&r, false, false);
    run_to(&r, 5000u + WINDOW_MS);
    CHECK(busy(&r));
    run_to(&r, 5010u + WINDOW_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    CHECK(r.pulses == 1);

    // Pulsed from PARTIAL at 97010 and stayed between the reeds: the window counts from the pulse.
    partial(&r);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, WINDOW_MS + 10u + WINDOW_MS - 10u);
    CHECK(busy(&r));
    run_to(&r, WINDOW_MS + 10u + WINDOW_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    run_to(&r, 3u * WINDOW_MS);
    CHECK(r.pulses == 1);
}

static void test_fault_clears_error_without_new_command(void)
{
    rig_t r;
    settled_on(&r, true);
    reeds(&r, true, true);
    run_to(&r, 4000);  // both reeds closed since 3010
    CHECK(error(&r) == GATE_ERR_NONE);
    run_to(&r, 4010);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_FAULT);
    CHECK(error(&r) == GATE_ERR_SENSOR_FAULT);
    CHECK(!busy(&r));
    run_to(&r, 6000);
    CHECK(error(&r) == GATE_ERR_SENSOR_FAULT);
    reeds(&r, true, false);
    run_to(&r, 7000);  // "open" open since 6010
    CHECK(error(&r) == GATE_ERR_SENSOR_FAULT);
    run_to(&r, 7010);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_CLOSED);
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(!busy(&r));
    CHECK(r.asked == 0);
}

static void test_obstacle_then_fault_then_clear_leaves_no_error(void)
{
    rig_t r;
    run_obstacle(&r);
    CHECK(error(&r) == GATE_ERR_OBSTACLE);
    reeds(&r, true, true);
    run_to(&r, r.now + 5000u);
    CHECK(error(&r) == GATE_ERR_SENSOR_FAULT);
    reeds(&r, false, true);
    run_to(&r, r.now + 10000u);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_OPEN);
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(!busy(&r));
    CHECK(r.pulses == 1);
}

static void test_new_command_replaces_without_error_and_same_command_changes_nothing(void)
{
    // The same command again keeps the running one and its arrival time.
    rig_t r;
    rig_start(&r, false, false);
    command(&r, GATE_CMD_OPEN);
    run_bouncing_to(&r, 50000, true);
    command(&r, GATE_CMD_OPEN);
    run_bouncing_to(&r, MAX_WAIT_MS, true);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);

    // A new command clears the last error.
    command(&r, GATE_CMD_OPEN);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);

    // Another command replaces the running one without an error and with its own arrival time.
    rig_start(&r, false, false);
    command(&r, GATE_CMD_OPEN);
    run_bouncing_to(&r, 50000, true);
    command(&r, GATE_CMD_CLOSE);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_CLOSED);
    run_bouncing_to(&r, 50000u + MAX_WAIT_MS - 10u, true);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_bouncing_to(&r, 50000u + MAX_WAIT_MS, true);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    CHECK(r.asked == 0);
}

static void test_replaced_command_after_its_pulse_waits_and_pulses_at_most_once(void)
{
    // The door opens after the pulse of OPEN; CLOSE, given in the delay, pulses once from settled OPEN and
    // the drive does not take it.
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 5000);
    CHECK(r.pulses == 1);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 13010);
    reeds(&r, false, false);
    run_to(&r, 43000);
    reeds(&r, false, true);  // on "open" from 43010
    run_to(&r, 43000u + SETTLE_MS);
    CHECK(r.pulses == 1);
    run_to(&r, 43010u + SETTLE_MS);
    CHECK(r.pulses == 2);
    run_to(&r, 43000u + SETTLE_MS + CONFIRM_MS);
    CHECK(busy(&r));
    run_to(&r, 43010u + SETTLE_MS + CONFIRM_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NO_CONFIRM);
    run_to(&r, 150000);
    CHECK(r.pulses == 2);

    // The drive does not take the pulse of OPEN; CLOSE, given in the delay, finds the door back on "closed",
    // waits for it to settle again from the end of the confirmation time and succeeds without a pulse.
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 5000);
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 3010u + CONFIRM_MS + SETTLE_MS - 10u);
    CHECK(busy(&r));
    run_to(&r, 3010u + CONFIRM_MS + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    run_to(&r, 60000);
    CHECK(r.pulses == 1);
}

static void test_refused_pulse_is_retried_then_no_confirm(void)
{
    rig_t r;
    settled_on(&r, true);
    r.refuse = true;
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010u + CONFIRM_MS - 10u);
    CHECK(busy(&r));
    CHECK(r.asked == CONFIRM_MS / GATE_STEP_MS);  // asked again on every step from 3010
    run_to(&r, 3010u + CONFIRM_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NO_CONFIRM);
    const unsigned asked = r.asked;
    run_to(&r, 60000);
    CHECK(r.asked == asked);
    CHECK(r.pulses == 0);

    // Refused for a second, then accepted: one pulse, and the command goes on.
    settled_on(&r, true);
    r.refuse = true;
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 4000);
    CHECK(r.asked == 100);
    r.refuse = false;
    run_to(&r, 4010);
    CHECK(r.pulses == 1);
    CHECK(busy(&r));
    run_to(&r, 10000);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 101);
}

static void test_settings_change_does_not_change_the_running_command(void)
{
    const gate_settings_t fast = {.open_s = 5, .close_s = 5, .delay_s = 0};
    const uint32_t fast_wait = 25500u;  // 3.5 s + 17 s + 5 s
    CHECK(gate_settings_max_wait_ms(&fast) == fast_wait);

    rig_t r;
    rig_start(&r, false, false);
    command(&r, GATE_CMD_OPEN);
    run_bouncing_to(&r, 1000, true);
    gate_controller_set_settings(&r.ctrl, &fast);
    run_bouncing_to(&r, fast_wait + 1000u, true);
    CHECK(busy(&r));
    run_bouncing_to(&r, MAX_WAIT_MS - 10u, true);
    CHECK(busy(&r));
    run_bouncing_to(&r, MAX_WAIT_MS, true);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);

    // The next command takes the new settings.
    const uint32_t next = MAX_WAIT_MS + 5000u;
    run_bouncing_to(&r, next, true);
    command(&r, GATE_CMD_OPEN);
    run_bouncing_to(&r, next + fast_wait - 10u, true);
    CHECK(busy(&r));
    run_bouncing_to(&r, next + fast_wait, true);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    CHECK(r.asked == 0);
}

// D raised from 2 s to 10 s while OPEN waits for the settle time: the confirmation time of the pulse comes
// from the settings at the pulse (13500), not at the arrival (5500).
static void test_confirmation_time_follows_settings_raised_before_the_pulse(void)
{
    const gate_settings_t short_delay = {.open_s = 30, .close_s = 30, .delay_s = 2};
    gate_settings_t long_delay;
    gate_settings_defaults(&long_delay);
    CHECK(gate_settings_confirm_ms(&short_delay) == 5500u);
    CHECK(gate_settings_confirm_ms(&long_delay) == CONFIRM_MS);

    // The door leaves 8 s after the pulse, inside the new delay: the command goes on to success. The "closed"
    // reed settles by the settings in force, so the pulse comes at 15000.
    rig_t r;
    rig_start(&r, true, false);
    set_settings(&r, &short_delay);
    command(&r, GATE_CMD_OPEN);  // arrives at 0
    run_to(&r, 1000);
    set_settings(&r, &long_delay);
    run_to(&r, SETTLE_MS);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == SETTLE_MS);
    run_to(&r, SETTLE_MS + 8000u);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    reeds(&r, false, false);
    run_to(&r, SETTLE_MS + 38000u);
    reeds(&r, false, true);  // on "open" from SETTLE_MS + 38010
    run_to(&r, SETTLE_MS + 38010u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.pulses == 1);

    // The door does not leave: NO_CONFIRM at the pulse + 13500.
    rig_start(&r, true, false);
    set_settings(&r, &short_delay);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 1000);
    set_settings(&r, &long_delay);
    run_to(&r, SETTLE_MS + CONFIRM_MS - 10u);
    CHECK(busy(&r));
    run_to(&r, SETTLE_MS + CONFIRM_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NO_CONFIRM);
    CHECK(r.pulses == 1);
}

// D lowered from 10 s to 0 while OPEN waits: NO_CONFIRM at the pulse + 3500, when the model gives up the
// pulse too; a remote departure after that is not taken as the command's own.
static void test_confirmation_time_follows_settings_lowered_before_the_pulse(void)
{
    const gate_settings_t no_delay = {.open_s = 30, .close_s = 30, .delay_s = 0};
    CHECK(gate_settings_confirm_ms(&no_delay) == 3500u);

    // The "closed" reed settles by the settings in force: 3 s + 0 s + 2 s.
    const uint32_t pulse_at = 5000u;
    rig_t r;
    rig_start(&r, true, false);
    command(&r, GATE_CMD_OPEN);  // arrives at 0 with the defaults
    run_to(&r, 1000);
    set_settings(&r, &no_delay);
    run_to(&r, pulse_at);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == pulse_at);
    run_to(&r, pulse_at + 3500u - 10u);
    CHECK(busy(&r));
    run_to(&r, pulse_at + 3500u);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_CLOSED);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NO_CONFIRM);

    // The remote opens the door inside the old confirmation time: still NO_CONFIRM, no success.
    run_to(&r, pulse_at + 5000u);
    reeds(&r, false, false);
    run_to(&r, pulse_at + 35000u);
    reeds(&r, false, true);
    run_to(&r, pulse_at + 42000u);
    CHECK(door_model_snapshot(&r.model).state == GATE_STATE_OPEN);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NO_CONFIRM);
    CHECK(r.pulses == 1);
}

static void test_alternating_commands_during_delay_give_one_pulse(void)
{
    // The drive takes the pulse: one pulse until the door has settled on "open".
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010);
    CHECK(r.pulses == 1);
    const gate_cmd_t series[5] = {GATE_CMD_CLOSE, GATE_CMD_OPEN, GATE_CMD_CLOSE, GATE_CMD_OPEN, GATE_CMD_CLOSE};
    for (unsigned i = 0; i < 5u; i++) {
        run_to(&r, 3200u + 200u * i);
        command(&r, series[i]);
    }
    run_to(&r, 13010);
    reeds(&r, false, false);
    run_to(&r, 43000);
    reeds(&r, false, true);
    run_to(&r, 46000);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 1);

    // The drive ignores the pulse: the series ends with CLOSE on settled "closed", no second pulse.
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010);
    for (unsigned i = 0; i < 5u; i++) {
        run_to(&r, 3200u + 200u * i);
        command(&r, series[i]);
    }
    run_to(&r, 120000);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.pulses == 1);
    CHECK(r.asked == 1);
}

// The relay spacing holds between commands even on a snapshot that would allow a pulse at once.
static void test_pulse_starts_keep_the_spacing(void)
{
    rig_t r;
    rig_init(&r);
    const door_snapshot_t door = {.state = GATE_STATE_PARTIAL, .reeds_steady = true};
    gate_controller_command(&r.ctrl, GATE_CMD_OPEN, at(0));
    CHECK(gate_controller_step(&r.ctrl, &door, at(10)));
    gate_controller_command(&r.ctrl, GATE_CMD_CLOSE, at(20));
    uint32_t t = 20;
    unsigned started = 0;
    while (started == 0 && t < 5000u) {
        t += GATE_STEP_MS;
        started += gate_controller_step(&r.ctrl, &door, at(t)) ? 1u : 0u;
    }
    CHECK(started == 1);
    CHECK(t == 10u + GATE_PULSE_SPACING_MS + GATE_PULSE_SPACING_MARGIN_MS);
}

// xorshift32: a fixed sequence for the random snapshots.
static uint32_t next_random(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static void test_no_pulse_without_command(void)
{
    rig_t r;
    rig_init(&r);
    uint32_t seed = 0x2545F491u;
    const uint32_t steps = 10u * 60u * 1000u / GATE_STEP_MS;
    for (uint32_t i = 1; i <= steps; i++) {
        const uint32_t bits = next_random(&seed);
        const door_snapshot_t door = {
            .state = (gate_state_t)(bits % (GATE_STATE_FAULT + 1u)),
            .settled = (bits & 0x100u) != 0,
            .awaiting_departure = (bits & 0x200u) != 0,
            .departures = bits >> 16,
            .window_end_ms = at(i * GATE_STEP_MS) + (bits & 0xFFFFu),
            .reeds_steady = (bits & 0x400u) != 0,
        };
        CHECK(!gate_controller_step(&r.ctrl, &door, at(i * GATE_STEP_MS)));
        CHECK(!busy(&r));
    }
    CHECK(r.asked == 0);
}

static void test_target_is_the_running_command(void)
{
    rig_t r;
    rig_start(&r, false, false);
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_NONE);
    command(&r, GATE_CMD_OPEN);
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_OPEN);
    run_to(&r, 1000);
    command(&r, GATE_CMD_CLOSE);
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_CLOSED);
    run_to(&r, WINDOW_MS + 10u);  // pulsed from PARTIAL at 97000
    CHECK(r.pulses == 1);
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_CLOSED);
    reeds(&r, true, false);  // on "closed" from 97020
    run_to(&r, WINDOW_MS + 10u + SETTLE_MS);
    CHECK(busy(&r));
    run_to(&r, WINDOW_MS + 20u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(gate_controller_target(&r.ctrl) == GATE_TARGET_NONE);
}

// The door leaves a settled end reed by the remote: for REED_STABLE_MS the filter still gives the old level,
// off the edge. Neither a pulse ("open" from "closed") nor "already there" ("close" at "closed") may come from
// that stale level; the command waits, and follows the table once the levels are steady again.
static void test_unsteady_reeds_hold_the_pulse_and_the_success(void)
{
    rig_t r;
    settled_on(&r, true);
    r.unsteady = true;
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3300);
    CHECK(busy(&r));
    CHECK(r.asked == 0);
    r.unsteady = false;  // back on the edge: it was a glitch
    run_to(&r, 3310);
    CHECK(r.pulses == 1);
    CHECK(r.last_pulse == 3310);

    settled_on(&r, true);
    r.unsteady = true;
    command(&r, GATE_CMD_CLOSE);
    run_to(&r, 3300);
    CHECK(busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    r.unsteady = false;
    run_to(&r, 3310);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.asked == 0);

    partial(&r);
    r.unsteady = true;  // the door may be arriving at a reed
    command(&r, GATE_CMD_OPEN);
    run_to(&r, WINDOW_MS + 300u);
    CHECK(busy(&r));
    CHECK(r.asked == 0);
    r.unsteady = false;
    run_to(&r, WINDOW_MS + 310u);
    CHECK(r.pulses == 1);
}

// The levels never steady: the command keeps its wait limit and gives no pulse.
static void test_unsteady_reeds_for_max_wait_is_travel_timeout_without_pulse(void)
{
    rig_t r;
    settled_on(&r, true);
    r.unsteady = true;
    command(&r, GATE_CMD_OPEN);  // arrives at 3000
    run_to(&r, 3000u + MAX_WAIT_MS - 10u);
    CHECK(busy(&r));
    run_to(&r, 3000u + MAX_WAIT_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_TRAVEL_TIMEOUT);
    r.unsteady = false;
    run_to(&r, 3000u + MAX_WAIT_MS + 60000u);
    CHECK(r.asked == 0);
}

// After our pulse the door settles on the target, but a filter is off its edge in that step: the door may be
// leaving again, so the command does not end yet; with the levels steady it ends as a success.
static void test_settled_target_with_unsteady_reeds_does_not_end_the_command(void)
{
    rig_t r;
    settled_on(&r, true);
    command(&r, GATE_CMD_OPEN);
    run_to(&r, 3010);
    CHECK(r.pulses == 1);
    run_to(&r, 13010);
    reeds(&r, false, false);
    run_to(&r, 43000);
    reeds(&r, false, true);  // on "open" from 43010, settled at 43010 + SETTLE_MS
    run_to(&r, 43000u + SETTLE_MS);
    r.unsteady = true;
    run_to(&r, 43300u + SETTLE_MS);
    CHECK(busy(&r));
    r.unsteady = false;
    run_to(&r, 43310u + SETTLE_MS);
    CHECK(!busy(&r));
    CHECK(error(&r) == GATE_ERR_NONE);
    CHECK(r.pulses == 1);
}

int main(void)
{
    const uint32_t starts[2] = {0u, UINT32_MAX - 3000u};
    for (unsigned i = 0; i < 2u; i++) {
        g_t0 = starts[i];
        RUN_TEST(test_open_from_settled_closed_pulses_once);
        RUN_TEST(test_close_from_settled_closed_succeeds_without_pulse);
        RUN_TEST(test_close_from_settled_open_pulses_once);
        RUN_TEST(test_open_from_settled_open_succeeds_without_pulse);
        RUN_TEST(test_commands_wait_before_settle_and_while_opening_closing_moving_unknown);
        RUN_TEST(test_partial_pulses_once_for_both_commands);
        RUN_TEST(test_fault_refuses_with_sensor_fault);
        RUN_TEST(test_close_right_after_open_waits_through_delay);
        RUN_TEST(test_wait_longer_than_max_wait_is_travel_timeout_without_pulse);
        RUN_TEST(test_leaving_target_during_settle_until_max_length_is_travel_timeout);
        RUN_TEST(test_close_from_open_touch_closed_and_back_is_obstacle);
        RUN_TEST(test_command_without_own_pulse_follows_the_table_on_return);
        RUN_TEST(test_no_confirm_when_departures_do_not_grow);
        RUN_TEST(test_wrong_direction_from_partial);
        RUN_TEST(test_travel_timeout_when_window_expires_after_pulse);
        RUN_TEST(test_fault_clears_error_without_new_command);
        RUN_TEST(test_obstacle_then_fault_then_clear_leaves_no_error);
        RUN_TEST(test_new_command_replaces_without_error_and_same_command_changes_nothing);
        RUN_TEST(test_replaced_command_after_its_pulse_waits_and_pulses_at_most_once);
        RUN_TEST(test_refused_pulse_is_retried_then_no_confirm);
        RUN_TEST(test_settings_change_does_not_change_the_running_command);
        RUN_TEST(test_confirmation_time_follows_settings_raised_before_the_pulse);
        RUN_TEST(test_confirmation_time_follows_settings_lowered_before_the_pulse);
        RUN_TEST(test_alternating_commands_during_delay_give_one_pulse);
        RUN_TEST(test_pulse_starts_keep_the_spacing);
        RUN_TEST(test_no_pulse_without_command);
        RUN_TEST(test_target_is_the_running_command);
        RUN_TEST(test_unsteady_reeds_hold_the_pulse_and_the_success);
        RUN_TEST(test_unsteady_reeds_for_max_wait_is_travel_timeout_without_pulse);
        RUN_TEST(test_settled_target_with_unsteady_reeds_does_not_end_the_command);
    }
    return MINITEST_RESULT();
}
