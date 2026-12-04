// Host tests for gate_view: what Home is shown for each published status, by the table in the
// "Состояние в Home" section of the spec, for Closure, Window Covering and Door Lock.
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "gate_status.h"
#include "gate_view.h"
#include "minitest.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static const gate_state_t all_states[] = {GATE_STATE_UNKNOWN, GATE_STATE_CLOSED,  GATE_STATE_OPEN,
                                          GATE_STATE_OPENING, GATE_STATE_CLOSING, GATE_STATE_MOVING,
                                          GATE_STATE_PARTIAL, GATE_STATE_FAULT};

// The door stands in these states: no motion is shown.
static const gate_state_t standing_states[] = {GATE_STATE_UNKNOWN, GATE_STATE_CLOSED, GATE_STATE_OPEN,
                                               GATE_STATE_PARTIAL, GATE_STATE_FAULT};

// A view of `state` with a command towards `target` running, or none with GATE_TARGET_NONE.
static gate_view_t view_of(gate_state_t state, gate_target_t target)
{
    const gate_status_t s = {
        .state = state, .busy = target != GATE_TARGET_NONE, .error = GATE_ERR_NONE, .target = target};
    gate_view_t v;
    gate_view_init(&v);
    gate_view_update(&v, &s);
    return v;
}

static gate_view_t idle(gate_state_t state)
{
    return view_of(state, GATE_TARGET_NONE);
}

static gate_goal_t goal_of(gate_target_t target)
{
    return target == GATE_TARGET_OPEN ? GATE_GOAL_OPEN : GATE_GOAL_CLOSED;
}

static void test_init_shows_nothing_known(void)
{
    gate_view_t v;
    gate_view_init(&v);
    CHECK(v.position == GATE_POSITION_UNKNOWN);
    CHECK(v.motion == GATE_MOTION_NONE);
    CHECK(!v.fault);
    CHECK(!v.busy);
    CHECK(v.error == GATE_ERR_NONE);
    CHECK(v.target == GATE_TARGET_NONE);
}

static void test_each_state_gives_position_motion_fault(void)
{
    static const struct {
        gate_state_t state;
        gate_position_t position;
        gate_motion_t motion;
        bool fault;
    } rows[] = {
        {GATE_STATE_UNKNOWN, GATE_POSITION_UNKNOWN, GATE_MOTION_NONE, false},
        {GATE_STATE_CLOSED, GATE_POSITION_CLOSED, GATE_MOTION_NONE, false},
        {GATE_STATE_OPEN, GATE_POSITION_OPEN, GATE_MOTION_NONE, false},
        {GATE_STATE_OPENING, GATE_POSITION_PARTIAL, GATE_MOTION_OPENING, false},
        {GATE_STATE_CLOSING, GATE_POSITION_PARTIAL, GATE_MOTION_CLOSING, false},
        {GATE_STATE_MOVING, GATE_POSITION_PARTIAL, GATE_MOTION_UNKNOWN, false},
        {GATE_STATE_PARTIAL, GATE_POSITION_PARTIAL, GATE_MOTION_NONE, false},
        {GATE_STATE_FAULT, GATE_POSITION_UNKNOWN, GATE_MOTION_NONE, true},
    };
    for (size_t i = 0; i < COUNT(rows); i++) {
        const gate_view_t v = idle(rows[i].state);
        CHECK(v.position == rows[i].position);
        CHECK(v.motion == rows[i].motion);
        CHECK(v.fault == rows[i].fault);
    }
}

// Each status replaces the last one: nothing of an earlier state is kept.
static void test_update_follows_the_latest_status(void)
{
    gate_view_t v;
    gate_view_init(&v);
    const gate_status_t closing = {GATE_STATE_CLOSING, true, GATE_ERR_NONE, GATE_TARGET_OPEN};
    gate_view_update(&v, &closing);
    CHECK(v.busy);
    CHECK(v.target == GATE_TARGET_OPEN);
    const gate_status_t back_open = {GATE_STATE_OPEN, false, GATE_ERR_OBSTACLE, GATE_TARGET_NONE};
    gate_view_update(&v, &back_open);
    CHECK(v.position == GATE_POSITION_OPEN);
    CHECK(v.motion == GATE_MOTION_NONE);
    CHECK(!v.busy);
    CHECK(v.error == GATE_ERR_OBSTACLE);
    CHECK(v.target == GATE_TARGET_NONE);
    const gate_status_t fault = {GATE_STATE_FAULT, false, GATE_ERR_SENSOR_FAULT, GATE_TARGET_NONE};
    gate_view_update(&v, &fault);
    CHECK(v.fault);
    CHECK(v.error == GATE_ERR_SENSOR_FAULT);
    const gate_status_t left_fault = {GATE_STATE_MOVING, false, GATE_ERR_NONE, GATE_TARGET_NONE};
    gate_view_update(&v, &left_fault);
    CHECK(!v.fault);
    CHECK(v.error == GATE_ERR_NONE);
}

static void test_active_while_moving_or_running_a_command(void)
{
    CHECK(!gate_view_active(&(gate_view_t){0}));
    for (size_t i = 0; i < COUNT(standing_states); i++) {
        gate_view_t v = idle(standing_states[i]);
        CHECK(!gate_view_active(&v));
        v = view_of(standing_states[i], GATE_TARGET_OPEN);
        CHECK(gate_view_active(&v));
    }
    gate_view_t v = idle(GATE_STATE_OPENING);
    CHECK(gate_view_active(&v));
    v = idle(GATE_STATE_CLOSING);
    CHECK(gate_view_active(&v));
    v = idle(GATE_STATE_MOVING);
    CHECK(gate_view_active(&v));
}

static void test_closure_target_with_and_without_command(void)
{
    // A running command shows its own target in every state.
    const gate_target_t targets[] = {GATE_TARGET_OPEN, GATE_TARGET_CLOSED};
    for (size_t i = 0; i < COUNT(all_states); i++) {
        for (size_t t = 0; t < COUNT(targets); t++) {
            const gate_view_t v = view_of(all_states[i], targets[t]);
            CHECK(gate_view_closure_target(&v) == goal_of(targets[t]));
        }
    }

    static const struct {
        gate_state_t state;
        gate_goal_t goal;
    } rows[] = {
        {GATE_STATE_UNKNOWN, GATE_GOAL_KEEP}, {GATE_STATE_CLOSED, GATE_GOAL_CLOSED},
        {GATE_STATE_OPEN, GATE_GOAL_OPEN},    {GATE_STATE_OPENING, GATE_GOAL_OPEN},
        {GATE_STATE_CLOSING, GATE_GOAL_CLOSED}, {GATE_STATE_MOVING, GATE_GOAL_KEEP},
        {GATE_STATE_PARTIAL, GATE_GOAL_KEEP}, {GATE_STATE_FAULT, GATE_GOAL_KEEP},
    };
    for (size_t i = 0; i < COUNT(rows); i++) {
        const gate_view_t v = idle(rows[i].state);
        CHECK(gate_view_closure_target(&v) == rows[i].goal);
    }
}

static void test_wc_target_and_position(void)
{
    // Position: 10000 only on the "closed" reed, 0 for everything between the reeds, null when unknown.
    static const struct {
        gate_state_t state;
        gate_goal_t position;
        gate_goal_t idle_target;
    } rows[] = {
        {GATE_STATE_UNKNOWN, GATE_GOAL_NULL, GATE_GOAL_NULL},
        {GATE_STATE_CLOSED, GATE_GOAL_CLOSED, GATE_GOAL_CLOSED},
        {GATE_STATE_OPEN, GATE_GOAL_OPEN, GATE_GOAL_OPEN},
        {GATE_STATE_OPENING, GATE_GOAL_OPEN, GATE_GOAL_OPEN},
        {GATE_STATE_CLOSING, GATE_GOAL_OPEN, GATE_GOAL_CLOSED},
        {GATE_STATE_MOVING, GATE_GOAL_OPEN, GATE_GOAL_OPEN},
        {GATE_STATE_PARTIAL, GATE_GOAL_OPEN, GATE_GOAL_OPEN},
        {GATE_STATE_FAULT, GATE_GOAL_NULL, GATE_GOAL_NULL},
    };
    for (size_t i = 0; i < COUNT(rows); i++) {
        const gate_view_t v = idle(rows[i].state);
        CHECK(gate_view_wc_position(&v) == rows[i].position);
        CHECK(gate_view_wc_target(&v) == rows[i].idle_target);
    }

    // A running command shows its own target; the position does not depend on it.
    const gate_target_t targets[] = {GATE_TARGET_OPEN, GATE_TARGET_CLOSED};
    for (size_t i = 0; i < COUNT(rows); i++) {
        for (size_t t = 0; t < COUNT(targets); t++) {
            const gate_view_t v = view_of(rows[i].state, targets[t]);
            CHECK(gate_view_wc_target(&v) == goal_of(targets[t]));
            CHECK(gate_view_wc_position(&v) == rows[i].position);
        }
    }

    // The target is never "leave as it is".
    for (size_t i = 0; i < COUNT(all_states); i++) {
        const gate_view_t v = idle(all_states[i]);
        CHECK(gate_view_wc_target(&v) != GATE_GOAL_KEEP);
        CHECK(gate_view_wc_position(&v) != GATE_GOAL_KEEP);
    }
}

static void test_wc_operation(void)
{
    // A known direction is shown as it is, whatever the command waits for.
    const gate_target_t any_target[] = {GATE_TARGET_NONE, GATE_TARGET_OPEN, GATE_TARGET_CLOSED};
    for (size_t t = 0; t < COUNT(any_target); t++) {
        gate_view_t v = view_of(GATE_STATE_OPENING, any_target[t]);
        CHECK(gate_view_wc_operation(&v) == GATE_OP_OPENING);
        v = view_of(GATE_STATE_CLOSING, any_target[t]);
        CHECK(gate_view_wc_operation(&v) == GATE_OP_CLOSING);
    }

    // Motion without a direction: by the command's target, without one Stall.
    gate_view_t v = view_of(GATE_STATE_MOVING, GATE_TARGET_OPEN);
    CHECK(gate_view_wc_operation(&v) == GATE_OP_OPENING);
    v = view_of(GATE_STATE_MOVING, GATE_TARGET_CLOSED);
    CHECK(gate_view_wc_operation(&v) == GATE_OP_CLOSING);
    v = idle(GATE_STATE_MOVING);
    CHECK(gate_view_wc_operation(&v) == GATE_OP_STALL);

    // A standing door: with a command the SDK's value from the command's target stays; without one Stall.
    for (size_t i = 0; i < COUNT(standing_states); i++) {
        v = view_of(standing_states[i], GATE_TARGET_OPEN);
        CHECK(gate_view_wc_operation(&v) == GATE_OP_LEAVE);
        v = view_of(standing_states[i], GATE_TARGET_CLOSED);
        CHECK(gate_view_wc_operation(&v) == GATE_OP_LEAVE);
        v = idle(standing_states[i]);
        CHECK(gate_view_wc_operation(&v) == GATE_OP_STALL);
    }
}

static void test_lock_state_in_every_state(void)
{
    static const struct {
        gate_state_t state;
        gate_lock_t lock;
    } rows[] = {
        {GATE_STATE_UNKNOWN, GATE_LOCK_NULL},       {GATE_STATE_CLOSED, GATE_LOCK_LOCKED},
        {GATE_STATE_OPEN, GATE_LOCK_UNLOCKED},      {GATE_STATE_OPENING, GATE_LOCK_UNLOCKED},
        {GATE_STATE_CLOSING, GATE_LOCK_UNLOCKED},   {GATE_STATE_MOVING, GATE_LOCK_UNLOCKED},
        {GATE_STATE_PARTIAL, GATE_LOCK_UNLOCKED},   {GATE_STATE_FAULT, GATE_LOCK_NULL},
    };
    for (size_t i = 0; i < COUNT(rows); i++) {
        gate_view_t v = idle(rows[i].state);
        CHECK(gate_view_lock_state(&v) == rows[i].lock);
        // A running command does not change what the lock shows.
        v = view_of(rows[i].state, GATE_TARGET_OPEN);
        CHECK(gate_view_lock_state(&v) == rows[i].lock);
    }
}

static void test_failure_kind(void)
{
    static const struct {
        gate_error_t error;
        gate_failure_t failure;
    } rows[] = {
        {GATE_ERR_NONE, GATE_FAILURE_NONE},
        {GATE_ERR_NO_CONFIRM, GATE_FAILURE_POSITION},
        {GATE_ERR_OBSTACLE, GATE_FAILURE_OBSTACLE},
        {GATE_ERR_WRONG_DIRECTION, GATE_FAILURE_POSITION},
        {GATE_ERR_TRAVEL_TIMEOUT, GATE_FAILURE_POSITION},
        {GATE_ERR_SENSOR_FAULT, GATE_FAILURE_SENSORS},
    };
    for (size_t i = 0; i < COUNT(rows); i++) {
        const gate_status_t s = {GATE_STATE_PARTIAL, false, rows[i].error, GATE_TARGET_NONE};
        gate_view_t v;
        gate_view_init(&v);
        gate_view_update(&v, &s);
        CHECK(gate_view_failure(&v) == rows[i].failure);
    }
    // In FAULT the controller's SENSOR_FAULT gives the sensors failure.
    const gate_status_t fault = {GATE_STATE_FAULT, false, GATE_ERR_SENSOR_FAULT, GATE_TARGET_NONE};
    gate_view_t v;
    gate_view_init(&v);
    gate_view_update(&v, &fault);
    CHECK(gate_view_failure(&v) == GATE_FAILURE_SENSORS);
}

// The page shows the view's position and motion by these names.
static void test_position_and_motion_names(void)
{
    CHECK(strcmp(gate_view_position_name(GATE_POSITION_UNKNOWN), "UNKNOWN") == 0);
    CHECK(strcmp(gate_view_position_name(GATE_POSITION_CLOSED), "CLOSED") == 0);
    CHECK(strcmp(gate_view_position_name(GATE_POSITION_OPEN), "OPEN") == 0);
    CHECK(strcmp(gate_view_position_name(GATE_POSITION_PARTIAL), "PARTIAL") == 0);
    CHECK(strcmp(gate_view_position_name((gate_position_t)(GATE_POSITION_PARTIAL + 1)), "?") == 0);

    CHECK(strcmp(gate_view_motion_name(GATE_MOTION_NONE), "NONE") == 0);
    CHECK(strcmp(gate_view_motion_name(GATE_MOTION_OPENING), "OPENING") == 0);
    CHECK(strcmp(gate_view_motion_name(GATE_MOTION_CLOSING), "CLOSING") == 0);
    CHECK(strcmp(gate_view_motion_name(GATE_MOTION_UNKNOWN), "UNKNOWN") == 0);
    CHECK(strcmp(gate_view_motion_name((gate_motion_t)(GATE_MOTION_UNKNOWN + 1)), "?") == 0);
}

int main(void)
{
    RUN_TEST(test_init_shows_nothing_known);
    RUN_TEST(test_each_state_gives_position_motion_fault);
    RUN_TEST(test_update_follows_the_latest_status);
    RUN_TEST(test_active_while_moving_or_running_a_command);
    RUN_TEST(test_closure_target_with_and_without_command);
    RUN_TEST(test_wc_target_and_position);
    RUN_TEST(test_wc_operation);
    RUN_TEST(test_lock_state_in_every_state);
    RUN_TEST(test_failure_kind);
    RUN_TEST(test_position_and_motion_names);
    return MINITEST_RESULT();
}
