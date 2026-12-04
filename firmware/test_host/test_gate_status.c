// Host tests for gate_status: the status the gate task publishes, when it publishes it, and the log names.
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "door_model.h"
#include "gate_controller.h"
#include "gate_status.h"
#include "minitest.h"

static bool accept_pulse(void *ctx)
{
    (void)ctx;
    return true;
}

static door_snapshot_t door_in(gate_state_t state)
{
    return (door_snapshot_t){.state = state};
}

static const gate_status_t closed_idle = {
    .state = GATE_STATE_CLOSED, .busy = false, .error = GATE_ERR_NONE, .target = GATE_TARGET_NONE};

// The state comes from the door model; busy, error and target from the controller.
static void test_make_takes_error_and_target_from_controller(void)
{
    gate_controller_t c;
    gate_controller_init(&c, 0u, accept_pulse, NULL);

    // A command that waits for a travel it did not start: busy, with its own target.
    const door_snapshot_t opening = door_in(GATE_STATE_OPENING);
    gate_controller_command(&c, GATE_CMD_CLOSE, 10u);
    CHECK(!gate_controller_step(&c, &opening, 10u));
    gate_status_t s = gate_status_make(&opening, &c);
    CHECK(s.state == GATE_STATE_OPENING);
    CHECK(s.busy);
    CHECK(s.error == GATE_ERR_NONE);
    CHECK(s.target == GATE_TARGET_CLOSED);

    // FAULT ends the command with SENSOR_FAULT: no target, not busy.
    const door_snapshot_t fault = door_in(GATE_STATE_FAULT);
    CHECK(!gate_controller_step(&c, &fault, 20u));
    s = gate_status_make(&fault, &c);
    CHECK(s.state == GATE_STATE_FAULT);
    CHECK(!s.busy);
    CHECK(s.error == GATE_ERR_SENSOR_FAULT);
    CHECK(s.target == GATE_TARGET_NONE);
}

static void test_publish_due_on_new_states_and_target_change(void)
{
    gate_status_t now = closed_idle;
    CHECK(!gate_status_publish_due(&closed_idle, &now, false));

    // Every state the door model adds is a change of its own.
    const gate_state_t states[] = {GATE_STATE_UNKNOWN, GATE_STATE_OPEN,    GATE_STATE_OPENING, GATE_STATE_CLOSING,
                                   GATE_STATE_MOVING,  GATE_STATE_PARTIAL, GATE_STATE_FAULT};
    for (size_t i = 0; i < sizeof states / sizeof states[0]; i++) {
        now = closed_idle;
        now.state = states[i];
        CHECK(gate_status_publish_due(&closed_idle, &now, false));
    }

    now = closed_idle;
    now.busy = true;
    CHECK(gate_status_publish_due(&closed_idle, &now, false));
    now = closed_idle;
    now.error = GATE_ERR_SENSOR_FAULT;
    CHECK(gate_status_publish_due(&closed_idle, &now, false));

    // A command replaced by the other one changes only the target.
    const gate_status_t waiting_open = {GATE_STATE_CLOSING, true, GATE_ERR_NONE, GATE_TARGET_OPEN};
    gate_status_t waiting_close = waiting_open;
    waiting_close.target = GATE_TARGET_CLOSED;
    CHECK(gate_status_publish_due(&waiting_open, &waiting_close, false));

    // A command the gate already satisfies ends in the same step with the status unchanged; it is still
    // published, so Home gets its answer.
    now = closed_idle;
    CHECK(gate_status_publish_due(&closed_idle, &now, true));
}

static void test_names_cover_every_value(void)
{
    CHECK(strcmp(gate_state_name(GATE_STATE_UNKNOWN), "UNKNOWN") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_CLOSED), "CLOSED") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_OPEN), "OPEN") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_OPENING), "OPENING") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_CLOSING), "CLOSING") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_MOVING), "MOVING") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_PARTIAL), "PARTIAL") == 0);
    CHECK(strcmp(gate_state_name(GATE_STATE_FAULT), "FAULT") == 0);

    CHECK(strcmp(gate_error_name(GATE_ERR_NONE), "NONE") == 0);
    CHECK(strcmp(gate_error_name(GATE_ERR_NO_CONFIRM), "NO_CONFIRM") == 0);
    CHECK(strcmp(gate_error_name(GATE_ERR_OBSTACLE), "OBSTACLE") == 0);
    CHECK(strcmp(gate_error_name(GATE_ERR_WRONG_DIRECTION), "WRONG_DIRECTION") == 0);
    CHECK(strcmp(gate_error_name(GATE_ERR_TRAVEL_TIMEOUT), "TRAVEL_TIMEOUT") == 0);
    CHECK(strcmp(gate_error_name(GATE_ERR_SENSOR_FAULT), "SENSOR_FAULT") == 0);

    CHECK(strcmp(gate_target_name(GATE_TARGET_NONE), "NONE") == 0);
    CHECK(strcmp(gate_target_name(GATE_TARGET_OPEN), "OPEN") == 0);
    CHECK(strcmp(gate_target_name(GATE_TARGET_CLOSED), "CLOSED") == 0);

    // Every value from the first to the last has a name; only a value outside the enum gets "?".
    for (int i = GATE_STATE_UNKNOWN; i <= GATE_STATE_FAULT; i++) {
        CHECK(strcmp(gate_state_name((gate_state_t)i), "?") != 0);
    }
    for (int i = GATE_ERR_NONE; i <= GATE_ERR_SENSOR_FAULT; i++) {
        CHECK(strcmp(gate_error_name((gate_error_t)i), "?") != 0);
    }
    for (int i = GATE_TARGET_NONE; i <= GATE_TARGET_CLOSED; i++) {
        CHECK(strcmp(gate_target_name((gate_target_t)i), "?") != 0);
    }
    CHECK(strcmp(gate_state_name((gate_state_t)(GATE_STATE_FAULT + 1)), "?") == 0);
    CHECK(strcmp(gate_error_name((gate_error_t)(GATE_ERR_SENSOR_FAULT + 1)), "?") == 0);
    CHECK(strcmp(gate_target_name((gate_target_t)(GATE_TARGET_CLOSED + 1)), "?") == 0);
}

int main(void)
{
    RUN_TEST(test_make_takes_error_and_target_from_controller);
    RUN_TEST(test_publish_due_on_new_states_and_target_change);
    RUN_TEST(test_names_cover_every_value);
    return MINITEST_RESULT();
}
