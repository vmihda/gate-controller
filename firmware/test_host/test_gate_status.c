// Host tests for gate_status: when the gate task calls its listener.
#include <stdbool.h>

#include "gate_controller.h"
#include "gate_status.h"
#include "minitest.h"

static const gate_status_t closed_idle = {.state = GATE_STATE_CLOSED, .busy = false, .error = GATE_ERR_NONE};

static void test_unchanged_status_without_a_command_is_not_published(void) {
    const gate_status_t now = closed_idle;
    CHECK(!gate_status_publish_due(&closed_idle, &now, false));
}

static void test_every_field_change_is_published(void) {
    gate_status_t now = closed_idle;
    now.state = GATE_STATE_OPENING;
    CHECK(gate_status_publish_due(&closed_idle, &now, false));
    now = closed_idle;
    now.busy = true;
    CHECK(gate_status_publish_due(&closed_idle, &now, false));
    now = closed_idle;
    now.error = GATE_ERR_NO_CONFIRM;
    CHECK(gate_status_publish_due(&closed_idle, &now, false));
}

static void test_a_taken_command_is_published_even_if_nothing_changed(void) {
    const gate_status_t now = closed_idle;
    CHECK(gate_status_publish_due(&closed_idle, &now, true));
}

// The case behind the rule: Home sends "close" to a closed gate. The controller finishes the command in the
// same step with no error, so the status the gate task sees afterwards equals the one it published before.
// Only the taken command makes it publish, and Home then gets "stopped, closed" instead of "closing" forever.
static void test_close_on_a_closed_gate_leaves_the_status_unchanged_but_is_published(void) {
    gate_controller_t c;
    gate_controller_init(&c, 0u);
    (void)gate_controller_step(&c, GATE_STATE_CLOSED, GATE_MOTION_NONE, 10u);
    const gate_status_t before = {GATE_STATE_CLOSED, gate_controller_busy(&c), gate_controller_last_error(&c)};

    gate_controller_command(&c, GATE_CMD_CLOSE, 20u);
    CHECK(!gate_controller_step(&c, GATE_STATE_CLOSED, GATE_MOTION_NONE, 20u));
    const gate_status_t after = {GATE_STATE_CLOSED, gate_controller_busy(&c), gate_controller_last_error(&c)};

    CHECK(!gate_status_publish_due(&before, &after, false));
    CHECK(gate_status_publish_due(&before, &after, true));
}

static void test_open_on_an_open_gate_leaves_the_status_unchanged_but_is_published(void) {
    gate_controller_t c;
    gate_controller_init(&c, 0u);
    (void)gate_controller_step(&c, GATE_STATE_NOT_CLOSED, GATE_MOTION_NONE, 10u);
    const gate_status_t before = {GATE_STATE_NOT_CLOSED, gate_controller_busy(&c), gate_controller_last_error(&c)};

    gate_controller_command(&c, GATE_CMD_OPEN, 20u);
    CHECK(!gate_controller_step(&c, GATE_STATE_NOT_CLOSED, GATE_MOTION_NONE, 20u));
    const gate_status_t after = {GATE_STATE_NOT_CLOSED, gate_controller_busy(&c), gate_controller_last_error(&c)};

    CHECK(!gate_status_publish_due(&before, &after, false));
    CHECK(gate_status_publish_due(&before, &after, true));
}

int main(void) {
    RUN_TEST(test_unchanged_status_without_a_command_is_not_published);
    RUN_TEST(test_every_field_change_is_published);
    RUN_TEST(test_a_taken_command_is_published_even_if_nothing_changed);
    RUN_TEST(test_close_on_a_closed_gate_leaves_the_status_unchanged_but_is_published);
    RUN_TEST(test_open_on_an_open_gate_leaves_the_status_unchanged_but_is_published);
    return MINITEST_RESULT();
}
