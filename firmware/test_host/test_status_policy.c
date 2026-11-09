// Host tests for the status LED pattern priority.
#include <stdbool.h>

#include "minitest.h"
#include "status_policy.h"

// The "everything is fine" input; each test overrides only what it needs.
static status_inputs_t healthy(void) {
    status_inputs_t in = {.resetting = false, .command_error = false, .commissioned = true,
                          .wifi_connected = true, .started = true};
    return in;
}

static void test_ok_when_everything_works(void) {
    status_inputs_t in = healthy();
    CHECK(status_policy_select(&in) == LED_OK);
}

static void test_starting_wins_over_ok(void) {
    status_inputs_t in = healthy();
    in.started = false;
    CHECK(status_policy_select(&in) == LED_STARTING);
}

static void test_awaiting_commissioning_wins_over_starting(void) {
    status_inputs_t in = healthy();
    in.commissioned = false;
    in.wifi_connected = false;
    in.started = false;
    CHECK(status_policy_select(&in) == LED_AWAITING_COMMISSIONING);
    in.started = true;
    CHECK(status_policy_select(&in) == LED_AWAITING_COMMISSIONING);
}

static void test_no_wifi_wins_over_starting(void) {
    status_inputs_t in = healthy();
    in.wifi_connected = false;
    in.started = false;
    CHECK(status_policy_select(&in) == LED_NO_WIFI);
    in.started = true;
    CHECK(status_policy_select(&in) == LED_NO_WIFI);
}

static void test_error_wins_over_no_wifi(void) {
    status_inputs_t in = healthy();
    in.command_error = true;
    in.wifi_connected = false;
    in.started = false;
    CHECK(status_policy_select(&in) == LED_COMMAND_ERROR);
    in.commissioned = false;
    CHECK(status_policy_select(&in) == LED_COMMAND_ERROR);
}

static void test_resetting_wins_over_everything(void) {
    status_inputs_t in = {.resetting = true, .command_error = true, .commissioned = false,
                          .wifi_connected = false, .started = false};
    CHECK(status_policy_select(&in) == LED_RESETTING);
}

static void test_priority_order(void) {
    // Switch conditions on from the lowest priority to the highest; the pattern must follow.
    status_inputs_t in = healthy();
    CHECK(status_policy_select(&in) == LED_OK);
    in.started = false;
    CHECK(status_policy_select(&in) == LED_STARTING);
    in.commissioned = false;
    CHECK(status_policy_select(&in) == LED_AWAITING_COMMISSIONING);
    in.commissioned = true;
    in.wifi_connected = false;
    CHECK(status_policy_select(&in) == LED_NO_WIFI);
    in.command_error = true;
    CHECK(status_policy_select(&in) == LED_COMMAND_ERROR);
    in.resetting = true;
    CHECK(status_policy_select(&in) == LED_RESETTING);
}

static void test_wifi_state_ignored_before_commissioning(void) {
    status_inputs_t in = healthy();
    in.commissioned = false;
    CHECK(status_policy_select(&in) == LED_AWAITING_COMMISSIONING);
}

int main(void) {
    RUN_TEST(test_ok_when_everything_works);
    RUN_TEST(test_starting_wins_over_ok);
    RUN_TEST(test_awaiting_commissioning_wins_over_starting);
    RUN_TEST(test_no_wifi_wins_over_starting);
    RUN_TEST(test_error_wins_over_no_wifi);
    RUN_TEST(test_resetting_wins_over_everything);
    RUN_TEST(test_priority_order);
    RUN_TEST(test_wifi_state_ignored_before_commissioning);
    return MINITEST_RESULT();
}
