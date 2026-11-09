// Host tests for the status LED pattern priority.
#include <stdbool.h>
#include <stdint.h>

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

/* A common multiple of every pattern period, so each window starts at a period boundary. */
#define T0_MS 3000000u

/* Rising edges and lit time of a pattern, sampled every millisecond over [start_ms, start_ms + window_ms). */
typedef struct {
    uint32_t flashes;
    uint32_t lit_ms;
} led_activity_t;

static led_activity_t measure(led_pattern_t pattern, uint32_t start_ms, uint32_t window_ms) {
    led_activity_t a = {0u, 0u};
    bool was_on = status_policy_led_on(pattern, start_ms - 1u);
    for (uint32_t t = start_ms; t != start_ms + window_ms; t++) {
        const bool on = status_policy_led_on(pattern, t);
        if (on) {
            a.lit_ms++;
        }
        if (on && !was_on) {
            a.flashes++;
        }
        was_on = on;
    }
    return a;
}

static void test_starting_is_steady_on(void) {
    const led_activity_t a = measure(LED_STARTING, T0_MS, 5000u);
    CHECK(a.lit_ms == 5000u);
}

static void test_ok_is_one_short_flash_every_30_s(void) {
    const led_activity_t a = measure(LED_OK, T0_MS, 90000u);
    CHECK(a.flashes == 3u);
    CHECK(a.lit_ms <= 3u * 100u);
    CHECK(a.lit_ms > 0u);
}

static void test_awaiting_commissioning_blinks_once_per_second(void) {
    const led_activity_t a = measure(LED_AWAITING_COMMISSIONING, T0_MS, 10000u);
    CHECK(a.flashes == 10u);
}

static void test_no_wifi_is_two_short_flashes_every_2_s(void) {
    const led_activity_t a = measure(LED_NO_WIFI, T0_MS, 2000u);
    CHECK(a.flashes == 2u);
    CHECK(a.lit_ms <= 2u * 150u);
    const led_activity_t ten = measure(LED_NO_WIFI, T0_MS, 10000u);
    CHECK(ten.flashes == 10u);
}

static void test_command_error_blinks_faster_than_awaiting(void) {
    const led_activity_t error = measure(LED_COMMAND_ERROR, T0_MS, 10000u);
    const led_activity_t awaiting = measure(LED_AWAITING_COMMISSIONING, T0_MS, 10000u);
    CHECK(error.flashes >= 2u * awaiting.flashes);
}

static void test_resetting_blinks_faster_than_command_error(void) {
    const led_activity_t resetting = measure(LED_RESETTING, T0_MS, 10000u);
    const led_activity_t error = measure(LED_COMMAND_ERROR, T0_MS, 10000u);
    CHECK(resetting.flashes >= 2u * error.flashes);
}

static void test_patterns_keep_running_across_the_ms_wrap(void) {
    /* uint32_t milliseconds wrap after about 49.7 days; blinking must not stop there. */
    const led_activity_t a = measure(LED_COMMAND_ERROR, UINT32_MAX - 2000u, 4000u);
    CHECK(a.flashes >= 6u);
    const led_activity_t steady = measure(LED_STARTING, UINT32_MAX - 2000u, 4000u);
    CHECK(steady.lit_ms == 4000u);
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
    RUN_TEST(test_starting_is_steady_on);
    RUN_TEST(test_ok_is_one_short_flash_every_30_s);
    RUN_TEST(test_awaiting_commissioning_blinks_once_per_second);
    RUN_TEST(test_no_wifi_is_two_short_flashes_every_2_s);
    RUN_TEST(test_command_error_blinks_faster_than_awaiting);
    RUN_TEST(test_resetting_blinks_faster_than_command_error);
    RUN_TEST(test_patterns_keep_running_across_the_ms_wrap);
    return MINITEST_RESULT();
}
