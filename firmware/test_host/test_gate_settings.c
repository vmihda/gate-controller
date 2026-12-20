#include <stdio.h>
#include <string.h>

#include "gate_settings.h"
#include "minitest.h"

static gate_settings_t sentinel(void)
{
    const gate_settings_t s = {11, 22, 3};
    return s;
}

static bool unchanged(const gate_settings_t *s)
{
    return s->open_s == 11 && s->close_s == 22 && s->delay_s == 3;
}

static void test_defaults_pass_validation(void)
{
    gate_settings_t s;
    memset(&s, 0xA5, sizeof s);
    gate_settings_defaults(&s);
    CHECK(s.open_s == 30);
    CHECK(s.close_s == 30);
    CHECK(s.delay_s == 10);
    CHECK(gate_settings_validate(&s));
}

static void test_demo_defaults(void)
{
    gate_settings_t s;
    memset(&s, 0xA5, sizeof s);
    gate_settings_demo_defaults(&s);
    CHECK(s.open_s == 15);
    CHECK(s.close_s == 15);
    CHECK(s.delay_s == 2);
    CHECK(gate_settings_validate(&s));
    CHECK(gate_settings_window_ms(&s) == 45000u);
}

static void test_validate_rejects_zeroed_and_out_of_range(void)
{
    gate_settings_t zeroed;
    memset(&zeroed, 0, sizeof zeroed);
    CHECK(!gate_settings_validate(&zeroed));

    const gate_settings_t wild = {0, 200, 65535};
    CHECK(!gate_settings_validate(&wild));
}

static void test_each_range_bound_and_one_past_it(void)
{
    gate_settings_t s;
    gate_settings_defaults(&s);

    s.open_s = 5;
    CHECK(gate_settings_validate(&s));
    s.open_s = 90;
    CHECK(gate_settings_validate(&s));
    s.open_s = 4;
    CHECK(!gate_settings_validate(&s));
    s.open_s = 91;
    CHECK(!gate_settings_validate(&s));
    s.open_s = 30;

    s.close_s = 5;
    CHECK(gate_settings_validate(&s));
    s.close_s = 90;
    CHECK(gate_settings_validate(&s));
    s.close_s = 4;
    CHECK(!gate_settings_validate(&s));
    s.close_s = 91;
    CHECK(!gate_settings_validate(&s));
    s.close_s = 30;

    s.delay_s = 0;
    CHECK(gate_settings_validate(&s));
    s.delay_s = 10;
    CHECK(gate_settings_validate(&s));
    s.delay_s = 11;
    CHECK(!gate_settings_validate(&s));
}

static void test_form_accepts_valid_body_in_any_order(void)
{
    gate_settings_t s = sentinel();
    CHECK(gate_settings_from_form("open_s=40&close_s=50&delay_s=0", &s));
    CHECK(s.open_s == 40 && s.close_s == 50 && s.delay_s == 0);

    s = sentinel();
    CHECK(gate_settings_from_form("delay_s=7&close_s=90&open_s=5", &s));
    CHECK(s.open_s == 5 && s.close_s == 90 && s.delay_s == 7);
}

static void test_form_requires_every_field(void)
{
    const char *const bodies[] = {
        "close_s=30&delay_s=10",
        "open_s=30&delay_s=10",
        "open_s=30&close_s=30",
    };
    for (size_t i = 0; i < sizeof bodies / sizeof bodies[0]; i++) {
        gate_settings_t s = sentinel();
        CHECK(!gate_settings_from_form(bodies[i], &s));
        CHECK(unchanged(&s));
    }
}

static void test_form_rejects_garbage_and_overflow(void)
{
    const char *const bodies[] = {
        "open_s=3x&close_s=30&delay_s=10",
        "open_s=&close_s=30&delay_s=10",
        "",
        "open_s=-5&close_s=30&delay_s=10",
        "open_s=99999999999999999999&close_s=30&delay_s=10",
        "open_s=30&close_s=30&delay_s=99999999999999999999",
        "open_s=30&close_s=30&delay_s",
        "open_s=30&close_s=30&delay_s=10&",
        "open_s=30&&close_s=30&delay_s=10",
        "open_s=30&close_s=30&delay_s=10 ",
        "garbage",
    };
    for (size_t i = 0; i < sizeof bodies / sizeof bodies[0]; i++) {
        gate_settings_t s = sentinel();
        CHECK(!gate_settings_from_form(bodies[i], &s));
        CHECK(unchanged(&s));
    }
    gate_settings_t s = sentinel();
    CHECK(!gate_settings_from_form(NULL, &s));
    CHECK(unchanged(&s));
}

static void test_form_rejects_out_of_range_values(void)
{
    gate_settings_t s = sentinel();
    CHECK(!gate_settings_from_form("open_s=4&close_s=30&delay_s=10", &s));
    CHECK(!gate_settings_from_form("open_s=30&close_s=91&delay_s=10", &s));
    CHECK(!gate_settings_from_form("open_s=30&close_s=30&delay_s=11", &s));
    CHECK(!gate_settings_from_form("open_s=65536&close_s=30&delay_s=10", &s));
    CHECK(unchanged(&s));
}

static void test_form_rejects_duplicate_unknown_and_odd_numbers(void)
{
    const char *const bodies[] = {
        "open_s=30&open_s=30&close_s=30&delay_s=10",
        "open_s=30&close_s=30&delay_s=10&delay_s=10",
        "open_s=30&close_s=30&delay_s=10&x=1",
        "x=1&open_s=30&close_s=30&delay_s=10",
        "open_s=30&close_s=30&delay_s=10&open_sx=1",
        "open_s=+5&close_s=30&delay_s=10",
        "open_s=1e1&close_s=30&delay_s=10",
        "open_s= 5&close_s=30&delay_s=10",
        "open_s=%35&close_s=30&delay_s=10",
        "open_s=030&close_s=30&delay_s=10",
        "open_s=30&close_s=30&delay_s=010",
        "open_s=30&close_s=30&delay_s=00",
    };
    for (size_t i = 0; i < sizeof bodies / sizeof bodies[0]; i++) {
        gate_settings_t s = sentinel();
        CHECK(!gate_settings_from_form(bodies[i], &s));
        CHECK(unchanged(&s));
    }

    gate_settings_t s = sentinel();
    CHECK(gate_settings_from_form("open_s=30&close_s=30&delay_s=0", &s));
    CHECK(s.delay_s == 0);
}

typedef struct {
    gate_settings_t s;
    uint32_t window;
    uint32_t confirm;
    uint32_t max_wait;
    uint32_t max_command;
} window_case_t;

static void test_windows_by_formula(void)
{
    gate_settings_t demo;
    gate_settings_demo_defaults(&demo);
    const window_case_t cases[] = {
        /* The settle on an end reed: 3 s + D + 2 s. */
        {{30, 30, 10}, 97000u, 13500u, 125500u, 264500u},
        {{5, 5, 0}, 17000u, 3500u, 25500u, 54500u},
        {{90, 90, 10}, 241000u, 13500u, 269500u, 552500u},
        {demo, 45000u, 5500u, 57500u, 120500u},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        CHECK(gate_settings_window_ms(&cases[i].s) == cases[i].window);
        CHECK(gate_settings_confirm_ms(&cases[i].s) == cases[i].confirm);
        CHECK(gate_settings_max_wait_ms(&cases[i].s) == cases[i].max_wait);
        CHECK(gate_settings_max_command_ms(&cases[i].s) == cases[i].max_command);
    }
}

static void test_end_settle_adds_delay_and_reverse_margin(void)
{
    gate_settings_t s;
    gate_settings_defaults(&s);
    CHECK(gate_settings_end_settle_ms(&s) == 15000u); /* 3 s + 10 s + 2 s */
    gate_settings_demo_defaults(&s);
    CHECK(gate_settings_end_settle_ms(&s) == 7000u);
    const gate_settings_t no_delay = {5, 5, 0};
    CHECK(gate_settings_end_settle_ms(&no_delay) == 5000u);
}

static void test_windows_use_each_travel_time_separately(void)
{
    const gate_settings_t s = {10, 70, 4};
    /* 2 x 4 s + 1.2 x 80 s + 5 s */
    CHECK(gate_settings_window_ms(&s) == 109000u);
}

static void test_travel_over_setting(void)
{
    gate_settings_t s;
    gate_settings_defaults(&s);
    CHECK(!gate_settings_travel_over(&s, true, 30000u));
    CHECK(gate_settings_travel_over(&s, true, 30001u));
    CHECK(!gate_settings_travel_over(&s, false, 30000u));
    CHECK(gate_settings_travel_over(&s, false, 30001u));

    s.open_s = 20;
    s.close_s = 60;
    CHECK(gate_settings_travel_over(&s, true, 20001u));
    CHECK(!gate_settings_travel_over(&s, false, 20001u));
    CHECK(!gate_settings_travel_over(&s, false, 60000u));
    CHECK(gate_settings_travel_over(&s, false, 60001u));
}

int main(void)
{
    RUN_TEST(test_defaults_pass_validation);
    RUN_TEST(test_demo_defaults);
    RUN_TEST(test_validate_rejects_zeroed_and_out_of_range);
    RUN_TEST(test_each_range_bound_and_one_past_it);
    RUN_TEST(test_form_accepts_valid_body_in_any_order);
    RUN_TEST(test_form_requires_every_field);
    RUN_TEST(test_form_rejects_garbage_and_overflow);
    RUN_TEST(test_form_rejects_out_of_range_values);
    RUN_TEST(test_form_rejects_duplicate_unknown_and_odd_numbers);
    RUN_TEST(test_windows_by_formula);
    RUN_TEST(test_end_settle_adds_delay_and_reverse_margin);
    RUN_TEST(test_windows_use_each_travel_time_separately);
    RUN_TEST(test_travel_over_setting);
    return MINITEST_RESULT();
}
