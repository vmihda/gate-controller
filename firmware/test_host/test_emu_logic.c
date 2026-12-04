// Host tests for the pure logic of the bench emulator: input debounce, the glitch observer and the console parsers.
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "emu_logic.h"
#include "minitest.h"

// Feeds one raw sample through the debounce and the glitch observer, as the model task does.
typedef struct {
    emu_debounce_t debounce;
    emu_glitch_t glitch;
    uint32_t closures;
    uint32_t glitch_ms_total;
    uint32_t glitches;
} observed_input_t;

static void observed_init(observed_input_t *o) {
    emu_debounce_init(&o->debounce, false);
    emu_glitch_init(&o->glitch);
    o->closures = 0;
    o->glitch_ms_total = 0;
    o->glitches = 0;
}

static void observed_feed(observed_input_t *o, bool raw, uint32_t samples) {
    for (uint32_t i = 0; i < samples; i++) {
        const bool changed = emu_debounce_update(&o->debounce, raw);
        if (changed && emu_debounce_stable(&o->debounce)) {
            o->closures++;
        }
        const uint32_t g = emu_glitch_update(&o->glitch, raw, emu_debounce_stable(&o->debounce));
        if (g > 0u) {
            o->glitches++;
            o->glitch_ms_total += g;
        }
    }
}

static void test_glitch_reports_a_two_ms_blip(void) {
    observed_input_t o;
    observed_init(&o);
    observed_feed(&o, false, 50);
    observed_feed(&o, true, 2);
    observed_feed(&o, false, 50);
    CHECK(o.closures == 0u);
    CHECK(o.glitches == 1u);
    CHECK(o.glitch_ms_total == 2u);
    CHECK(emu_glitch_count(&o.glitch) == 1u);
}

static void test_glitch_reports_chatter_as_one_episode_with_its_closed_time(void) {
    observed_input_t o;
    observed_init(&o);
    for (int i = 0; i < 10; i++) {  // 3 ms closed, 2 ms open, never 5 ms in a row
        observed_feed(&o, true, 3);
        observed_feed(&o, false, 2);
    }
    observed_feed(&o, false, 50);
    CHECK(o.closures == 0u);
    CHECK(o.glitches == 1u);
    CHECK(o.glitch_ms_total == 30u);
}

static void test_glitch_ignores_a_clean_closure_with_bounce_on_both_edges(void) {
    observed_input_t o;
    observed_init(&o);
    observed_feed(&o, false, 50);
    // Leading bounce, then 500 ms closed with a bounce on release.
    observed_feed(&o, true, 1);
    observed_feed(&o, false, 1);
    observed_feed(&o, true, 2);
    observed_feed(&o, false, 1);
    observed_feed(&o, true, 500);
    observed_feed(&o, false, 2);
    observed_feed(&o, true, 1);
    observed_feed(&o, false, 1);
    observed_feed(&o, true, 1);
    observed_feed(&o, false, 100);
    CHECK(o.closures == 1u);
    CHECK(o.glitches == 0u);
    CHECK(emu_glitch_count(&o.glitch) == 0u);
}

static void test_glitch_after_a_clean_closure_is_still_reported(void) {
    observed_input_t o;
    observed_init(&o);
    observed_feed(&o, true, 500);
    observed_feed(&o, false, 20);
    observed_feed(&o, true, 2);
    observed_feed(&o, false, 20);
    CHECK(o.closures == 1u);
    CHECK(o.glitches == 1u);
    CHECK(o.glitch_ms_total == 2u);
}

static void test_glitch_waits_for_the_input_to_settle_before_reporting(void) {
    emu_glitch_t g;
    emu_glitch_init(&g);
    CHECK(emu_glitch_update(&g, true, false) == 0u);
    CHECK(emu_glitch_update(&g, true, false) == 0u);
    for (uint32_t i = 0; i < EMU_DEBOUNCE_SAMPLES - 1u; i++) {
        CHECK(emu_glitch_update(&g, false, false) == 0u);
    }
    CHECK(emu_glitch_update(&g, false, false) == 2u);
    CHECK(emu_glitch_update(&g, false, false) == 0u);
}

static void test_debounce_ignores_a_glitch_shorter_than_the_window(void) {
    emu_debounce_t d;
    emu_debounce_init(&d, false);
    for (uint32_t i = 0; i < EMU_DEBOUNCE_SAMPLES - 1u; i++) {
        CHECK(!emu_debounce_update(&d, true));
    }
    CHECK(!emu_debounce_update(&d, false));
    CHECK(!emu_debounce_stable(&d));
    // The glitch restarted the count: a full window is needed again.
    for (uint32_t i = 0; i < EMU_DEBOUNCE_SAMPLES - 1u; i++) {
        CHECK(!emu_debounce_update(&d, true));
    }
    CHECK(emu_debounce_update(&d, true));
    CHECK(emu_debounce_stable(&d));
}

static void test_debounce_reports_each_change_once(void) {
    emu_debounce_t d;
    emu_debounce_init(&d, true);
    int changes = 0;
    for (uint32_t i = 0; i < 20u; i++) {
        changes += emu_debounce_update(&d, false) ? 1 : 0;
    }
    CHECK(changes == 1);
    CHECK(!emu_debounce_stable(&d));
}

static void test_debounce_delays_both_edges_by_the_same_number_of_samples(void) {
    emu_debounce_t d;
    emu_debounce_init(&d, false);
    uint32_t rise = 0;
    uint32_t fall = 0;
    // A clean 500-sample pulse: rise accepted at sample k, fall accepted at sample 500 + k.
    for (uint32_t t = 0; t < 600u; t++) {
        const bool raw = t < 500u;
        if (emu_debounce_update(&d, raw)) {
            if (raw) {
                rise = t;
            } else {
                fall = t;
            }
        }
    }
    CHECK(fall - rise == 500u);
}

static bool config_equal(const lg_sim_config_t *a, const lg_sim_config_t *b) {
    return a->open_ms == b->open_ms && a->close_ms == b->close_ms && a->delay_ms == b->delay_ms &&
           a->autoclose_ms == b->autoclose_ms && a->reverse_pause_ms == b->reverse_pause_ms &&
           a->closed_zone_permille == b->closed_zone_permille && a->open_zone_permille == b->open_zone_permille &&
           a->soft_stop_permille == b->soft_stop_permille && a->delay_pulse == b->delay_pulse &&
           a->pause_pulse == b->pause_pulse && a->power_up == b->power_up && a->homing == b->homing &&
           a->after_open_stop == b->after_open_stop && a->photocell_start == b->photocell_start &&
           a->delay_before_reverse == b->delay_before_reverse;
}

static void test_times_accepts_bounds_and_rejects_past_them(void) {
    lg_sim_config_t cfg;
    lg_sim_default_config(&cfg);
    CHECK(emu_parse_times("5", "5", "0", &cfg));
    CHECK(cfg.open_ms == 5000u && cfg.close_ms == 5000u && cfg.delay_ms == 0u);
    CHECK(emu_parse_times("90", "90", "10", &cfg));
    CHECK(cfg.open_ms == 90000u && cfg.close_ms == 90000u && cfg.delay_ms == 10000u);
    CHECK(emu_parse_times("30", "36", "7", &cfg));
    CHECK(cfg.open_ms == 30000u && cfg.close_ms == 36000u && cfg.delay_ms == 7000u);

    const char *const bad[][3] = {
        {"4", "30", "5"},   {"91", "30", "5"},  {"30", "4", "5"},  {"30", "91", "5"},
        {"30", "30", "11"}, {"", "30", "5"},    {"30", "", "5"},   {"30", "30", ""},
        {"-5", "30", "5"},  {"+30", "30", "5"}, {"30s", "30", "5"}, {" 30", "30", "5"},
        {"30.5", "30", "5"}, {"abc", "30", "5"}, {"99999999999999999999", "30", "5"},
        {NULL, "30", "5"},  {"30", NULL, "5"},  {"30", "30", NULL},
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        lg_sim_config_t before = cfg;
        CHECK(!emu_parse_times(bad[i][0], bad[i][1], bad[i][2], &cfg));
        CHECK(config_equal(&before, &cfg));
    }
}

static void test_autoclose_bounds(void) {
    lg_sim_config_t cfg;
    lg_sim_default_config(&cfg);
    CHECK(emu_parse_autoclose("99", &cfg));
    CHECK(cfg.autoclose_ms == 99000u);
    CHECK(emu_parse_autoclose("0", &cfg));
    CHECK(cfg.autoclose_ms == 0u);
    CHECK(emu_parse_autoclose("15", &cfg));
    CHECK(cfg.autoclose_ms == 15000u);

    const char *const bad[] = {"100", "", "-1", "1x", "9.5", NULL};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        lg_sim_config_t before = cfg;
        CHECK(!emu_parse_autoclose(bad[i], &cfg));
        CHECK(config_equal(&before, &cfg));
    }
}

static void test_variant_names_and_values(void) {
    lg_sim_config_t cfg;
    lg_sim_default_config(&cfg);
    CHECK(emu_parse_variant("delay_pulse", "ignored", &cfg) && cfg.delay_pulse == LG_DELAY_PULSE_IGNORED);
    CHECK(emu_parse_variant("delay_pulse", "stops", &cfg) && cfg.delay_pulse == LG_DELAY_PULSE_STOPS);
    CHECK(emu_parse_variant("delay_pulse", "next_step", &cfg) && cfg.delay_pulse == LG_DELAY_PULSE_NEXT_STEP);
    CHECK(emu_parse_variant("pause_pulse", "closes", &cfg) && cfg.pause_pulse == LG_PAUSE_PULSE_CLOSES);
    CHECK(emu_parse_variant("pause_pulse", "restarts_pause", &cfg) &&
          cfg.pause_pulse == LG_PAUSE_PULSE_RESTARTS_PAUSE);
    CHECK(emu_parse_variant("pause_pulse", "stops", &cfg) && cfg.pause_pulse == LG_PAUSE_PULSE_STOPS);
    CHECK(emu_parse_variant("power_up", "opens", &cfg) && cfg.power_up == LG_POWER_UP_OPENS);
    CHECK(emu_parse_variant("power_up", "closes", &cfg) && cfg.power_up == LG_POWER_UP_CLOSES);
    CHECK(emu_parse_variant("homing", "same", &cfg) && cfg.homing == LG_HOMING_SAME);
    CHECK(emu_parse_variant("homing", "slow", &cfg) && cfg.homing == LG_HOMING_SLOW);
    CHECK(emu_parse_variant("homing", "shifted", &cfg) && cfg.homing == LG_HOMING_SHIFTED);
    CHECK(emu_parse_variant("after_open_stop", "closes", &cfg) && cfg.after_open_stop == LG_AFTER_OPEN_STOP_CLOSES);
    CHECK(emu_parse_variant("after_open_stop", "opens", &cfg) && cfg.after_open_stop == LG_AFTER_OPEN_STOP_OPENS);
    CHECK(emu_parse_variant("photocell_start", "refused", &cfg) &&
          cfg.photocell_start == LG_PHOTOCELL_START_REFUSED);
    CHECK(emu_parse_variant("photocell_start", "then_reverse", &cfg) &&
          cfg.photocell_start == LG_PHOTOCELL_START_THEN_REVERSE);
    CHECK(emu_parse_variant("delay_before_reverse", "on", &cfg) && cfg.delay_before_reverse);
    CHECK(emu_parse_variant("delay_before_reverse", "off", &cfg) && !cfg.delay_before_reverse);

    // One variant changes only its own field.
    lg_sim_config_t expected;
    lg_sim_default_config(&expected);
    lg_sim_default_config(&cfg);
    CHECK(emu_parse_variant("homing", "slow", &cfg));
    expected.homing = LG_HOMING_SLOW;
    CHECK(config_equal(&expected, &cfg));

    const char *const bad[][2] = {
        {"delay_pulse", "opens"}, {"homing", "stops"}, {"power_up", "same"}, {"delay_before_reverse", "closes"},
        {"delay_before_reverse", "1"}, {"homing", ""}, {"homing", "SLOW"}, {"no_such_variant", "slow"},
        {"", "slow"}, {"open_ms", "5"}, {NULL, "slow"}, {"homing", NULL},
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        lg_sim_config_t before = cfg;
        CHECK(!emu_parse_variant(bad[i][0], bad[i][1], &cfg));
        CHECK(config_equal(&before, &cfg));
    }
}

static void test_reed_fault_names(void) {
    lg_reed_fault_t fault = LG_REED_OK;
    CHECK(emu_parse_reed_fault("both", &fault) && fault == LG_REED_BOTH_CLOSED);
    CHECK(emu_parse_reed_fault("closed-stuck", &fault) && fault == LG_REED_CLOSED_STUCK);
    CHECK(emu_parse_reed_fault("closed-cut", &fault) && fault == LG_REED_CLOSED_CUT);
    CHECK(emu_parse_reed_fault("open-cut", &fault) && fault == LG_REED_OPEN_CUT);
    CHECK(emu_parse_reed_fault("none", &fault) && fault == LG_REED_OK);

    fault = LG_REED_OPEN_CUT;
    const char *const bad[] = {"open-stuck", "", "BOTH", "closed_stuck", "both ", NULL};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        CHECK(!emu_parse_reed_fault(bad[i], &fault));
        CHECK(fault == LG_REED_OPEN_CUT);
    }
    CHECK(!emu_parse_reed_fault("both", NULL));
}

int main(void) {
    RUN_TEST(test_glitch_reports_a_two_ms_blip);
    RUN_TEST(test_glitch_reports_chatter_as_one_episode_with_its_closed_time);
    RUN_TEST(test_glitch_ignores_a_clean_closure_with_bounce_on_both_edges);
    RUN_TEST(test_glitch_after_a_clean_closure_is_still_reported);
    RUN_TEST(test_glitch_waits_for_the_input_to_settle_before_reporting);
    RUN_TEST(test_debounce_ignores_a_glitch_shorter_than_the_window);
    RUN_TEST(test_debounce_reports_each_change_once);
    RUN_TEST(test_debounce_delays_both_edges_by_the_same_number_of_samples);
    RUN_TEST(test_times_accepts_bounds_and_rejects_past_them);
    RUN_TEST(test_autoclose_bounds);
    RUN_TEST(test_variant_names_and_values);
    RUN_TEST(test_reed_fault_names);
    return MINITEST_RESULT();
}
