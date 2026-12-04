// Host tests for the pure logic of the bench emulator: input debounce, the glitch observer and the reconfiguration check.
#include <stdbool.h>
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

static void test_reconfigure_is_allowed_only_when_closed_and_the_contact_is_released(void) {
    CHECK(emu_reconfigure_check(true, false, false) == EMU_RECONFIG_OK);
    CHECK(emu_reconfigure_check(false, false, false) == EMU_RECONFIG_NOT_CLOSED);
    CHECK(emu_reconfigure_check(false, true, true) == EMU_RECONFIG_NOT_CLOSED);
}

static void test_reconfigure_is_refused_while_the_contact_is_held_raw_or_debounced(void) {
    // CLOSED does not mean released: the gate can reach the closed limit while PP is still held.
    CHECK(emu_reconfigure_check(true, true, false) == EMU_RECONFIG_CONTACT_HELD);
    CHECK(emu_reconfigure_check(true, false, true) == EMU_RECONFIG_CONTACT_HELD);
    CHECK(emu_reconfigure_check(true, true, true) == EMU_RECONFIG_CONTACT_HELD);
}

static void test_history_counts_closures_and_keeps_the_last_length(void) {
    emu_history_t h;
    emu_history_init(&h);
    CHECK(h.closures == 0u);
    emu_history_record_closure(&h, 500u);
    emu_history_record_closure(&h, 510u);
    CHECK(h.closures == 2u);
    CHECK(h.last_closure_ms == 510u);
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

int main(void) {
    RUN_TEST(test_glitch_reports_a_two_ms_blip);
    RUN_TEST(test_glitch_reports_chatter_as_one_episode_with_its_closed_time);
    RUN_TEST(test_glitch_ignores_a_clean_closure_with_bounce_on_both_edges);
    RUN_TEST(test_glitch_after_a_clean_closure_is_still_reported);
    RUN_TEST(test_glitch_waits_for_the_input_to_settle_before_reporting);
    RUN_TEST(test_reconfigure_is_allowed_only_when_closed_and_the_contact_is_released);
    RUN_TEST(test_reconfigure_is_refused_while_the_contact_is_held_raw_or_debounced);
    RUN_TEST(test_history_counts_closures_and_keeps_the_last_length);
    RUN_TEST(test_debounce_ignores_a_glitch_shorter_than_the_window);
    RUN_TEST(test_debounce_reports_each_change_once);
    RUN_TEST(test_debounce_delays_both_edges_by_the_same_number_of_samples);
    return MINITEST_RESULT();
}
