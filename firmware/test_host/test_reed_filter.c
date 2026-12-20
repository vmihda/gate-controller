// Host tests for the reed switch filter: the integrating counter and the glitch window.
#include <stdbool.h>
#include <stdint.h>

#include "gate_config.h"
#include "minitest.h"
#include "reed_filter.h"

#define WRAP_MARGIN_MS 3000u

typedef struct {
    unsigned changed;
    unsigned deviations;
    unsigned changed_at;  /* 1-based index of the sample that reported the last change, 0 if none */
    unsigned fed;
} tally_t;

// Feeds n samples of one raw level and tallies the events.
static void feed(reed_filter_t *f, tally_t *t, bool raw_active, unsigned n)
{
    for (unsigned i = 0; i < n; i++) {
        t->fed++;
        const reed_event_t e = reed_filter_sample(f, raw_active);
        if (e == REED_EVENT_CHANGED) {
            t->changed++;
            t->changed_at = t->fed;
        } else if (e == REED_EVENT_DEVIATION) {
            t->deviations++;
        }
    }
}

// Brings a filter to a known level with the counter on the matching edge.
static void settle(reed_filter_t *f, bool active)
{
    tally_t t = {0};
    reed_filter_init(f);
    feed(f, &t, active, REED_FILTER_MAX);
}

static void test_window_is_thirty_samples(void)
{
    CHECK(REED_FILTER_MAX == 30u);
}

static void test_first_level_needs_half_the_window(void)
{
    reed_filter_t f;
    reed_filter_init(&f);
    CHECK(!reed_filter_known(&f));
    for (unsigned i = 0; i < REED_FILTER_MAX / 2u - 1u; i++) {
        CHECK(reed_filter_sample(&f, true) == REED_EVENT_NONE);
    }
    CHECK(!reed_filter_known(&f));
    CHECK(reed_filter_sample(&f, true) == REED_EVENT_CHANGED);
    CHECK(reed_filter_known(&f));
    CHECK(reed_filter_active(&f));
}

static void test_first_open_level_is_reported_too(void)
{
    reed_filter_t f;
    tally_t t = {0};
    reed_filter_init(&f);
    feed(&f, &t, false, REED_FILTER_MAX / 2u);
    CHECK(t.changed == 1u);
    CHECK(reed_filter_known(&f));
    CHECK(!reed_filter_active(&f));
}

static void test_change_takes_the_stable_window(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    feed(&f, &t, true, REED_FILTER_MAX - 1u);
    CHECK(t.changed == 0u);
    CHECK(!reed_filter_active(&f));
    CHECK(reed_filter_sample(&f, true) == REED_EVENT_CHANGED);
    CHECK(reed_filter_active(&f));
}

static void test_change_to_open_takes_the_stable_window(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, true);
    feed(&f, &t, false, REED_FILTER_MAX - 1u);
    CHECK(t.changed == 0u);
    CHECK(reed_filter_active(&f));
    CHECK(reed_filter_sample(&f, false) == REED_EVENT_CHANGED);
    CHECK(!reed_filter_active(&f));
}

static void test_single_glitch_delays_change_by_20ms(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    feed(&f, &t, true, 14u);
    feed(&f, &t, false, 1u);
    feed(&f, &t, true, 20u);
    CHECK(t.changed == 1u);
    CHECK(t.changed_at == REED_FILTER_MAX + 2u);
    CHECK(reed_filter_active(&f));
}

static void test_bounce_on_change_is_not_a_deviation(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    // Bounce at the start edge, then the run towards the other edge with a bounce close to it.
    for (unsigned i = 0; i < 2u; i++) {
        feed(&f, &t, true, 5u);
        feed(&f, &t, false, 5u);
    }
    feed(&f, &t, true, 25u);
    feed(&f, &t, false, 5u);
    feed(&f, &t, true, 5u);
    feed(&f, &t, true, 5u);
    CHECK(t.changed == 1u);
    CHECK(reed_filter_active(&f));
    // The new level stays steady for a long time: nothing is counted.
    feed(&f, &t, true, 2u * REED_FILTER_MAX);
    CHECK(t.changed == 1u);
    CHECK(t.deviations == 0u);
}

static void test_excursion_without_change_is_one_deviation(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    feed(&f, &t, true, 8u);
    feed(&f, &t, false, 8u + 2u * REED_FILTER_MAX);
    CHECK(t.deviations == 1u);
    CHECK(t.changed == 0u);
    CHECK(!reed_filter_active(&f));
}

// A deviation is counted only once the counter has stayed on the edge for the whole stable window.
static void test_deviation_is_reported_after_the_stable_window_at_the_edge(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, true);
    feed(&f, &t, false, 8u);
    feed(&f, &t, true, 8u);  /* the counter is back on the edge with the last of these samples */
    feed(&f, &t, true, REED_FILTER_MAX - 2u);
    CHECK(t.deviations == 0u);
    feed(&f, &t, true, 1u);
    CHECK(t.deviations == 1u);
    feed(&f, &t, true, 3u * REED_FILTER_MAX);
    CHECK(t.deviations == 1u);
    CHECK(t.changed == 0u);
}

// The excursion that ends in a level change belongs to the change, even when it returned to the edge
// for a while first.
static void test_excursion_before_a_level_change_counts_zero(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    for (unsigned i = 0; i < 3u; i++) {
        feed(&f, &t, true, 6u);
        feed(&f, &t, false, 6u + REED_FILTER_MAX / 2u);  /* back on the edge for half the window */
    }
    feed(&f, &t, true, REED_FILTER_MAX + 3u * 6u);
    CHECK(t.changed == 1u);
    CHECK(reed_filter_active(&f));
    feed(&f, &t, true, 4u * REED_FILTER_MAX);
    CHECK(t.deviations == 0u);
}

// Bounce that comes back to the edge for less than the window and then leaves again is one episode.
static void test_one_episode_is_one_deviation(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    for (unsigned i = 0; i < 3u; i++) {
        feed(&f, &t, true, 8u);
        feed(&f, &t, false, 8u + 10u);
    }
    feed(&f, &t, false, 2u * REED_FILTER_MAX);
    CHECK(t.deviations == 1u);
    CHECK(t.changed == 0u);
}

static void test_each_separate_excursion_is_counted(void)
{
    reed_filter_t f;
    tally_t t = {0};
    settle(&f, false);
    for (unsigned i = 0; i < 4u; i++) {
        feed(&f, &t, true, 6u);
        feed(&f, &t, false, 6u + 2u * REED_FILTER_MAX);
    }
    CHECK(t.deviations == 4u);
    CHECK(t.changed == 0u);
}

static void test_no_deviation_before_the_first_level(void)
{
    reed_filter_t f;
    tally_t t = {0};
    reed_filter_init(&f);
    feed(&f, &t, true, 5u);
    feed(&f, &t, false, 3u);
    feed(&f, &t, true, 2u);
    CHECK(!reed_filter_known(&f));
    CHECK(t.deviations == 0u);
    CHECK(t.changed == 0u);
}

static void test_slow_magnet_at_zone_edge(void)
{
    reed_filter_t f;
    tally_t t = {0};
    reed_filter_init(&f);
    for (unsigned i = 0; i < 30u; i++) {
        feed(&f, &t, true, 3u);
        feed(&f, &t, false, 2u);
    }
    CHECK(t.fed == 150u);
    CHECK(t.changed == 1u);
    CHECK(t.changed_at <= 150u);
    CHECK(reed_filter_active(&f));
    // Keep going: the level never changes again and the wobble is not counted as a deviation.
    for (unsigned i = 0; i < 100u; i++) {
        feed(&f, &t, true, 3u);
        feed(&f, &t, false, 2u);
    }
    CHECK(t.changed == 1u);
    CHECK(t.deviations == 0u);
    CHECK(reed_filter_active(&f));
}

/* ---- Glitch window ---- */

static uint32_t g_t0;

static void test_glitch_window_counts_the_last_minute(void)
{
    reed_glitch_window_t w;
    reed_glitch_init(&w, g_t0);
    CHECK(reed_glitch_count(&w, g_t0) == 0u);
    uint32_t t = g_t0;
    for (unsigned i = 1; i <= 6u; i++) {
        const bool crossed = reed_glitch_add(&w, t);
        CHECK(crossed == (i == REED_UNSTABLE_PER_MIN + 1u));
        t += 1500u;
    }
    CHECK(reed_glitch_count(&w, g_t0 + 10000u) == 6u);
    CHECK(reed_glitch_count(&w, g_t0 + 7500u + 61000u) == 0u);
    t = g_t0 + 7500u + 61000u;
    for (unsigned i = 1; i <= 6u; i++) {
        CHECK(reed_glitch_add(&w, t) == (i == REED_UNSTABLE_PER_MIN + 1u));
        t += 1500u;
    }
    CHECK(reed_glitch_count(&w, t) == 6u);
}

static void test_glitch_window_does_not_repeat_the_event_while_above(void)
{
    reed_glitch_window_t w;
    reed_glitch_init(&w, g_t0);
    unsigned crossings = 0;
    for (unsigned i = 0; i < 20u; i++) {
        if (reed_glitch_add(&w, g_t0 + i * 500u)) {
            crossings++;
        }
    }
    CHECK(crossings == 1u);
    CHECK(reed_glitch_count(&w, g_t0 + 9500u) == 20u);
}

static void test_glitch_window_forgets_old_seconds_one_by_one(void)
{
    reed_glitch_window_t w;
    reed_glitch_init(&w, g_t0);
    CHECK(!reed_glitch_add(&w, g_t0));
    CHECK(!reed_glitch_add(&w, g_t0 + 30000u));
    CHECK(reed_glitch_count(&w, g_t0 + 59999u) == 2u);
    CHECK(reed_glitch_count(&w, g_t0 + 60000u) == 1u);
    CHECK(reed_glitch_count(&w, g_t0 + 89999u) == 1u);
    CHECK(reed_glitch_count(&w, g_t0 + 90000u) == 0u);
}

static void test_glitch_window_keeps_counts_across_the_wrap(void)
{
    // The wrap falls 296 ms into a second on the 1000 ms grid, so a window built on now / 1000 would shift.
    reed_glitch_window_t w;
    const uint32_t t0 = UINT32_MAX - WRAP_MARGIN_MS;
    reed_glitch_init(&w, t0);
    const uint32_t at[6] = {t0 + 1000u, t0 + 1500u, t0 + 2000u, t0 + 4000u, t0 + 4500u, t0 + 5000u};
    for (unsigned i = 0; i < 6u; i++) {
        CHECK(reed_glitch_add(&w, at[i]) == (i == 5u));
    }
    CHECK(reed_glitch_count(&w, t0 + 5000u) == 6u);
}

// Steady: the counter sits on the edge of the known level, so no level change is under way.
static void test_steady_only_on_the_edge_of_a_known_level(void)
{
    reed_filter_t f;
    tally_t t = {0};
    reed_filter_init(&f);
    CHECK(!reed_filter_steady(&f, true));
    feed(&f, &t, true, REED_FILTER_MAX / 2u);
    CHECK(reed_filter_known(&f));
    CHECK(reed_filter_steady(&f, true));

    feed(&f, &t, false, 1);  // the magnet leaves: the level is still "closed" for REED_STABLE_MS
    CHECK(reed_filter_active(&f));
    CHECK(!reed_filter_steady(&f, false));
    feed(&f, &t, false, REED_FILTER_MAX - 2u);
    CHECK(reed_filter_active(&f));
    CHECK(!reed_filter_steady(&f, false));
    feed(&f, &t, false, 1);
    CHECK(!reed_filter_active(&f));
    CHECK(reed_filter_steady(&f, false));

    feed(&f, &t, true, 1);  // a glitch: off the edge until the counter is back on it
    CHECK(!reed_filter_steady(&f, true));
    feed(&f, &t, false, 1);
    CHECK(reed_filter_steady(&f, false));
}

// A step whose sample the clock skips still reads the contact. If that reading already differs from the
// filtered level, a level change may be under way, though the counter has not moved off its edge.
static void test_steady_needs_this_steps_contact_to_match_the_level(void)
{
    reed_filter_t f;
    settle(&f, true);
    CHECK(reed_filter_steady(&f, true));
    CHECK(!reed_filter_steady(&f, false));
    settle(&f, false);
    CHECK(reed_filter_steady(&f, false));
    CHECK(!reed_filter_steady(&f, true));
}

// The filter counts samples, so only samples one period apart may be counted. A late task catching up runs
// several steps at once; counting them would end the stable window early.
static void test_sample_clock_counts_one_sample_per_period(void)
{
    reed_sample_clock_t c;
    reed_sample_clock_init(&c);
    CHECK(reed_sample_due(&c, 100u, 1u));  // the first sample
    CHECK(!reed_sample_due(&c, 100u, 1u));
    CHECK(reed_sample_due(&c, 101u, 1u));
    CHECK(!reed_sample_due(&c, 101u, 1u));
    CHECK(reed_sample_due(&c, 105u, 1u));  // after a stall: one sample, not five

    reed_sample_clock_init(&c);
    CHECK(reed_sample_due(&c, 7u, 2u));
    CHECK(!reed_sample_due(&c, 8u, 2u));
    CHECK(reed_sample_due(&c, 9u, 2u));

    reed_sample_clock_init(&c);
    CHECK(reed_sample_due(&c, UINT32_MAX, 1u));
    CHECK(!reed_sample_due(&c, UINT32_MAX, 1u));
    CHECK(reed_sample_due(&c, 0u, 1u));  // across the wrap
}

static void test_catch_up_burst_does_not_shorten_the_stable_window(void)
{
    reed_filter_t f;
    settle(&f, true);
    reed_sample_clock_t c;
    reed_sample_clock_init(&c);
    tally_t t = {0};
    uint32_t tick = 1000u;
    // A stall: REED_FILTER_MAX steps run back to back within one tick, the magnet already gone.
    for (unsigned i = 0; i < REED_FILTER_MAX; i++) {
        if (reed_sample_due(&c, tick, 1u)) {
            feed(&f, &t, false, 1);
        }
    }
    CHECK(reed_filter_active(&f));
    CHECK(t.fed == 1u);
    // Then one step per tick: the level changes on the REED_FILTER_MAX-th counted sample.
    while (t.changed == 0u) {
        tick++;
        if (reed_sample_due(&c, tick, 1u)) {
            feed(&f, &t, false, 1);
        }
    }
    CHECK(!reed_filter_active(&f));
    CHECK(t.fed == REED_FILTER_MAX);
    CHECK(tick - 1000u == REED_FILTER_MAX - 1u);
}

int main(void)
{
    RUN_TEST(test_window_is_thirty_samples);
    RUN_TEST(test_first_level_needs_half_the_window);
    RUN_TEST(test_first_open_level_is_reported_too);
    RUN_TEST(test_change_takes_the_stable_window);
    RUN_TEST(test_change_to_open_takes_the_stable_window);
    RUN_TEST(test_single_glitch_delays_change_by_20ms);
    RUN_TEST(test_bounce_on_change_is_not_a_deviation);
    RUN_TEST(test_excursion_without_change_is_one_deviation);
    RUN_TEST(test_deviation_is_reported_after_the_stable_window_at_the_edge);
    RUN_TEST(test_excursion_before_a_level_change_counts_zero);
    RUN_TEST(test_one_episode_is_one_deviation);
    RUN_TEST(test_each_separate_excursion_is_counted);
    RUN_TEST(test_no_deviation_before_the_first_level);
    RUN_TEST(test_slow_magnet_at_zone_edge);
    RUN_TEST(test_steady_only_on_the_edge_of_a_known_level);
    RUN_TEST(test_steady_needs_this_steps_contact_to_match_the_level);
    RUN_TEST(test_sample_clock_counts_one_sample_per_period);
    RUN_TEST(test_catch_up_burst_does_not_shorten_the_stable_window);

    const uint32_t starts[2] = {0u, UINT32_MAX - 3000u};
    for (unsigned i = 0; i < 2u; i++) {
        g_t0 = starts[i];
        RUN_TEST(test_glitch_window_counts_the_last_minute);
        RUN_TEST(test_glitch_window_does_not_repeat_the_event_while_above);
        RUN_TEST(test_glitch_window_forgets_old_seconds_one_by_one);
    }
    RUN_TEST(test_glitch_window_keeps_counts_across_the_wrap);
    return MINITEST_RESULT();
}
