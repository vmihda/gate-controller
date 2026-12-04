// Host tests for event_log: a ring of the last EVENT_LOG_CAPACITY events with growing sequence numbers.
#include <stddef.h>
#include <stdint.h>

#include "event_log.h"
#include "minitest.h"

static void add_n(event_log_t *l, uint32_t from, uint32_t count)
{
    for (uint32_t i = 0; i < count; i++) {
        event_log_add(l, (from + i) * 10u, EVENT_COMMAND, (int32_t)(from + i));
    }
}

static void test_add_and_read_in_order(void)
{
    event_log_t l;
    event_log_init(&l);
    event_log_add(&l, 10u, EVENT_BOOT, 1);
    event_log_add(&l, 20u, EVENT_REED_CLOSED, 0);
    event_log_add(&l, 30u, EVENT_FAULT_ENTER, -5);

    event_rec_t out[8];
    uint32_t first = 99u, next = 99u;
    const size_t n = event_log_read(&l, 0u, out, 8u, &first, &next);
    CHECK(n == 3u);
    CHECK(first == 0u);
    CHECK(next == 3u);
    CHECK(out[0].at_ms == 10u && out[0].kind == EVENT_BOOT && out[0].data == 1);
    CHECK(out[1].at_ms == 20u && out[1].kind == EVENT_REED_CLOSED && out[1].data == 0);
    CHECK(out[2].at_ms == 30u && out[2].kind == EVENT_FAULT_ENTER && out[2].data == -5);
}

static void test_empty_log_reads_nothing(void)
{
    event_log_t l;
    event_log_init(&l);
    event_rec_t out[4];
    uint32_t first = 99u, next = 99u;
    CHECK(event_log_read(&l, 0u, out, 4u, &first, &next) == 0u);
    CHECK(first == 0u);
    CHECK(next == 0u);
}

static void test_overflow_keeps_the_last_100(void)
{
    event_log_t l;
    event_log_init(&l);
    add_n(&l, 0u, 150u);

    event_rec_t out[EVENT_LOG_CAPACITY + 10u];
    uint32_t first = 0u, next = 0u;
    const size_t n = event_log_read(&l, 0u, out, EVENT_LOG_CAPACITY + 10u, &first, &next);
    CHECK(n == EVENT_LOG_CAPACITY);
    CHECK(first == 50u);
    CHECK(next == 150u);
    CHECK(out[0].data == 50);
    CHECK(out[EVENT_LOG_CAPACITY - 1u].data == 149);
    for (size_t i = 0; i < n; i++) {
        CHECK(out[i].data == (int32_t)(50u + i));
    }
}

static void test_read_from_the_middle(void)
{
    event_log_t l;
    event_log_init(&l);
    add_n(&l, 0u, 150u);

    event_rec_t out[200];
    uint32_t first = 0u, next = 0u;
    const size_t n = event_log_read(&l, 120u, out, 200u, &first, &next);
    CHECK(n == 30u);
    CHECK(out[0].data == 120);
    CHECK(out[29].data == 149);
    CHECK(first == 50u);
    CHECK(next == 150u);
}

static void test_read_from_older_than_kept_starts_at_oldest(void)
{
    event_log_t l;
    event_log_init(&l);
    add_n(&l, 0u, 150u);

    event_rec_t out[4];
    uint32_t first = 0u, next = 0u;
    CHECK(event_log_read(&l, 10u, out, 4u, &first, &next) == 4u);
    CHECK(out[0].data == 50);
    CHECK(out[3].data == 53);
}

static void test_read_from_the_future_is_empty(void)
{
    event_log_t l;
    event_log_init(&l);
    add_n(&l, 0u, 5u);

    event_rec_t out[4];
    uint32_t first = 99u, next = 99u;
    CHECK(event_log_read(&l, 5u, out, 4u, &first, &next) == 0u);
    CHECK(event_log_read(&l, 6u, out, 4u, &first, &next) == 0u);
    CHECK(event_log_read(&l, UINT32_MAX, out, 4u, &first, &next) == 0u);
    CHECK(first == 0u);
    CHECK(next == 5u);
}

static void test_read_stops_at_max(void)
{
    event_log_t l;
    event_log_init(&l);
    add_n(&l, 0u, 30u);

    event_rec_t out[20];
    uint32_t first = 0u, next = 0u;
    CHECK(event_log_read(&l, 0u, out, 20u, &first, &next) == 20u);
    CHECK(out[19].data == 19);
    // The caller continues from where the previous read ended.
    CHECK(event_log_read(&l, 20u, out, 20u, &first, &next) == 10u);
    CHECK(out[0].data == 20);
    CHECK(event_log_read(&l, 0u, out, 0u, &first, &next) == 0u);
}

// The clock wraps at 2^32 ms; the order is the order of the sequence numbers, not of the times.
static void test_times_across_the_wrap_keep_sequence_order(void)
{
    event_log_t l;
    event_log_init(&l);
    event_log_add(&l, UINT32_MAX - 5u, EVENT_PULSE, 1);
    event_log_add(&l, UINT32_MAX, EVENT_PULSE, 2);
    event_log_add(&l, 4u, EVENT_PULSE, 3);
    event_log_add(&l, 9u, EVENT_PULSE, 4);

    event_rec_t out[4];
    uint32_t first = 0u, next = 0u;
    CHECK(event_log_read(&l, 0u, out, 4u, &first, &next) == 4u);
    CHECK(out[0].data == 1 && out[0].at_ms == UINT32_MAX - 5u);
    CHECK(out[1].data == 2);
    CHECK(out[2].data == 3 && out[2].at_ms == 4u);
    CHECK(out[3].data == 4);
}

// The page keeps the names; the numbers must not move.
static void test_kind_values_are_fixed(void)
{
    CHECK(EVENT_BOOT == 1);
    CHECK(EVENT_REED_CLOSED == 2);
    CHECK(EVENT_PULSE == 5);
    CHECK(EVENT_FAULT_ENTER == 7);
    CHECK(EVENT_WIFI_LOST == 11);
    CHECK(EVENT_SETTINGS_DEFAULTED == 16);
}

int main(void)
{
    RUN_TEST(test_add_and_read_in_order);
    RUN_TEST(test_empty_log_reads_nothing);
    RUN_TEST(test_overflow_keeps_the_last_100);
    RUN_TEST(test_read_from_the_middle);
    RUN_TEST(test_read_from_older_than_kept_starts_at_oldest);
    RUN_TEST(test_read_from_the_future_is_empty);
    RUN_TEST(test_read_stops_at_max);
    RUN_TEST(test_times_across_the_wrap_keep_sequence_order);
    RUN_TEST(test_kind_values_are_fixed);
    return MINITEST_RESULT();
}
