#include "event_log.h"

void event_log_init(event_log_t *l)
{
    l->next = 0u;
    l->head = 0u;
    l->count = 0u;
}

void event_log_add(event_log_t *l, uint32_t at_ms, event_kind_t kind, int32_t data)
{
    l->recs[l->head] = (event_rec_t){.at_ms = at_ms, .kind = (uint8_t)kind, .data = data};
    l->head = (l->head + 1u) % EVENT_LOG_CAPACITY;
    if (l->count < EVENT_LOG_CAPACITY) {
        l->count++;
    }
    l->next++;
}

size_t event_log_read(const event_log_t *l, uint32_t from, event_rec_t *out, size_t max, uint32_t *first,
                      uint32_t *next)
{
    const uint32_t oldest = l->next - l->count;
    if (first != NULL) {
        *first = oldest;
    }
    if (next != NULL) {
        *next = l->next;
    }

    const uint32_t start = (from < oldest) ? oldest : from;
    if (start >= l->next || out == NULL) {
        return 0u;
    }

    size_t n = l->next - start;
    if (n > max) {
        n = max;
    }
    for (size_t i = 0; i < n; i++) {
        // The slot of the sequence number `seq` lies (next - seq) slots behind the head.
        const uint32_t seq = start + (uint32_t)i;
        const uint32_t behind = (l->next - seq) % EVENT_LOG_CAPACITY;
        out[i] = l->recs[(l->head + EVENT_LOG_CAPACITY - behind) % EVENT_LOG_CAPACITY];
    }
    return n;
}
