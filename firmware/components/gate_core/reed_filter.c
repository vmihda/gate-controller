#include "reed_filter.h"

#define GLITCH_BUCKETS 60u
#define GLITCH_BUCKET_MS 1000u

void reed_filter_init(reed_filter_t *f)
{
    f->count = REED_FILTER_MAX / 2u;
    f->known = false;
    f->active = false;
    f->off_edge = false;
    f->edge_run = 0;
}

static void set_level(reed_filter_t *f, bool active)
{
    f->known = true;
    f->active = active;
    f->off_edge = false;
    f->edge_run = 0;
}

reed_event_t reed_filter_sample(reed_filter_t *f, bool raw_active)
{
    if (raw_active) {
        if (f->count < REED_FILTER_MAX) {
            f->count++;
        }
    } else if (f->count > 0u) {
        f->count--;
    }

    if (f->count == REED_FILTER_MAX && (!f->known || !f->active)) {
        set_level(f, true);
        return REED_EVENT_CHANGED;
    }
    if (f->count == 0u && (!f->known || f->active)) {
        set_level(f, false);
        return REED_EVENT_CHANGED;
    }
    if (!f->known) {
        return REED_EVENT_NONE;
    }

    const uint8_t edge = f->active ? REED_FILTER_MAX : 0u;
    if (f->count != edge) {
        f->off_edge = true;
        f->edge_run = 0;
        return REED_EVENT_NONE;
    }
    if (!f->off_edge) {
        return REED_EVENT_NONE;
    }
    f->edge_run++;
    if (f->edge_run < REED_FILTER_MAX) {
        return REED_EVENT_NONE;
    }
    f->off_edge = false;
    f->edge_run = 0;
    return REED_EVENT_DEVIATION;
}

bool reed_filter_known(const reed_filter_t *f)
{
    return f->known;
}

bool reed_filter_active(const reed_filter_t *f)
{
    return f->active;
}

bool reed_filter_steady(const reed_filter_t *f, bool raw_active)
{
    return f->known && raw_active == f->active && f->count == (f->active ? REED_FILTER_MAX : 0u);
}

void reed_sample_clock_init(reed_sample_clock_t *c)
{
    c->started = false;
    c->last = 0;
}

bool reed_sample_due(reed_sample_clock_t *c, uint32_t now, uint32_t period)
{
    if (c->started && (uint32_t)(now - c->last) < period) {
        return false;
    }
    c->started = true;
    c->last = now;
    return true;
}

void reed_glitch_init(reed_glitch_window_t *w, uint32_t now_ms)
{
    for (unsigned i = 0; i < GLITCH_BUCKETS; i++) {
        w->per_s[i] = 0;
    }
    w->newest = 0;
    w->bucket_ms = now_ms;
    w->above = false;
}

/* Moves the newest bucket to the second that holds now_ms, clearing the buckets it passes. Returns the
 * count of the last minute and clears the "above" latch once the count is back within the limit. */
static uint16_t glitch_advance(reed_glitch_window_t *w, uint32_t now_ms)
{
    const uint32_t steps = (uint32_t)(now_ms - w->bucket_ms) / GLITCH_BUCKET_MS;
    if (steps >= GLITCH_BUCKETS) {
        for (unsigned i = 0; i < GLITCH_BUCKETS; i++) {
            w->per_s[i] = 0;
        }
    } else {
        for (uint32_t i = 0; i < steps; i++) {
            w->newest = (uint8_t)((w->newest + 1u) % GLITCH_BUCKETS);
            w->per_s[w->newest] = 0;
        }
    }
    w->bucket_ms += steps * GLITCH_BUCKET_MS;

    uint16_t total = 0;
    for (unsigned i = 0; i < GLITCH_BUCKETS; i++) {
        total = (uint16_t)(total + w->per_s[i]);
    }
    if (total <= REED_UNSTABLE_PER_MIN) {
        w->above = false;
    }
    return total;
}

bool reed_glitch_add(reed_glitch_window_t *w, uint32_t now_ms)
{
    (void)glitch_advance(w, now_ms);
    if (w->per_s[w->newest] < UINT8_MAX) {
        w->per_s[w->newest]++;
    }
    const uint16_t total = glitch_advance(w, now_ms);
    if (total > REED_UNSTABLE_PER_MIN && !w->above) {
        w->above = true;
        return true;
    }
    return false;
}

uint16_t reed_glitch_count(reed_glitch_window_t *w, uint32_t now_ms)
{
    return glitch_advance(w, now_ms);
}
