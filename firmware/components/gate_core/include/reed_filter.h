/* Reed switch filter: an integrating counter per input and a one-minute window of false deviations.
 * See the "Сигнали датчиків" section of the spec. Pure C, no heap, no ESP-IDF. */
#ifndef REED_FILTER_H
#define REED_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#include "gate_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Counter range 0..REED_FILTER_MAX: a level change takes REED_STABLE_MS of steady samples. */
#define REED_FILTER_MAX (REED_STABLE_MS / GATE_STEP_MS)
/* More deviations than this in a minute raise the "unstable reed switch" event. */
#define REED_UNSTABLE_PER_MIN 5u

typedef enum {
    REED_EVENT_NONE,
    REED_EVENT_CHANGED,    /* the level changed; also the first known level */
    REED_EVENT_DEVIATION,  /* a false deviation: the counter left an edge and settled back on it */
} reed_event_t;

typedef struct reed_filter {
    uint8_t count;     /* 0..REED_FILTER_MAX, +1 per "closed" sample, -1 per "open" sample */
    bool known;        /* a level has been reached since init */
    bool active;       /* the filtered level, true when the magnet is near (contact closed) */
    bool off_edge;     /* the counter left the edge of the current level and has not yet stayed back */
    uint8_t edge_run;  /* samples the counter has stayed on that edge since it came back */
} reed_filter_t;

/* Counter at REED_FILTER_MAX / 2, level unknown. */
void reed_filter_init(reed_filter_t *f);

/* Takes one raw sample; call every GATE_STEP_MS.
 * A level change happens when the counter reaches the edge opposite to the current level (any edge
 * while the level is unknown). A deviation is reported once, after the counter left the edge of the
 * current level, came back to it and then stayed there for REED_FILTER_MAX samples; if the level
 * changes before that, the excursion belongs to the change and is not counted. */
reed_event_t reed_filter_sample(reed_filter_t *f, bool raw_active);

bool reed_filter_known(const reed_filter_t *f);
/* The filtered level; meaningful only when reed_filter_known() is true. */
bool reed_filter_active(const reed_filter_t *f);
/* The level is known, the counter sits on its edge and raw_active, this step's contact reading, matches the
 * level: no level change is under way. False from the first reading off the level until the counter is back on
 * its edge or has reached the other one: for up to REED_STABLE_MS after the magnet left, the level is that of a
 * contact already open. The reading counts even when reed_sample_due skipped this step's sample. */
bool reed_filter_steady(const reed_filter_t *f, bool raw_active);

/* The filter counts samples, not time: REED_STABLE_MS holds only while the samples are GATE_STEP_MS apart. A
 * task that ran late catches up with several steps at once, and counting their samples would shorten the
 * stable window. The clock lets through one sample per period. */
typedef struct reed_sample_clock {
    bool started;   /* a sample has been let through */
    uint32_t last;  /* when */
} reed_sample_clock_t;

void reed_sample_clock_init(reed_sample_clock_t *c);
/* True for the first sample and for one at least `period` after the last one let through; the caller then
 * samples every filter. now and period share one unit (the gate task gives RTOS ticks) and now may wrap. */
bool reed_sample_due(reed_sample_clock_t *c, uint32_t now, uint32_t period);

/* Deviations in the last 60 s, as 60 one-second buckets. bucket_ms is the start of the newest bucket
 * and advances in 1000 ms steps by subtraction only, so the window survives the uint32_t wrap
 * (2^32 ms is not a whole number of seconds). */
typedef struct reed_glitch_window {
    uint8_t per_s[60];
    uint8_t newest;
    uint32_t bucket_ms;
    bool above;
} reed_glitch_window_t;

void reed_glitch_init(reed_glitch_window_t *w, uint32_t now_ms);

/* Records one deviation at now_ms. Returns true once when the count of the last minute goes above
 * REED_UNSTABLE_PER_MIN; it can return true again after the count has fallen back to the limit. */
bool reed_glitch_add(reed_glitch_window_t *w, uint32_t now_ms);

/* Deviations in the last 60 s. */
uint16_t reed_glitch_count(reed_glitch_window_t *w, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* REED_FILTER_H */
