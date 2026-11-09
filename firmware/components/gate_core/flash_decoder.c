#include "flash_decoder.h"

#include "gate_config.h"

static bool in_band(uint32_t period_ms, uint32_t nominal_ms)
{
    return period_ms >= GATE_PERIOD_MIN_MS(nominal_ms) && period_ms <= GATE_PERIOD_MAX_MS(nominal_ms);
}

static gate_state_t classify_period(uint32_t period_ms)
{
    if (in_band(period_ms, FLASH_SLOW_PERIOD_MS)) {
        return GATE_STATE_OPENING;
    }
    if (in_band(period_ms, FLASH_FAST_PERIOD_MS)) {
        return GATE_STATE_CLOSING;
    }
    return GATE_STATE_UNKNOWN;
}

/* A filtered edge: the period is measured against the previous edge in the same direction. */
static void commit_edge(flash_decoder_t *d, bool lit, uint32_t at_ms)
{
    const unsigned dir = lit ? 1u : 0u;
    if (!d->run_active) {
        d->have_edge[0] = false;
        d->have_edge[1] = false;
        d->state = GATE_STATE_UNKNOWN;
        d->run_motion = GATE_MOTION_NONE;
        d->run_active = true;
    }
    d->level_lit = lit;
    if (d->have_edge[dir]) {
        d->state = classify_period((uint32_t)(at_ms - d->last_edge_ms[dir]));
        if (d->state == GATE_STATE_OPENING) {
            d->run_motion = GATE_MOTION_OPENING;
        } else if (d->state == GATE_STATE_CLOSING) {
            d->run_motion = GATE_MOTION_CLOSING;
        }
    }
    d->have_edge[dir] = true;
    d->last_edge_ms[dir] = at_ms;
    d->last_any_edge_ms = at_ms;
}

static void enter_steady(flash_decoder_t *d)
{
    /* The last period of a run may be truncated (UNKNOWN), so use the motion seen during the run. */
    if (d->run_motion != GATE_MOTION_NONE) {
        d->last_motion = d->run_motion;
    }
    d->state = d->level_lit ? GATE_STATE_NOT_CLOSED : GATE_STATE_CLOSED;
    d->run_active = false;
}

static void settle(flash_decoder_t *d, uint32_t now_ms)
{
    if (d->pending_low && (uint32_t)(now_ms - d->fall_raw_ms) > FLASH_GLITCH_MS) {
        d->pending_low = false;
        commit_edge(d, false, d->fall_raw_ms);
    }
    if (d->run_active && d->level_known && (uint32_t)(now_ms - d->last_any_edge_ms) > GATE_STEADY_AFTER_MS) {
        enter_steady(d);
    }
}

void flash_decoder_init(flash_decoder_t *d, uint32_t now_ms)
{
    *d = (flash_decoder_t){
        .state = GATE_STATE_UNKNOWN,
        .last_motion = GATE_MOTION_NONE,
        .run_active = true,
        .last_any_edge_ms = now_ms,
    };
}

void flash_decoder_on_level(flash_decoder_t *d, bool lit, uint32_t now_ms)
{
    settle(d, now_ms);
    if (!d->level_known) {
        d->level_known = true;
        d->level_lit = lit;
        d->last_any_edge_ms = now_ms;
    } else if (!lit) {
        if (d->level_lit && !d->pending_low) {
            d->pending_low = true;
            d->fall_raw_ms = now_ms;
        }
    } else if (d->pending_low) {
        d->pending_low = false;  /* a short low gap: chopping or a glitch */
    } else if (!d->level_lit) {
        commit_edge(d, true, now_ms);
    }
}

void flash_decoder_tick(flash_decoder_t *d, uint32_t now_ms)
{
    settle(d, now_ms);
}

gate_state_t flash_decoder_state(const flash_decoder_t *d)
{
    return d->state;
}

gate_motion_t flash_decoder_last_motion(const flash_decoder_t *d)
{
    return d->last_motion;
}
