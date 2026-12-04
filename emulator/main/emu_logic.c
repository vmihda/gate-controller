#include "emu_logic.h"

emu_reconfig_t emu_reconfigure_check(bool model_closed, bool raw_contact_closed, bool debounced_contact_closed)
{
    if (!model_closed) {
        return EMU_RECONFIG_NOT_CLOSED;
    }
    return raw_contact_closed || debounced_contact_closed ? EMU_RECONFIG_CONTACT_HELD : EMU_RECONFIG_OK;
}

void emu_history_init(emu_history_t *h)
{
    *h = (emu_history_t){0};
}

void emu_history_record_closure(emu_history_t *h, uint32_t length_ms)
{
    h->closures++;
    h->last_closure_ms = length_ms;
}

void emu_debounce_init(emu_debounce_t *d, bool initial)
{
    d->stable = initial;
    d->disagree_count = 0;
}

bool emu_debounce_update(emu_debounce_t *d, bool raw)
{
    if (raw == d->stable) {
        d->disagree_count = 0;
        return false;
    }
    if (++d->disagree_count < EMU_DEBOUNCE_SAMPLES) {
        return false;
    }
    d->stable = raw;
    d->disagree_count = 0;
    return true;
}

bool emu_debounce_stable(const emu_debounce_t *d)
{
    return d->stable;
}

void emu_glitch_init(emu_glitch_t *g)
{
    *g = (emu_glitch_t){0};
}

uint32_t emu_glitch_update(emu_glitch_t *g, bool raw_closed, bool debounced_closed)
{
    if (debounced_closed) {
        g->pending_ms = 0;
        g->open_run = 0;
        return 0;
    }
    if (raw_closed) {
        g->pending_ms++;
        g->open_run = 0;
        return 0;
    }
    if (g->pending_ms == 0 || ++g->open_run < EMU_DEBOUNCE_SAMPLES) {
        return 0;
    }
    const uint32_t closed_ms = g->pending_ms;
    g->pending_ms = 0;
    g->open_run = 0;
    g->count++;
    return closed_ms;
}

uint32_t emu_glitch_count(const emu_glitch_t *g)
{
    return g->count;
}
