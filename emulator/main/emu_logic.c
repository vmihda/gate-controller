#include "emu_logic.h"

#include <stddef.h>
#include <string.h>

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

/* A whole decimal number min..max, digits only. The bound is checked after every digit, so a long string cannot
 * overflow. */
static bool parse_whole(const char *text, uint32_t min, uint32_t max, uint32_t *out)
{
    if (text == NULL || *text == '\0') {
        return false;
    }
    uint32_t value = 0;
    for (const char *p = text; *p != '\0'; p++) {
        if (*p < '0' || *p > '9') {
            return false;
        }
        value = value * 10u + (uint32_t)(*p - '0');
        if (value > max) {
            return false;
        }
    }
    if (value < min) {
        return false;
    }
    *out = value;
    return true;
}

#define MS_PER_S 1000u

bool emu_parse_times(const char *open_s, const char *close_s, const char *delay_s, lg_sim_config_t *cfg)
{
    uint32_t open = 0;
    uint32_t close = 0;
    uint32_t delay = 0;
    if (cfg == NULL || !parse_whole(open_s, EMU_TRAVEL_MIN_S, EMU_TRAVEL_MAX_S, &open) ||
        !parse_whole(close_s, EMU_TRAVEL_MIN_S, EMU_TRAVEL_MAX_S, &close) ||
        !parse_whole(delay_s, 0u, EMU_DELAY_MAX_S, &delay)) {
        return false;
    }
    cfg->open_ms = open * MS_PER_S;
    cfg->close_ms = close * MS_PER_S;
    cfg->delay_ms = delay * MS_PER_S;
    return true;
}

bool emu_parse_autoclose(const char *seconds, lg_sim_config_t *cfg)
{
    uint32_t pause = 0;
    if (cfg == NULL || !parse_whole(seconds, 0u, EMU_AUTOCLOSE_MAX_S, &pause)) {
        return false;
    }
    cfg->autoclose_ms = pause * MS_PER_S;
    return true;
}

typedef struct {
    const char *name;
    int value;
} emu_choice_t;

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static bool choose(const emu_choice_t *choices, size_t count, const char *text, int *out)
{
    if (text == NULL) {
        return false;
    }
    for (size_t i = 0; i < count; i++) {
        if (strcmp(choices[i].name, text) == 0) {
            *out = choices[i].value;
            return true;
        }
    }
    return false;
}

static const emu_choice_t k_delay_pulse[] = {
    {"ignored", LG_DELAY_PULSE_IGNORED}, {"stops", LG_DELAY_PULSE_STOPS}, {"next_step", LG_DELAY_PULSE_NEXT_STEP}};
static const emu_choice_t k_pause_pulse[] = {{"closes", LG_PAUSE_PULSE_CLOSES},
                                             {"restarts_pause", LG_PAUSE_PULSE_RESTARTS_PAUSE},
                                             {"stops", LG_PAUSE_PULSE_STOPS}};
static const emu_choice_t k_power_up[] = {{"opens", LG_POWER_UP_OPENS}, {"closes", LG_POWER_UP_CLOSES}};
static const emu_choice_t k_homing[] = {
    {"same", LG_HOMING_SAME}, {"slow", LG_HOMING_SLOW}, {"shifted", LG_HOMING_SHIFTED}};
static const emu_choice_t k_after_open_stop[] = {{"closes", LG_AFTER_OPEN_STOP_CLOSES},
                                                 {"opens", LG_AFTER_OPEN_STOP_OPENS}};
static const emu_choice_t k_photocell_start[] = {{"refused", LG_PHOTOCELL_START_REFUSED},
                                                 {"then_reverse", LG_PHOTOCELL_START_THEN_REVERSE}};
static const emu_choice_t k_on_off[] = {{"off", 0}, {"on", 1}};

bool emu_parse_variant(const char *name, const char *value, lg_sim_config_t *cfg)
{
    if (name == NULL || cfg == NULL) {
        return false;
    }
    int v = 0;
    if (strcmp(name, "delay_pulse") == 0) {
        if (!choose(k_delay_pulse, ARRAY_LEN(k_delay_pulse), value, &v)) {
            return false;
        }
        cfg->delay_pulse = (lg_delay_pulse_t)v;
    } else if (strcmp(name, "pause_pulse") == 0) {
        if (!choose(k_pause_pulse, ARRAY_LEN(k_pause_pulse), value, &v)) {
            return false;
        }
        cfg->pause_pulse = (lg_pause_pulse_t)v;
    } else if (strcmp(name, "power_up") == 0) {
        if (!choose(k_power_up, ARRAY_LEN(k_power_up), value, &v)) {
            return false;
        }
        cfg->power_up = (lg_power_up_t)v;
    } else if (strcmp(name, "homing") == 0) {
        if (!choose(k_homing, ARRAY_LEN(k_homing), value, &v)) {
            return false;
        }
        cfg->homing = (lg_homing_t)v;
    } else if (strcmp(name, "after_open_stop") == 0) {
        if (!choose(k_after_open_stop, ARRAY_LEN(k_after_open_stop), value, &v)) {
            return false;
        }
        cfg->after_open_stop = (lg_after_open_stop_t)v;
    } else if (strcmp(name, "photocell_start") == 0) {
        if (!choose(k_photocell_start, ARRAY_LEN(k_photocell_start), value, &v)) {
            return false;
        }
        cfg->photocell_start = (lg_photocell_start_t)v;
    } else if (strcmp(name, "delay_before_reverse") == 0) {
        if (!choose(k_on_off, ARRAY_LEN(k_on_off), value, &v)) {
            return false;
        }
        cfg->delay_before_reverse = v != 0;
    } else {
        return false;
    }
    return true;
}

static const emu_choice_t k_reed_fault[] = {{"none", LG_REED_OK},
                                            {"both", LG_REED_BOTH_CLOSED},
                                            {"closed-stuck", LG_REED_CLOSED_STUCK},
                                            {"closed-cut", LG_REED_CLOSED_CUT},
                                            {"open-cut", LG_REED_OPEN_CUT}};

bool emu_parse_reed_fault(const char *name, lg_reed_fault_t *out)
{
    int v = 0;
    if (out == NULL || !choose(k_reed_fault, ARRAY_LEN(k_reed_fault), name, &v)) {
        return false;
    }
    *out = (lg_reed_fault_t)v;
    return true;
}
