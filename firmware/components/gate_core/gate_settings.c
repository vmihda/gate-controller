#include "gate_settings.h"

#include <stddef.h>
#include <string.h>

#include "door_timing.h"
#include "gate_config.h"

#define MS_PER_S 1000u
/* Slack added to the travel window, in seconds. */
#define WINDOW_SLACK_S 5u
/* The travel sum is scaled by 1.2 as 6 / 5 in integer arithmetic. */
#define WINDOW_TRAVEL_NUM 6u
#define WINDOW_TRAVEL_DEN 5u
/* Five digits hold the largest uint16_t; a longer field is rejected before it can overflow. */
#define MAX_FIELD_DIGITS 5u

enum { FIELD_OPEN, FIELD_CLOSE, FIELD_DELAY, FIELD_COUNT };

static const char *const FIELD_NAMES[FIELD_COUNT] = {"open_s", "close_s", "delay_s"};

static bool in_range(uint16_t value, uint32_t min, uint32_t max)
{
    return value >= min && value <= max;
}

void gate_settings_defaults(gate_settings_t *s)
{
    s->open_s = 30;
    s->close_s = 30;
    s->delay_s = 10;
}

void gate_settings_demo_defaults(gate_settings_t *s)
{
    s->open_s = 15;
    s->close_s = 15;
    s->delay_s = 2;
}

bool gate_settings_validate(const gate_settings_t *s)
{
    return in_range(s->open_s, GATE_TRAVEL_MIN_S, GATE_TRAVEL_MAX_S) &&
           in_range(s->close_s, GATE_TRAVEL_MIN_S, GATE_TRAVEL_MAX_S) &&
           in_range(s->delay_s, 0, GATE_DELAY_MAX_S);
}

/* Plain decimal digits only; a leading zero is allowed only for the single digit "0". */
static bool parse_decimal(const char *text, size_t length, uint16_t *value)
{
    if (length == 0 || length > MAX_FIELD_DIGITS || (length > 1 && text[0] == '0')) {
        return false;
    }
    uint32_t result = 0;
    for (size_t i = 0; i < length; i++) {
        if (text[i] < '0' || text[i] > '9') {
            return false;
        }
        result = result * 10u + (uint32_t)(text[i] - '0');
    }
    if (result > UINT16_MAX) {
        return false;
    }
    *value = (uint16_t)result;
    return true;
}

static int field_index(const char *name, size_t length)
{
    for (int i = 0; i < FIELD_COUNT; i++) {
        if (strlen(FIELD_NAMES[i]) == length && memcmp(FIELD_NAMES[i], name, length) == 0) {
            return i;
        }
    }
    return -1;
}

bool gate_settings_from_form(const char *body, gate_settings_t *out)
{
    if (body == NULL) {
        return false;
    }
    uint16_t values[FIELD_COUNT] = {0};
    bool seen[FIELD_COUNT] = {false};
    const char *cursor = body;
    for (;;) {
        const char *end = strchr(cursor, '&');
        const size_t pair_length = end != NULL ? (size_t)(end - cursor) : strlen(cursor);
        const char *equals = memchr(cursor, '=', pair_length);
        if (equals == NULL) {
            return false;
        }
        const int index = field_index(cursor, (size_t)(equals - cursor));
        if (index < 0 || seen[index]) {
            return false;
        }
        const char *text = equals + 1;
        if (!parse_decimal(text, pair_length - (size_t)(text - cursor), &values[index])) {
            return false;
        }
        seen[index] = true;
        if (end == NULL) {
            break;
        }
        cursor = end + 1;
    }
    for (int i = 0; i < FIELD_COUNT; i++) {
        if (!seen[i]) {
            return false;
        }
    }
    const gate_settings_t parsed = {values[FIELD_OPEN], values[FIELD_CLOSE], values[FIELD_DELAY]};
    if (!gate_settings_validate(&parsed)) {
        return false;
    }
    *out = parsed;
    return true;
}

uint32_t gate_settings_window_ms(const gate_settings_t *s)
{
    const uint32_t travel_s = (uint32_t)s->open_s + s->close_s;
    return 2u * s->delay_s * MS_PER_S + travel_s * MS_PER_S * WINDOW_TRAVEL_NUM / WINDOW_TRAVEL_DEN +
           WINDOW_SLACK_S * MS_PER_S;
}

uint32_t gate_settings_confirm_ms(const gate_settings_t *s)
{
    return GATE_PULSE_MS + (uint32_t)s->delay_s * MS_PER_S + DOOR_DEPART_MARGIN_MS;
}

uint32_t gate_settings_end_settle_ms(const gate_settings_t *s)
{
    return DOOR_END_SETTLE_MS + (uint32_t)s->delay_s * MS_PER_S + DOOR_REVERSE_MARGIN_MS;
}

uint32_t gate_settings_max_wait_ms(const gate_settings_t *s)
{
    return gate_settings_confirm_ms(s) + gate_settings_window_ms(s) + gate_settings_end_settle_ms(s);
}

uint32_t gate_settings_max_command_ms(const gate_settings_t *s)
{
    return gate_settings_max_wait_ms(s) + 2u * gate_settings_confirm_ms(s) + gate_settings_window_ms(s) +
           gate_settings_end_settle_ms(s);
}

bool gate_settings_travel_over(const gate_settings_t *s, bool opening, uint32_t measured_ms)
{
    const uint32_t limit_ms = (uint32_t)(opening ? s->open_s : s->close_s) * MS_PER_S;
    return measured_ms > limit_ms;
}
