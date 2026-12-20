#include "web_json.h"

#include <string.h>

#include "gate_view.h"

/* A bounded writer: once something does not fit, every later put is ignored and the response is refused. */
typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    bool overflow;
} jw_t;

static void jw_char(jw_t *w, char c)
{
    // One byte stays for the NUL.
    if (w->overflow || w->len + 1u >= w->cap) {
        w->overflow = true;
        return;
    }
    w->buf[w->len++] = c;
}

/* Only for fixed text that needs no escaping: keys, punctuation, enum names. */
static void jw_raw(jw_t *w, const char *text)
{
    for (; *text != '\0'; text++) {
        jw_char(w, *text);
    }
}

static void jw_u32(jw_t *w, uint32_t v)
{
    char digits[10];
    size_t n = 0u;
    do {
        digits[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u);
    while (n > 0u) {
        jw_char(w, digits[--n]);
    }
}

static void jw_i32(jw_t *w, int32_t v)
{
    if (v < 0) {
        jw_char(w, '-');
        // Negate in unsigned arithmetic: INT32_MIN has no positive int32_t counterpart.
        jw_u32(w, 0u - (uint32_t)v);
    } else {
        jw_u32(w, (uint32_t)v);
    }
}

static void jw_bool(jw_t *w, bool v)
{
    jw_raw(w, v ? "true" : "false");
}

/* A fixed token as a JSON string: the names come from the enums and never need escaping. */
static void jw_token(jw_t *w, const char *name)
{
    jw_char(w, '"');
    jw_raw(w, name);
    jw_char(w, '"');
}

/* Text from outside as a JSON string, at most `max_chars` characters of it. Quote and backslash get a
 * backslash; every byte outside the printable ASCII range becomes \u00XX, so the result is valid JSON for any
 * input bytes. */
static void jw_text(jw_t *w, const char *text, size_t max_chars)
{
    static const char hex[] = "0123456789abcdef";
    jw_char(w, '"');
    for (size_t i = 0u; text != NULL && text[i] != '\0' && i < max_chars; i++) {
        const unsigned char c = (unsigned char)text[i];
        if (c == '"' || c == '\\') {
            jw_char(w, '\\');
            jw_char(w, (char)c);
        } else if (c < 0x20u || c > 0x7eu) {
            jw_raw(w, "\\u00");
            jw_char(w, hex[c >> 4]);
            jw_char(w, hex[c & 0x0fu]);
        } else {
            jw_char(w, (char)c);
        }
    }
    jw_char(w, '"');
}

static void jw_key(jw_t *w, const char *key)
{
    jw_token(w, key);
    jw_char(w, ':');
}

/* Ends the response: the NUL and the length, or -1 with an empty string. */
static int jw_finish(jw_t *w)
{
    if (w->overflow) {
        if (w->cap > 0u) {
            w->buf[0] = '\0';
        }
        return -1;
    }
    w->buf[w->len] = '\0';
    return (int)w->len;
}

static jw_t jw_begin(char *buf, size_t cap)
{
    jw_t w = {.buf = buf, .cap = cap, .len = 0u, .overflow = (buf == NULL || cap == 0u)};
    return w;
}

static void jw_reed(jw_t *w, const char *name, const web_reed_t *r)
{
    jw_key(w, name);
    jw_char(w, '{');
    jw_key(w, "raw");
    jw_bool(w, r->raw);
    jw_raw(w, ",");
    jw_key(w, "known");
    jw_bool(w, r->known);
    jw_raw(w, ",");
    jw_key(w, "level");
    jw_bool(w, r->known && r->active);
    jw_raw(w, ",");
    jw_key(w, "glitches");
    jw_u32(w, r->glitches_per_min);
    jw_char(w, '}');
}

int web_json_status(const web_gate_t *g, const web_device_t *d, const web_demo_t *demo_or_null, char *buf, size_t cap)
{
    jw_t w = jw_begin(buf, cap);
    if (g == NULL || d == NULL) {
        w.overflow = true;
        return jw_finish(&w);
    }

    gate_view_t view;
    gate_view_init(&view);
    gate_view_update(&view, &g->status);

    jw_char(&w, '{');
    jw_key(&w, "state");
    jw_token(&w, gate_state_name(g->status.state));
    jw_raw(&w, ",");
    jw_key(&w, "settled");
    jw_bool(&w, g->settled);
    jw_raw(&w, ",");
    jw_key(&w, "busy");
    jw_bool(&w, g->status.busy);
    jw_raw(&w, ",");
    jw_key(&w, "target");
    jw_token(&w, gate_target_name(g->status.target));
    jw_raw(&w, ",");
    jw_key(&w, "error");
    jw_token(&w, gate_error_name(g->status.error));
    jw_raw(&w, ",");

    jw_key(&w, "home");
    jw_char(&w, '{');
    jw_key(&w, "position");
    jw_token(&w, gate_view_position_name(view.position));
    jw_raw(&w, ",");
    jw_key(&w, "motion");
    jw_token(&w, gate_view_motion_name(view.motion));
    jw_raw(&w, ",");
    jw_key(&w, "fault");
    jw_bool(&w, view.fault);
    jw_raw(&w, "},");

    jw_key(&w, "reeds");
    jw_char(&w, '{');
    jw_reed(&w, "closed", &g->closed);
    jw_raw(&w, ",");
    jw_reed(&w, "open", &g->open);
    jw_raw(&w, "},");

    jw_key(&w, "measured");
    jw_char(&w, '{');
    jw_key(&w, "open_ms");
    jw_u32(&w, g->open_travel_ms);
    jw_raw(&w, ",");
    jw_key(&w, "close_ms");
    jw_u32(&w, g->close_travel_ms);
    jw_raw(&w, ",");
    jw_key(&w, "depart_ms");
    jw_u32(&w, g->depart_ms);
    jw_raw(&w, "},");

    jw_key(&w, "uptime_s");
    jw_u32(&w, d->uptime_s);
    jw_raw(&w, ",");
    jw_key(&w, "boots");
    jw_u32(&w, d->boots);
    jw_raw(&w, ",");
    jw_key(&w, "reset");
    jw_i32(&w, d->reset_reason);
    jw_raw(&w, ",");
    jw_key(&w, "version");
    jw_text(&w, d->version, WEB_VERSION_MAX_CHARS);
    jw_raw(&w, ",");
    jw_key(&w, "rssi");
    if (d->has_rssi) {
        jw_i32(&w, d->rssi_dbm);
    } else {
        jw_raw(&w, "null");
    }
    jw_raw(&w, ",");
    jw_key(&w, "heap_min");
    jw_u32(&w, d->min_free_heap);
    jw_raw(&w, ",");
    jw_key(&w, "stack_free");
    jw_u32(&w, d->server_stack_free);
    jw_raw(&w, ",");

    jw_key(&w, "demo");
    if (demo_or_null != NULL) {
        jw_char(&w, '{');
        jw_key(&w, "photocell");
        jw_bool(&w, demo_or_null->photocell);
        jw_raw(&w, ",");
        jw_key(&w, "stop_input");
        jw_bool(&w, demo_or_null->stop_input);
        jw_raw(&w, ",");
        jw_key(&w, "reed_fault");
        jw_u32(&w, demo_or_null->reed_fault);
        jw_char(&w, '}');
    } else {
        jw_raw(&w, "null");
    }
    jw_char(&w, '}');
    return jw_finish(&w);
}

int web_json_settings(const gate_settings_t *current, const gate_settings_t *defaults, char *buf, size_t cap)
{
    jw_t w = jw_begin(buf, cap);
    if (current == NULL || defaults == NULL) {
        w.overflow = true;
        return jw_finish(&w);
    }

    jw_char(&w, '{');
    jw_key(&w, "open_s");
    jw_u32(&w, current->open_s);
    jw_raw(&w, ",");
    jw_key(&w, "close_s");
    jw_u32(&w, current->close_s);
    jw_raw(&w, ",");
    jw_key(&w, "delay_s");
    jw_u32(&w, current->delay_s);
    jw_raw(&w, ",");
    jw_key(&w, "window_ms");
    jw_u32(&w, gate_settings_window_ms(current));
    jw_raw(&w, ",");
    jw_key(&w, "confirm_ms");
    jw_u32(&w, gate_settings_confirm_ms(current));
    jw_raw(&w, ",");
    jw_key(&w, "max_wait_ms");
    jw_u32(&w, gate_settings_max_wait_ms(current));
    jw_raw(&w, ",");
    jw_key(&w, "max_command_ms");
    jw_u32(&w, gate_settings_max_command_ms(current));
    jw_raw(&w, ",");
    jw_key(&w, "defaults");
    jw_char(&w, '{');
    jw_key(&w, "open_s");
    jw_u32(&w, defaults->open_s);
    jw_raw(&w, ",");
    jw_key(&w, "close_s");
    jw_u32(&w, defaults->close_s);
    jw_raw(&w, ",");
    jw_key(&w, "delay_s");
    jw_u32(&w, defaults->delay_s);
    jw_raw(&w, "}}");
    return jw_finish(&w);
}

int web_json_log(const event_rec_t *items, size_t n, uint32_t first, uint32_t next, char *buf, size_t cap)
{
    jw_t w = jw_begin(buf, cap);
    if (n > WEB_LOG_MAX_ITEMS || (n > 0u && items == NULL)) {
        w.overflow = true;
        return jw_finish(&w);
    }

    jw_char(&w, '{');
    jw_key(&w, "first");
    jw_u32(&w, first);
    jw_raw(&w, ",");
    jw_key(&w, "next");
    jw_u32(&w, next);
    jw_raw(&w, ",");
    jw_key(&w, "items");
    jw_char(&w, '[');
    for (size_t i = 0u; i < n; i++) {
        if (i > 0u) {
            jw_char(&w, ',');
        }
        jw_char(&w, '[');
        jw_u32(&w, items[i].at_ms);
        jw_char(&w, ',');
        jw_u32(&w, items[i].kind);
        jw_char(&w, ',');
        jw_i32(&w, items[i].data);
        jw_char(&w, ']');
    }
    jw_raw(&w, "]}");
    return jw_finish(&w);
}

/* A plain decimal number that ends at `end` (a NUL or an '&'); false for no digit, any other character or a
 * value above UINT32_MAX. */
static bool parse_u32(const char *p, const char *end, uint32_t *out)
{
    if (p == end) {
        return false;
    }
    uint32_t v = 0u;
    for (; p != end; p++) {
        if (*p < '0' || *p > '9') {
            return false;
        }
        const uint32_t digit = (uint32_t)(*p - '0');
        if (v > (UINT32_MAX - digit) / 10u) {
            return false;
        }
        v = v * 10u + digit;
    }
    *out = v;
    return true;
}

uint32_t web_json_parse_from(const char *query)
{
    static const char key[] = "from=";
    const size_t key_len = sizeof key - 1u;
    if (query == NULL) {
        return 0u;
    }
    // Walk the '&'-separated parameters; the first "from" decides.
    const char *p = query;
    for (;;) {
        const char *end = strchr(p, '&');
        if (end == NULL) {
            end = p + strlen(p);
        }
        if ((size_t)(end - p) >= key_len && strncmp(p, key, key_len) == 0) {
            uint32_t v = 0u;
            return parse_u32(p + key_len, end, &v) ? v : 0u;
        }
        if (*end == '\0') {
            return 0u;
        }
        p = end + 1;
    }
}
