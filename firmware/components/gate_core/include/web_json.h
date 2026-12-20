/* The JSON responses of the device page, built into a caller buffer: /api/status, /api/settings and /api/log,
 * and the parser of the log's "from" query. The keys are the contract with the page and the bench scripts.
 * Pure C, no heap, no ESP-IDF dependency. */
#ifndef WEB_JSON_H
#define WEB_JSON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "event_log.h"
#include "gate_settings.h"
#include "gate_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The largest buffer a response is built into: it lives on the stack of the web server task. */
#define WEB_JSON_BYTES 1024u
/* The most log records in one response. */
#define WEB_LOG_MAX_ITEMS 20u
/* The longest version text kept in a response: the size of an ESP-IDF app description version, minus the NUL. */
#define WEB_VERSION_MAX_CHARS 31u

typedef struct web_reed {
    bool raw;                 /* the raw level: true = reed closed (magnet near) */
    bool known;               /* the filter has an accepted level */
    bool active;              /* the filtered level: true = reed closed; meaningful when known */
    uint16_t glitches_per_min;
} web_reed_t;

typedef struct web_gate {
    gate_status_t status;
    bool settled;             /* the door model's settled end position (door_snapshot_t) */
    web_reed_t closed, open;  /* the "closed" and the "open" reed */
    uint32_t open_travel_ms, close_travel_ms, depart_ms;  /* the last measurements; 0 = none yet */
} web_gate_t;

typedef struct web_device {
    uint32_t uptime_s, boots, min_free_heap, server_stack_free;
    int32_t reset_reason;
    bool has_rssi;
    int8_t rssi_dbm;
    const char *version;      /* any text: it is escaped and cut to WEB_VERSION_MAX_CHARS; NULL = empty */
} web_device_t;

/* The demo build's model controls. */
typedef struct web_demo {
    bool photocell, stop_input;
    uint8_t reed_fault;
} web_demo_t;

/* Each returns the length written (NUL-terminated) or -1 when the response does not fit in cap or an argument
 * is invalid. On -1 the buffer holds the empty string, or is untouched when cap is 0. */
int web_json_status(const web_gate_t *g, const web_device_t *d, const web_demo_t *demo_or_null, char *buf, size_t cap);
int web_json_settings(const gate_settings_t *current, const gate_settings_t *defaults, char *buf, size_t cap);
/* `n` is at most WEB_LOG_MAX_ITEMS; first and next are the log's sequence numbers (event_log_read). */
int web_json_log(const event_rec_t *items, size_t n, uint32_t first, uint32_t next, char *buf, size_t cap);

/* The value of "from" in a query such as "from=5" or "x=1&from=5": plain decimal digits that fit in uint32_t.
 * No query, no "from", garbage or an overflow: 0. */
uint32_t web_json_parse_from(const char *query);

#ifdef __cplusplus
}
#endif

#endif /* WEB_JSON_H */
