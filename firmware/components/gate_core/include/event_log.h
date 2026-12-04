/* The event log of the device page: a ring of the last EVENT_LOG_CAPACITY events. Every event gets a growing
 * sequence number, so a reader can ask for "everything from N on". Pure C, no heap, no ESP-IDF dependency.
 * Not thread-safe: the caller serialises add and read. */
#ifndef EVENT_LOG_H
#define EVENT_LOG_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVENT_LOG_CAPACITY 100u

/* The numbers are part of the page's contract: the page keeps the names, so a value never changes. */
typedef enum {
    EVENT_BOOT = 1,
    EVENT_REED_CLOSED = 2,
    EVENT_REED_OPEN = 3,
    EVENT_COMMAND = 4,
    EVENT_PULSE = 5,
    EVENT_COMMAND_END = 6,
    EVENT_FAULT_ENTER = 7,
    EVENT_FAULT_EXIT = 8,
    EVENT_REED_UNSTABLE = 9,
    EVENT_TRAVEL_OVER_SETTING = 10,
    EVENT_WIFI_LOST = 11,
    EVENT_WIFI_BACK = 12,
    EVENT_SETTING_OPEN_S = 13,
    EVENT_SETTING_CLOSE_S = 14,
    EVENT_SETTING_DELAY_S = 15,
    EVENT_SETTINGS_DEFAULTED = 16
} event_kind_t;

typedef struct event_rec {
    uint32_t at_ms;  /* time since the start, wraps */
    uint8_t kind;    /* event_kind_t */
    int32_t data;    /* by kind: an error code, a reset reason, a setting in seconds, a Wi-Fi level */
} event_rec_t;

/* Private to event_log.c; public only so the caller can own the struct without a heap. */
typedef struct event_log {
    event_rec_t recs[EVENT_LOG_CAPACITY];
    uint32_t next;  /* the sequence number of the next event */
    uint32_t head;  /* the slot the next event goes to */
    uint32_t count; /* the events kept, at most EVENT_LOG_CAPACITY */
} event_log_t;

/* An empty log; the first event gets the sequence number 0. */
void event_log_init(event_log_t *l);
/* Appends an event; once the log is full, the oldest one is dropped. */
void event_log_add(event_log_t *l, uint32_t at_ms, event_kind_t kind, int32_t data);
/* Copies up to `max` records from the sequence number `from` on, oldest first: from the oldest kept one if
 * `from` is older, none if `from` is not yet reached. Sets *first and *next (either may be NULL) to the oldest
 * kept and the next sequence number. Returns the number of records copied. */
size_t event_log_read(const event_log_t *l, uint32_t from, event_rec_t *out, size_t max, uint32_t *first,
                      uint32_t *next);

#ifdef __cplusplus
}
#endif

#endif /* EVENT_LOG_H */
