/* Door model: the door state from the two filtered reed switch levels, the device's own pulses, time
 * and settings. See the "Модель воріт" section of the spec. Pure C, no heap, no ESP-IDF; times are
 * uint32_t ms that wrap and are compared only by subtraction. */
#ifndef DOOR_MODEL_H
#define DOOR_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#include "gate_settings.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GATE_STATE_UNKNOWN,  /* no reed levels yet */
    GATE_STATE_CLOSED,   /* "closed" reed only, no pulse of ours waiting for a departure */
    GATE_STATE_OPEN,     /* "open" reed only, no pulse of ours waiting for a departure */
    GATE_STATE_OPENING,  /* our pulse from CLOSED, or a departure from the "closed" reed; window running */
    GATE_STATE_CLOSING,  /* the same from the "open" reed */
    GATE_STATE_MOVING,   /* between the reeds after start, FAULT or our pulse from PARTIAL; or both reeds
                          * closed shorter than DOOR_FAULT_MS */
    GATE_STATE_PARTIAL,  /* between the reeds, the window ran out: the door is taken as standing */
    GATE_STATE_FAULT,    /* both reeds closed for DOOR_FAULT_MS */
} gate_state_t;

typedef struct door_snapshot {
    gate_state_t state;
    bool settled;             /* CLOSED or OPEN held for gate_settings_end_settle_ms */
    bool awaiting_departure;  /* our pulse from an end position, the reed not left yet */
    uint32_t departures;      /* grows at every real opening of an end reed */
    uint32_t window_end_ms;   /* travel window end; valid in OPENING, CLOSING, MOVING. While our pulse
                               * awaits the departure: pulse + confirmation time + W, the latest end */
    uint32_t open_travel_ms, close_travel_ms;  /* last full travel, reed to reed; 0 = none yet */
    uint32_t depart_ms;       /* last time from our pulse to leaving the reed; 0 = none yet */
    uint32_t travels;         /* grows at every reed-to-reed travel; not on a return to the reed it left */
    bool reeds_steady;        /* both reed filters steady with this step's contacts (reed_filter_steady): no level
                               * change under way. Without it the door is not at rest, and a settled end may be
                               * a door that has just left the reed */
} door_snapshot_t;

/* Which reed switches are closed, as one value. */
typedef enum {
    DOOR_REEDS_NONE,
    DOOR_REEDS_CLOSED,
    DOOR_REEDS_OPEN,
    DOOR_REEDS_BOTH,
} door_reeds_t;

typedef struct door_model {
    gate_settings_t settings;  /* applied from the next window or pulse */
    door_snapshot_t out;
    door_reeds_t reeds;        /* the last levels given to door_model_on_reeds */
    door_reeds_t left;         /* the end reed the current travel left; NONE when not a reed-to-reed travel */
    uint32_t left_ms;          /* when it was left */
    uint32_t end_since_ms;     /* CLOSED or OPEN: start of the settle time */
    uint32_t window_start_ms;  /* OPENING, CLOSING, MOVING: start of the travel window */
    uint32_t window_ms;        /* its length, from the settings at its start */
    door_reeds_t pulse_from;   /* awaiting a departure: the end reed our pulse was given on */
    uint32_t pulse_ms;         /* awaiting a departure: start of our pulse */
    uint32_t confirm_ms;       /* its confirmation time, from the settings at the pulse */
    uint32_t both_since_ms;    /* both reeds closed since; valid while reeds == DOOR_REEDS_BOTH */
    uint32_t closed_open_ms;   /* the "closed" reed open since; valid while it is open */
    uint32_t open_open_ms;     /* the "open" reed open since; valid while it is open */
} door_model_t;

void door_model_init(door_model_t *m, const gate_settings_t *s, uint32_t now_ms);
/* Call every step once both reed filters know their level; UNKNOWN until the first call. steady: both filters
 * are steady with this step's contact readings (reed_filter_steady), copied to the snapshot as reeds_steady. */
void door_model_on_reeds(door_model_t *m, bool closed_active, bool open_active, bool steady, uint32_t now_ms);
/* A pulse relay_out accepted. From CLOSED or OPEN: OPENING or CLOSING, awaiting the departure for the
 * confirmation time. Between the reeds: MOVING with a window from the pulse. Ignored in UNKNOWN, FAULT
 * and while both reeds are closed. A short both-closed reading keeps the wait for the departure: back on
 * the reed of the pulse it is OPENING or CLOSING again, and that reed opening is the departure. */
void door_model_on_pulse(door_model_t *m, uint32_t now_ms);
/* Applies from the next motion; a running window or confirmation time keeps its length. */
void door_model_set_settings(door_model_t *m, const gate_settings_t *s);
/* Runs the time limits: settle, confirmation, travel window, fault entry and exit. */
void door_model_tick(door_model_t *m, uint32_t now_ms);
door_snapshot_t door_model_snapshot(const door_model_t *m);
/* Settled CLOSED or OPEN, or PARTIAL, with the reed levels steady: the only states a pulse may be given in. */
bool door_snapshot_at_rest(const door_snapshot_t *s);

#ifdef __cplusplus
}
#endif

#endif /* DOOR_MODEL_H */
