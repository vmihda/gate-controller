/* Drives OPEN and CLOSE through the single Step-by-step input of the Nice controller
 * ("open - stop - close - stop" mode) and checks every pulse against the gate state decoded from FLASH.
 * Pure C, no heap, no ESP-IDF dependency. Times are uint32_t milliseconds and may wrap; they are only
 * compared by subtraction. */
#ifndef GATE_CONTROLLER_H
#define GATE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "flash_decoder.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { GATE_CMD_OPEN, GATE_CMD_CLOSE } gate_cmd_t;

typedef enum {
    GATE_ERR_NONE,
    GATE_ERR_UNKNOWN_STATE,     /* the state was not recognized in time */
    GATE_ERR_NO_CONFIRM,        /* the expected reaction to a pulse did not come */
    GATE_ERR_WRONG_DIRECTION,   /* OPEN made the gate close; it was stopped once */
    GATE_ERR_OBSTACLE,          /* CLOSE saw an opening it did not ask for: Nice safety reversal */
    GATE_ERR_UNEXPECTED_STOP,   /* the gate stopped short of the target without our pulse */
    GATE_ERR_TRAVEL_TIMEOUT     /* the motion lasted longer than GATE_MAX_TRAVEL_MS */
} gate_error_t;

/* Private to gate_controller.c; public only so the caller can own the struct without a heap. */
typedef enum {
    GATE_PHASE_START,   /* the first recognized state picks the plan */
    GATE_PHASE_PULSE,   /* a pulse is due once the gap allows and the gate is still in pulse_from */
    GATE_PHASE_AWAIT,   /* waiting for the reaction to the last pulse */
    GATE_PHASE_TRAVEL   /* moving toward the target, no more pulses */
} gate_phase_t;

typedef enum {
    GATE_KIND_OPEN_GO,        /* from CLOSED or a stopped gate: expect OPENING */
    GATE_KIND_OPEN_STOP,      /* stop a closing gate: expect NOT_CLOSED, then GATE_KIND_OPEN_GO */
    GATE_KIND_CLOSE_GO,       /* from NOT_CLOSED: expect CLOSING */
    GATE_KIND_CLOSE_REVERSE,  /* stopped after closing, the pulse opens: expect OPENING, then GATE_KIND_CLOSE_STOP */
    GATE_KIND_CLOSE_STOP,     /* stop an opening gate: expect NOT_CLOSED, then GATE_KIND_CLOSE_GO */
    GATE_KIND_WRONG_STOP      /* OPEN saw closing: stop it and fail */
} gate_pulse_kind_t;

typedef struct gate_controller {
    bool active;
    gate_cmd_t cmd;
    gate_phase_t phase;
    gate_pulse_kind_t pulse_kind;
    gate_state_t pulse_from;  /* state required to fire the pending pulse */
    uint8_t pulses;           /* used by the active command */
    uint32_t phase_ms;
    gate_error_t error;
    /* Kept across commands. */
    bool pulse_recent;        /* the last pulse is closer than GATE_PULSE_MS + GATE_PULSE_GAP_MS */
    uint32_t pulse_ms;        /* start of the last pulse */
    bool stale;               /* the decoder still shows the state we pulsed from */
    gate_state_t stale_state;
    bool unknown_timing;      /* UNKNOWN is being timed from unknown_since_ms */
    uint32_t unknown_since_ms;
} gate_controller_t;

void gate_controller_init(gate_controller_t *c, uint32_t now_ms);
/* Starts a command; replaces an active one. The pulse gap from the previous pulse is still kept. */
void gate_controller_command(gate_controller_t *c, gate_cmd_t cmd, uint32_t now_ms);
/* Call every 10 ms with the decoder's current state. True means: start one GATE_PULSE_MS pulse now. */
bool gate_controller_step(gate_controller_t *c, gate_state_t state, gate_motion_t last_motion, uint32_t now_ms);
bool gate_controller_busy(const gate_controller_t *c);
/* Result of the last finished command; cleared when a new command starts. */
gate_error_t gate_controller_last_error(const gate_controller_t *c);

#ifdef __cplusplus
}
#endif

#endif /* GATE_CONTROLLER_H */
