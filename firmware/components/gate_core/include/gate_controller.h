/* Carries out the Home commands through the single SBS input of the LG-800: at most one relay pulse per
 * command, and only while the door stands (settled CLOSED or OPEN, or PARTIAL). See the "Команди" and
 * "Помилки та несправності" sections of the spec. Pure C, no heap, no ESP-IDF dependency. Times are uint32_t
 * milliseconds and may wrap; they are only compared by subtraction. */
#ifndef GATE_CONTROLLER_H
#define GATE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "door_model.h"
#include "gate_settings.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { GATE_CMD_OPEN, GATE_CMD_CLOSE } gate_cmd_t;

typedef enum {
    GATE_ERR_NONE,
    GATE_ERR_NO_CONFIRM,       /* the door did not leave its reed after our pulse, or the pulse never started */
    GATE_ERR_OBSTACLE,         /* CLOSE pulsed from OPEN, and the door came back and settled on "open" */
    GATE_ERR_WRONG_DIRECTION,  /* the door settled on the reed opposite to the target, other than OBSTACLE */
    GATE_ERR_TRAVEL_TIMEOUT,   /* no reed within the travel window after the pulse, no rest within the longest
                                * wait before it, or the longest command ran out */
    GATE_ERR_SENSOR_FAULT      /* the door model is in FAULT; cleared when it leaves FAULT */
} gate_error_t;

typedef enum { GATE_TARGET_NONE, GATE_TARGET_OPEN, GATE_TARGET_CLOSED } gate_target_t;

/* Starts one GATE_PULSE_MS relay pulse. True if the relay accepted it; false if it refused (then nothing
 * was started, and the controller asks again on a later step while the door stands). */
typedef bool (*gate_pulse_fn)(void *ctx);

/* Private to gate_controller.c; public only so the caller can own the struct without a heap. */
typedef enum {
    GATE_PHASE_WAIT,     /* before the pulse: waits for the door to stand, then follows the commands table */
    GATE_PHASE_CONFIRM,  /* pulsed from an end position: waits for the door to leave the reed */
    GATE_PHASE_TRAVEL    /* left the reed, or pulsed from PARTIAL: waits for a settled end position or PARTIAL */
} gate_phase_t;

/* The running command. Its time limits come from the settings at its arrival, except the confirmation
 * time of its pulse, which comes from the settings at the pulse, as in door_model. */
typedef struct gate_command_run {
    gate_cmd_t cmd;
    gate_phase_t phase;
    uint32_t arrival_ms;
    uint32_t start_confirm_ms;  /* longest time to start a refused pulse, from the first refusal */
    uint32_t max_wait_ms;       /* longest wait for the door to stand, from the arrival */
    uint32_t max_command_ms;    /* longest command, from the arrival */
    uint8_t pulses;             /* started by this command, at most GATE_MAX_PULSES */
    bool refused;               /* the relay refused the pulse; refused_ms is the first refusal */
    uint32_t refused_ms;
    uint32_t pulse_ms;          /* start of the pulse */
    uint32_t pulse_confirm_ms;  /* confirmation time of the pulse, from the settings at the pulse */
    gate_state_t pulse_state;   /* the door state at the pulse */
    uint32_t pulse_departures;  /* the door's departure counter at the pulse */
} gate_command_run_t;

typedef struct gate_controller {
    gate_settings_t settings;  /* for the next command */
    gate_pulse_fn pulse;       /* from gate_controller_init */
    void *pulse_ctx;
    bool active;
    gate_command_run_t run;    /* valid while active */
    gate_error_t error;
    bool in_fault;             /* the last snapshot was FAULT */
    /* Kept across commands. */
    bool pulse_recent;         /* the last pulse start is closer than the pulse spacing */
    uint32_t last_pulse_ms;
} gate_controller_t;

/* Default settings. `pulse` starts the relay pulses; it is called only from gate_controller_step. NULL
 * refuses every pulse. */
void gate_controller_init(gate_controller_t *c, uint32_t now_ms, gate_pulse_fn pulse, void *ctx);
/* Applies from the next command; the running command keeps the time limits it arrived with. */
void gate_controller_set_settings(gate_controller_t *c, const gate_settings_t *s);
/* Starts a command and clears the last error; replaces a running one without an error. The same command as
 * the running one changes nothing. */
void gate_controller_command(gate_controller_t *c, gate_cmd_t cmd, uint32_t now_ms);
/* Call every GATE_STEP_MS with the door model's snapshot of this step. Returns true when a pulse started:
 * the caller then gives it to door_model_on_pulse in the same step. */
bool gate_controller_step(gate_controller_t *c, const door_snapshot_t *door, uint32_t now_ms);
bool gate_controller_busy(const gate_controller_t *c);
/* The target of the running command; GATE_TARGET_NONE without one. */
gate_target_t gate_controller_target(const gate_controller_t *c);
/* Result of the last finished command; SENSOR_FAULT from the entry into FAULT to the exit from it. */
gate_error_t gate_controller_last_error(const gate_controller_t *c);

#ifdef __cplusplus
}
#endif

#endif /* GATE_CONTROLLER_H */
