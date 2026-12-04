/* The status the gate task publishes, and when it publishes it. Pure C, no heap, no ESP-IDF dependency. */
#ifndef GATE_STATUS_H
#define GATE_STATUS_H

#include <stdbool.h>

#include "door_model.h"
#include "gate_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct gate_status {
    gate_state_t state;    /* the door model's state */
    bool busy;             /* a command is running */
    gate_error_t error;    /* the controller's last error */
    gate_target_t target;  /* the running command's target; GATE_TARGET_NONE without one */
} gate_status_t;

/* The status of this step: the state from the door model's snapshot, the rest from the controller. Call it
 * after gate_controller_step with the same snapshot. */
gate_status_t gate_status_make(const door_snapshot_t *door, const gate_controller_t *c);

/* True when the listener must be called: any field changed, or a command was taken. A command the gate
 * already satisfies ends in the same step with the status unchanged, and Home still waits for an answer:
 * after a Closure MoveTo or a Window Covering target write it shows motion until the endpoint is
 * written again. */
bool gate_status_publish_due(const gate_status_t *published, const gate_status_t *now, bool command_taken);

/* Names for the log and the console, such as "PARTIAL" and "SENSOR_FAULT"; "?" for a value outside the enum. */
const char *gate_state_name(gate_state_t s);
const char *gate_error_name(gate_error_t e);
const char *gate_target_name(gate_target_t t);

#ifdef __cplusplus
}
#endif

#endif /* GATE_STATUS_H */
