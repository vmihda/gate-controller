/* What Home is shown, from the status the gate task publishes: the table in the "Состояние в Home" section of
 * the spec. The decisions are made here; matter_app only turns them into the SDK values of the selected Matter
 * device type (Closure, Window Covering, Door Lock). Pure C, no heap, no ESP-IDF dependency. */
#ifndef GATE_VIEW_H
#define GATE_VIEW_H

#include <stdbool.h>

#include "gate_controller.h"
#include "gate_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* PARTIAL covers everything between the reeds: the device does not know the real position there. */
typedef enum { GATE_POSITION_UNKNOWN, GATE_POSITION_CLOSED, GATE_POSITION_OPEN, GATE_POSITION_PARTIAL } gate_position_t;
/* UNKNOWN: the door moves, the direction is not known (MOVING). */
typedef enum { GATE_MOTION_NONE, GATE_MOTION_OPENING, GATE_MOTION_CLOSING, GATE_MOTION_UNKNOWN } gate_motion_t;

typedef struct gate_view {
    gate_position_t position;  /* CLOSED and OPEN on their reed only; UNKNOWN in UNKNOWN and FAULT */
    gate_motion_t motion;
    bool fault;                /* the door model is in FAULT */
    bool busy;                 /* a command is running */
    gate_error_t error;        /* the controller's last error */
    gate_target_t target;      /* the running command's target; GATE_TARGET_NONE without one */
} gate_view_t;

/* Nothing known: position UNKNOWN, no motion, no fault, no command, no error. */
void gate_view_init(gate_view_t *v);
/* Replaces the view with the one of `s`; nothing of an earlier status is kept. */
void gate_view_update(gate_view_t *v, const gate_status_t *s);
/* The door moves, with or without a known direction, or a command runs. */
bool gate_view_active(const gate_view_t *v);

/* A target or a position for Home. KEEP: leave the attribute as it is; NULL: write null. */
typedef enum { GATE_GOAL_KEEP, GATE_GOAL_NULL, GATE_GOAL_OPEN, GATE_GOAL_CLOSED } gate_goal_t;
/* Closure target: the command's target, else the direction, else CLOSED or OPEN; KEEP in PARTIAL, in MOVING
 * without a command, in UNKNOWN and in FAULT. Never NULL. */
gate_goal_t gate_view_closure_target(const gate_view_t *v);
/* Window Covering target: as the Closure target, but where that keeps, the target equals the position. Never
 * KEEP. */
gate_goal_t gate_view_wc_target(const gate_view_t *v);
/* Window Covering position: CLOSED (10000) only in CLOSED, OPEN (0) for everything between the reeds and in
 * OPEN, NULL in UNKNOWN and FAULT. Never KEEP. */
gate_goal_t gate_view_wc_position(const gate_view_t *v);

/* Window Covering OperationalStatus. LEAVE: write nothing, the SDK's value from the command's target stays. */
typedef enum { GATE_OP_LEAVE, GATE_OP_STALL, GATE_OP_OPENING, GATE_OP_CLOSING } gate_op_t;
/* The direction; in MOVING by the command's target, without one STALL; a standing door with a command LEAVE,
 * without one STALL. */
gate_op_t gate_view_wc_operation(const gate_view_t *v);

typedef enum { GATE_LOCK_NULL, GATE_LOCK_LOCKED, GATE_LOCK_UNLOCKED } gate_lock_t;
/* Door Lock LockState: LOCKED only in CLOSED, NULL in UNKNOWN and FAULT, UNLOCKED otherwise. */
gate_lock_t gate_view_lock_state(const gate_view_t *v);

typedef enum { GATE_FAILURE_NONE, GATE_FAILURE_OBSTACLE, GATE_FAILURE_POSITION, GATE_FAILURE_SENSORS } gate_failure_t;
/* The kind of the error for Home: OBSTACLE, SENSORS for SENSOR_FAULT, POSITION for every other error. */
gate_failure_t gate_view_failure(const gate_view_t *v);

/* Names for the page, such as "PARTIAL" and "UNKNOWN"; "?" for a value outside the enum. */
const char *gate_view_position_name(gate_position_t p);
const char *gate_view_motion_name(gate_motion_t m);

#ifdef __cplusplus
}
#endif

#endif /* GATE_VIEW_H */
