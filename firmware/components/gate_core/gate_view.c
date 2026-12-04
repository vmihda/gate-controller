#include "gate_view.h"

void gate_view_init(gate_view_t *v)
{
    *v = (gate_view_t){
        .position = GATE_POSITION_UNKNOWN,
        .motion = GATE_MOTION_NONE,
        .fault = false,
        .busy = false,
        .error = GATE_ERR_NONE,
        .target = GATE_TARGET_NONE,
    };
}

void gate_view_update(gate_view_t *v, const gate_status_t *s)
{
    gate_view_init(v);
    switch (s->state) {
    case GATE_STATE_UNKNOWN: break;
    case GATE_STATE_CLOSED: v->position = GATE_POSITION_CLOSED; break;
    case GATE_STATE_OPEN: v->position = GATE_POSITION_OPEN; break;
    case GATE_STATE_OPENING:
        v->position = GATE_POSITION_PARTIAL;
        v->motion = GATE_MOTION_OPENING;
        break;
    case GATE_STATE_CLOSING:
        v->position = GATE_POSITION_PARTIAL;
        v->motion = GATE_MOTION_CLOSING;
        break;
    case GATE_STATE_MOVING:
        v->position = GATE_POSITION_PARTIAL;
        v->motion = GATE_MOTION_UNKNOWN;
        break;
    case GATE_STATE_PARTIAL: v->position = GATE_POSITION_PARTIAL; break;
    case GATE_STATE_FAULT: v->fault = true; break;
    }
    v->busy = s->busy;
    v->error = s->error;
    v->target = s->target;
}

bool gate_view_active(const gate_view_t *v)
{
    return v->busy || v->motion != GATE_MOTION_NONE;
}

/* The running command's target, else the known direction; KEEP when neither. */
static gate_goal_t command_or_direction(const gate_view_t *v)
{
    switch (v->target) {
    case GATE_TARGET_OPEN: return GATE_GOAL_OPEN;
    case GATE_TARGET_CLOSED: return GATE_GOAL_CLOSED;
    case GATE_TARGET_NONE: break;
    }
    switch (v->motion) {
    case GATE_MOTION_OPENING: return GATE_GOAL_OPEN;
    case GATE_MOTION_CLOSING: return GATE_GOAL_CLOSED;
    case GATE_MOTION_NONE:
    case GATE_MOTION_UNKNOWN: break;
    }
    return GATE_GOAL_KEEP;
}

gate_goal_t gate_view_closure_target(const gate_view_t *v)
{
    const gate_goal_t goal = command_or_direction(v);
    if (goal != GATE_GOAL_KEEP) {
        return goal;
    }
    switch (v->position) {
    case GATE_POSITION_CLOSED: return GATE_GOAL_CLOSED;
    case GATE_POSITION_OPEN: return GATE_GOAL_OPEN;
    case GATE_POSITION_UNKNOWN:
    case GATE_POSITION_PARTIAL: break;
    }
    return GATE_GOAL_KEEP;
}

gate_goal_t gate_view_wc_target(const gate_view_t *v)
{
    const gate_goal_t goal = command_or_direction(v);
    return goal != GATE_GOAL_KEEP ? goal : gate_view_wc_position(v);
}

gate_goal_t gate_view_wc_position(const gate_view_t *v)
{
    switch (v->position) {
    case GATE_POSITION_CLOSED: return GATE_GOAL_CLOSED;
    case GATE_POSITION_OPEN:
    case GATE_POSITION_PARTIAL: return GATE_GOAL_OPEN;  /* the real percentage is not known */
    case GATE_POSITION_UNKNOWN: break;
    }
    return GATE_GOAL_NULL;
}

gate_op_t gate_view_wc_operation(const gate_view_t *v)
{
    switch (v->motion) {
    case GATE_MOTION_OPENING: return GATE_OP_OPENING;
    case GATE_MOTION_CLOSING: return GATE_OP_CLOSING;
    case GATE_MOTION_UNKNOWN:
        switch (v->target) {
        case GATE_TARGET_OPEN: return GATE_OP_OPENING;
        case GATE_TARGET_CLOSED: return GATE_OP_CLOSING;
        case GATE_TARGET_NONE: break;
        }
        return GATE_OP_STALL;
    case GATE_MOTION_NONE: break;
    }
    return v->target != GATE_TARGET_NONE ? GATE_OP_LEAVE : GATE_OP_STALL;
}

gate_lock_t gate_view_lock_state(const gate_view_t *v)
{
    switch (v->position) {
    case GATE_POSITION_CLOSED: return GATE_LOCK_LOCKED;
    case GATE_POSITION_OPEN:
    case GATE_POSITION_PARTIAL: return GATE_LOCK_UNLOCKED;
    case GATE_POSITION_UNKNOWN: break;
    }
    return GATE_LOCK_NULL;
}

gate_failure_t gate_view_failure(const gate_view_t *v)
{
    switch (v->error) {
    case GATE_ERR_NONE: return GATE_FAILURE_NONE;
    case GATE_ERR_OBSTACLE: return GATE_FAILURE_OBSTACLE;
    case GATE_ERR_SENSOR_FAULT: return GATE_FAILURE_SENSORS;
    case GATE_ERR_NO_CONFIRM:
    case GATE_ERR_WRONG_DIRECTION:
    case GATE_ERR_TRAVEL_TIMEOUT: break;
    }
    return GATE_FAILURE_POSITION;
}

const char *gate_view_position_name(gate_position_t p)
{
    switch (p) {
    case GATE_POSITION_UNKNOWN: return "UNKNOWN";
    case GATE_POSITION_CLOSED: return "CLOSED";
    case GATE_POSITION_OPEN: return "OPEN";
    case GATE_POSITION_PARTIAL: return "PARTIAL";
    }
    return "?";
}

const char *gate_view_motion_name(gate_motion_t m)
{
    switch (m) {
    case GATE_MOTION_NONE: return "NONE";
    case GATE_MOTION_OPENING: return "OPENING";
    case GATE_MOTION_CLOSING: return "CLOSING";
    case GATE_MOTION_UNKNOWN: return "UNKNOWN";
    }
    return "?";
}
