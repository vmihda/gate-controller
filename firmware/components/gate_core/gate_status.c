#include "gate_status.h"

gate_status_t gate_status_make(const door_snapshot_t *door, const gate_controller_t *c)
{
    return (gate_status_t){
        .state = door->state,
        .busy = gate_controller_busy(c),
        .error = gate_controller_last_error(c),
        .target = gate_controller_target(c),
    };
}

bool gate_status_publish_due(const gate_status_t *published, const gate_status_t *now, bool command_taken)
{
    return command_taken || published->state != now->state || published->busy != now->busy ||
           published->error != now->error || published->target != now->target;
}

const char *gate_state_name(gate_state_t s)
{
    switch (s) {
    case GATE_STATE_UNKNOWN: return "UNKNOWN";
    case GATE_STATE_CLOSED: return "CLOSED";
    case GATE_STATE_OPEN: return "OPEN";
    case GATE_STATE_OPENING: return "OPENING";
    case GATE_STATE_CLOSING: return "CLOSING";
    case GATE_STATE_MOVING: return "MOVING";
    case GATE_STATE_PARTIAL: return "PARTIAL";
    case GATE_STATE_FAULT: return "FAULT";
    }
    return "?";
}

const char *gate_error_name(gate_error_t e)
{
    switch (e) {
    case GATE_ERR_NONE: return "NONE";
    case GATE_ERR_NO_CONFIRM: return "NO_CONFIRM";
    case GATE_ERR_OBSTACLE: return "OBSTACLE";
    case GATE_ERR_WRONG_DIRECTION: return "WRONG_DIRECTION";
    case GATE_ERR_TRAVEL_TIMEOUT: return "TRAVEL_TIMEOUT";
    case GATE_ERR_SENSOR_FAULT: return "SENSOR_FAULT";
    }
    return "?";
}

const char *gate_target_name(gate_target_t t)
{
    switch (t) {
    case GATE_TARGET_NONE: return "NONE";
    case GATE_TARGET_OPEN: return "OPEN";
    case GATE_TARGET_CLOSED: return "CLOSED";
    }
    return "?";
}
