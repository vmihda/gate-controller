#include "gate_controller.h"

#include <stddef.h>

#include "gate_config.h"

/* The owner's rule: at most one pulse per Home command (spec, "Команди"). */
_Static_assert(GATE_MAX_PULSES == 1u, "one pulse per command");
_Static_assert(GATE_PULSE_MS < 1500u, "the spec allows at most 1.5 s of relay contact");

#define PULSE_SPACING_MS (GATE_PULSE_SPACING_MS + GATE_PULSE_SPACING_MARGIN_MS)

static uint32_t elapsed(uint32_t now_ms, uint32_t then_ms)
{
    return (uint32_t)(now_ms - then_ms);
}

static void finish(gate_controller_t *c, gate_error_t error)
{
    c->active = false;
    c->error = error;
}

static gate_state_t target_state(gate_cmd_t cmd)
{
    return cmd == GATE_CMD_OPEN ? GATE_STATE_OPEN : GATE_STATE_CLOSED;
}

/* With the reed levels steady: a filter off its edge may hide a departure from the reed. */
static bool settled_end(const door_snapshot_t *door)
{
    return (door->state == GATE_STATE_CLOSED || door->state == GATE_STATE_OPEN) && door->settled &&
           door->reeds_steady;
}

/* FAULT ends any command and shows SENSOR_FAULT until the model leaves it, with or without a command. */
static void track_fault(gate_controller_t *c, const door_snapshot_t *door)
{
    const bool fault = door->state == GATE_STATE_FAULT;
    if (fault && !c->in_fault) {
        finish(c, GATE_ERR_SENSOR_FAULT);
    } else if (!fault && c->in_fault && c->error == GATE_ERR_SENSOR_FAULT) {
        c->error = GATE_ERR_NONE;
    }
    c->in_fault = fault;
}

/* Called every step: the flag is dropped once the spacing has passed, so a long idle time never wraps the
 * subtraction into a false "recent". */
static void expire_spacing(gate_controller_t *c, uint32_t now_ms)
{
    if (c->pulse_recent && elapsed(now_ms, c->last_pulse_ms) >= PULSE_SPACING_MS) {
        c->pulse_recent = false;
    }
}

/* Asks the relay for the one pulse of the command. A refusal starts nothing and is asked again on the next
 * step while the door stands; the first refusal starts the confirmation time for the start. */
static bool try_pulse(gate_controller_t *c, const door_snapshot_t *door, uint32_t now_ms)
{
    gate_command_run_t *run = &c->run;
    /* The pulse moves the command out of GATE_PHASE_WAIT, the only phase that asks, so the budget check
     * cannot fail today; it keeps the rule if the phases change. */
    if (run->pulses >= GATE_MAX_PULSES || c->pulse_recent) {
        return false;
    }
    if (c->pulse == NULL || !c->pulse(c->pulse_ctx)) {
        if (!run->refused) {
            run->refused = true;
            run->refused_ms = now_ms;
        }
        return false;
    }
    run->pulses++;
    run->pulse_ms = now_ms;
    /* The model times the departure from the settings at the pulse; the same time here keeps the two
     * from disagreeing about whose departure it is. */
    run->pulse_confirm_ms = gate_settings_confirm_ms(&c->settings);
    run->pulse_state = door->state;
    run->pulse_departures = door->departures;
    run->phase = door->state == GATE_STATE_PARTIAL ? GATE_PHASE_TRAVEL : GATE_PHASE_CONFIRM;
    c->pulse_recent = true;
    c->last_pulse_ms = now_ms;
    return true;
}

/* Before the pulse: wait while the door may move, then the commands table. */
static bool step_wait(gate_controller_t *c, const door_snapshot_t *door, uint32_t now_ms)
{
    gate_command_run_t *run = &c->run;
    if (run->refused) {
        /* A pulse not started within the confirmation time of its first refusal. */
        if (elapsed(now_ms, run->refused_ms) >= run->start_confirm_ms) {
            finish(c, GATE_ERR_NO_CONFIRM);
            return false;
        }
    } else if (elapsed(now_ms, run->arrival_ms) >= run->max_wait_ms) {
        finish(c, GATE_ERR_TRAVEL_TIMEOUT);
        return false;
    }
    if (!door_snapshot_at_rest(door)) {
        return false;
    }
    if (door->state == target_state(run->cmd)) {
        finish(c, GATE_ERR_NONE);  /* already there: nothing to do */
        return false;
    }
    return try_pulse(c, door, now_ms);
}

/* Pulsed from an end position: the door must leave the reed within the confirmation time. */
static void step_confirm(gate_controller_t *c, const door_snapshot_t *door, uint32_t now_ms)
{
    gate_command_run_t *run = &c->run;
    if (door->departures != run->pulse_departures) {
        run->phase = GATE_PHASE_TRAVEL;
    } else if (elapsed(now_ms, run->pulse_ms) >= run->pulse_confirm_ms) {
        finish(c, GATE_ERR_NO_CONFIRM);
    }
}

/* After the departure, or after a pulse from PARTIAL: a settled end position or the window decides. A reed
 * touched without settling changes nothing. */
static void step_travel(gate_controller_t *c, const door_snapshot_t *door)
{
    const gate_command_run_t *run = &c->run;
    if (door->state == GATE_STATE_PARTIAL) {
        finish(c, GATE_ERR_TRAVEL_TIMEOUT);  /* no reed within the travel window */
    } else if (settled_end(door)) {
        if (door->state == target_state(run->cmd)) {
            finish(c, GATE_ERR_NONE);
        } else if (run->cmd == GATE_CMD_CLOSE && run->pulse_state == GATE_STATE_OPEN) {
            finish(c, GATE_ERR_OBSTACLE);  /* left "open" and came back: the drive reversed */
        } else {
            finish(c, GATE_ERR_WRONG_DIRECTION);
        }
    }
}

void gate_controller_init(gate_controller_t *c, uint32_t now_ms, gate_pulse_fn pulse, void *ctx)
{
    (void)now_ms;  /* every clock starts on its first use */
    *c = (gate_controller_t){.active = false, .pulse = pulse, .pulse_ctx = ctx};
    gate_settings_defaults(&c->settings);
}

void gate_controller_set_settings(gate_controller_t *c, const gate_settings_t *s)
{
    c->settings = *s;
}

void gate_controller_command(gate_controller_t *c, gate_cmd_t cmd, uint32_t now_ms)
{
    if (c->active && c->run.cmd == cmd) {
        return;  /* the same command again: the running one goes on */
    }
    c->active = true;
    c->error = GATE_ERR_NONE;
    c->run = (gate_command_run_t){
        .cmd = cmd,
        .phase = GATE_PHASE_WAIT,
        .arrival_ms = now_ms,
        .start_confirm_ms = gate_settings_confirm_ms(&c->settings),
        .max_wait_ms = gate_settings_max_wait_ms(&c->settings),
        .max_command_ms = gate_settings_max_command_ms(&c->settings),
    };
}

bool gate_controller_step(gate_controller_t *c, const door_snapshot_t *door, uint32_t now_ms)
{
    expire_spacing(c, now_ms);
    track_fault(c, door);
    if (!c->active) {
        return false;
    }
    if (door->state == GATE_STATE_FAULT) {
        finish(c, GATE_ERR_SENSOR_FAULT);  /* a command given in FAULT is refused */
        return false;
    }
    if (elapsed(now_ms, c->run.arrival_ms) >= c->run.max_command_ms) {
        finish(c, GATE_ERR_TRAVEL_TIMEOUT);
        return false;
    }
    switch (c->run.phase) {
    case GATE_PHASE_WAIT:
        return step_wait(c, door, now_ms);
    case GATE_PHASE_CONFIRM:
        step_confirm(c, door, now_ms);  /* a departure is judged from the next step */
        break;
    case GATE_PHASE_TRAVEL:
        step_travel(c, door);
        break;
    }
    return false;
}

bool gate_controller_busy(const gate_controller_t *c)
{
    return c->active;
}

gate_target_t gate_controller_target(const gate_controller_t *c)
{
    if (!c->active) {
        return GATE_TARGET_NONE;
    }
    return c->run.cmd == GATE_CMD_OPEN ? GATE_TARGET_OPEN : GATE_TARGET_CLOSED;
}

gate_error_t gate_controller_last_error(const gate_controller_t *c)
{
    return c->error;
}
