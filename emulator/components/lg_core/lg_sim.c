/* Model of the Alutech LG-800 drive. See lg_sim.h for the manual facts and the variants. */
#include "lg_sim.h"

#define PERMILLE_UM (LG_SIM_TRAVEL_UM / 1000)
#define SOFT_COST_FACTOR 2u /* the soft stop runs at half speed: each millionth costs twice as much */
#define OVER_LIMIT_MS 1500u /* the relay contact must never stay closed longer (spec, relay protection) */

void lg_sim_default_config(lg_sim_config_t *cfg)
{
    const lg_sim_config_t defaults = {
        .open_ms = 30000u,
        .close_ms = 36000u,          /* closing about 20 % slower (manual p. 30) */
        .delay_ms = 10000u,          /* top of P8-f2 0..10 s, the spec's default D */
        .autoclose_ms = 0u,          /* P4 off by default (manual p. 30) */
        .reverse_pause_ms = 1000u,   /* assumption until the site check video, item 6 */
        .closed_zone_permille = 20u, /* assumption: the reed switches only in the last centimetres */
        .open_zone_permille = 20u,   /* assumption, as above */
        .soft_stop_permille = 50u,   /* assumption */
        .delay_pulse = LG_DELAY_PULSE_STOPS,
        .pause_pulse = LG_PAUSE_PULSE_CLOSES,
        .power_up = LG_POWER_UP_OPENS,
        .homing = LG_HOMING_SAME,
        .after_open_stop = LG_AFTER_OPEN_STOP_CLOSES, /* the manual's SBS sequence */
        .photocell_start = LG_PHOTOCELL_START_REFUSED,
        .delay_before_reverse = false,
    };
    *cfg = defaults;
}

static void enter(lg_sim_t *s, lg_phase_t phase)
{
    s->phase = phase;
    s->phase_start_ms = s->now_ms;
}

/* Stand still; the next SBS step goes next_opens. */
static void stand(lg_sim_t *s, bool next_opens)
{
    enter(s, LG_PHASE_IDLE);
    s->next_opens = next_opens;
}

/* A pulse or S stops the travel under way or pending: the STOP step, the next step goes the other way. */
static void stop_step(lg_sim_t *s)
{
    stand(s, !s->opening);
}

static void begin_delay(lg_sim_t *s, bool opening)
{
    s->opening = opening;
    enter(s, LG_PHASE_DELAY);
}

/* Obstacle or photocell while closing: stop, pause, then open fully. */
static void reverse(lg_sim_t *s)
{
    s->opening = true;
    enter(s, LG_PHASE_REVERSE_PAUSE);
}

/* --- Motor: position in millionths of the travel, speed from a progress budget without drift. ---
 * The budget gains (LG_SIM_TRAVEL_UM + soft) per ms; a millionth costs travel_ms at cruise speed and
 * twice that in the soft stop, so a full end-to-end travel costs travel_ms * (LG_SIM_TRAVEL_UM + soft)
 * and takes exactly travel_ms. */

static int32_t soft_um(const lg_sim_t *s)
{
    const int32_t permille = s->cfg.soft_stop_permille > 1000u ? 1000 : (int32_t)s->cfg.soft_stop_permille;
    return permille * PERMILLE_UM;
}

static int32_t distance_left_um(const lg_sim_t *s)
{
    const int32_t d = s->opening ? s->target_um - s->pos_um : s->pos_um - s->target_um;
    return d > 0 ? d : 0;
}

static uint64_t budget_per_ms(const lg_sim_t *s)
{
    return (uint64_t)LG_SIM_TRAVEL_UM + (uint64_t)soft_um(s);
}

static uint64_t cruise_cost(const lg_sim_t *s)
{
    return s->travel_ms > 0u ? s->travel_ms : 1u;
}

/* The soft stop is the last soft_um before the target, wherever the travel started. */
static uint64_t cost_left(const lg_sim_t *s)
{
    const int32_t d = distance_left_um(s);
    const int32_t soft = d < soft_um(s) ? d : soft_um(s);
    return (uint64_t)(d - soft) * cruise_cost(s) + (uint64_t)soft * SOFT_COST_FACTOR * cruise_cost(s);
}

/* Moves up to max_um at cost each, paid from the budget; returns the millionths moved. */
static int32_t spend(lg_sim_t *s, int32_t max_um, uint64_t cost)
{
    uint64_t n = s->budget / cost;
    if (n > (uint64_t)max_um) {
        n = (uint64_t)max_um;
    }
    s->budget -= n * cost;
    s->pos_um += s->opening ? (int32_t)n : -(int32_t)n;
    return (int32_t)n;
}

/* Runs the motor for ms; the caller has checked that the target is not reached by then. */
static void run_motor(lg_sim_t *s, uint32_t ms)
{
    s->budget += (uint64_t)ms * budget_per_ms(s);
    const int32_t d = distance_left_um(s);
    const int32_t cruise = d > soft_um(s) ? d - soft_um(s) : 0;
    if (spend(s, cruise, cruise_cost(s)) == cruise) {
        (void)spend(s, distance_left_um(s), SOFT_COST_FACTOR * cruise_cost(s));
    }
}

/* Ms until the motor reaches the target, rounded up; UINT32_MAX if further than that. */
static uint32_t ms_to_target(const lg_sim_t *s)
{
    const uint64_t cost = cost_left(s);
    if (cost <= s->budget) {
        return 0u;
    }
    const uint64_t per_ms = budget_per_ms(s);
    const uint64_t ms = (cost - s->budget + per_ms - 1u) / per_ms;
    return ms > UINT32_MAX ? UINT32_MAX : (uint32_t)ms;
}

static void start_motor(lg_sim_t *s)
{
    s->blind_start = false;
    if (!s->opening && s->photocell_blocked) {
        if (s->cfg.photocell_start == LG_PHOTOCELL_START_REFUSED) {
            stand(s, false);
            return;
        }
        s->blind_start = true;
    }
    s->homing_travel = s->homing_pending;
    s->homing_pending = false;
    s->travel_ms = s->opening ? s->cfg.open_ms : s->cfg.close_ms;
    s->target_um = s->opening ? LG_SIM_TRAVEL_UM : 0;
    if (s->homing_travel && s->cfg.homing == LG_HOMING_SLOW) {
        s->travel_ms *= LG_HOMING_SLOW_FACTOR;
    } else if (s->homing_travel && s->cfg.homing == LG_HOMING_SHIFTED) {
        const int32_t zone = s->opening ? (int32_t)s->cfg.open_zone_permille : (int32_t)s->cfg.closed_zone_permille;
        const int32_t shift_um = 2 * zone * PERMILLE_UM;
        s->target_um = s->opening ? LG_SIM_TRAVEL_UM - shift_um : shift_um;
    }
    /* A stop point behind the leaf (a shifted one, the leaf already past it) is never reached by moving
     * backwards: the travel ends where the leaf stands. */
    if (s->opening ? s->target_um < s->pos_um : s->target_um > s->pos_um) {
        s->target_um = s->pos_um;
    }
    s->budget = 0u;
    enter(s, LG_PHASE_MOVING);
}

/* The drive counts its revolutions to the stop point: a stand at the end, auto-close after opening. */
static void arrive(lg_sim_t *s)
{
    s->pos_um = s->target_um;
    s->homing_travel = false;
    stand(s, !s->opening);
    if (s->opening && s->cfg.autoclose_ms > 0u) {
        enter(s, LG_PHASE_AUTOCLOSE_PAUSE);
    }
}

/* A timed phase of dur_ms: if it ends by now_ms, moves the clock to its end and returns true;
 * otherwise moves the clock to now_ms. */
static bool phase_ends(lg_sim_t *s, uint32_t dur_ms, uint32_t now_ms)
{
    const uint32_t elapsed = s->now_ms - s->phase_start_ms;
    const uint32_t left = elapsed >= dur_ms ? 0u : dur_ms - elapsed;
    if (left > now_ms - s->now_ms) {
        s->now_ms = now_ms;
        return false;
    }
    s->now_ms += left;
    return true;
}

/* The motor up to now_ms: arrival, the blind-start reaction, or progress. True if the phase changed. */
static bool advance_motor(lg_sim_t *s, uint32_t now_ms)
{
    const uint32_t available = now_ms - s->now_ms;
    uint32_t limit = available;
    bool blind_due = false;
    if (s->blind_start) {
        const uint32_t elapsed = s->now_ms - s->phase_start_ms;
        const uint32_t left = elapsed >= LG_BLIND_START_MS ? 0u : LG_BLIND_START_MS - elapsed;
        if (left <= available) {
            limit = left;
            blind_due = true;
        }
    }
    const uint32_t to_target = ms_to_target(s);
    if (to_target <= limit) {
        s->now_ms += to_target;
        arrive(s);
        return true;
    }
    run_motor(s, limit);
    s->now_ms += limit;
    if (!blind_due) {
        return false;
    }
    s->blind_start = false;
    if (s->photocell_blocked) {
        reverse(s);
    }
    return true;
}

/* Brings the model up to now_ms, phase by phase, each change at its own time. */
static void advance(lg_sim_t *s, uint32_t now_ms)
{
    bool changed = true;
    while (changed) {
        changed = false;
        switch (s->phase) {
        case LG_PHASE_DELAY:
            if (phase_ends(s, s->cfg.delay_ms, now_ms)) {
                start_motor(s);
                changed = true;
            }
            break;
        case LG_PHASE_REVERSE_PAUSE:
            if (phase_ends(s, s->cfg.reverse_pause_ms, now_ms)) {
                if (s->cfg.delay_before_reverse) {
                    begin_delay(s, true);
                } else {
                    start_motor(s);
                }
                changed = true;
            }
            break;
        case LG_PHASE_AUTOCLOSE_PAUSE:
            if (phase_ends(s, s->cfg.autoclose_ms, now_ms)) {
                begin_delay(s, false);
                changed = true;
            }
            break;
        case LG_PHASE_MOVING:
            changed = advance_motor(s, now_ms);
            break;
        case LG_PHASE_OFF:
        case LG_PHASE_IDLE:
        default:
            s->now_ms = now_ms;
            break;
        }
    }
}

/* After an event at the model's own time: zero-length phases (no delay, no pause) end at once. */
static void settle(lg_sim_t *s)
{
    advance(s, s->now_ms);
}

void lg_sim_init(lg_sim_t *s, const lg_sim_config_t *cfg, int32_t position_permille, uint32_t now_ms)
{
    const lg_sim_t fresh = {0};
    *s = fresh;
    s->cfg = *cfg;
    const int32_t p = position_permille < 0 ? 0 : (position_permille > 1000 ? 1000 : position_permille);
    s->pos_um = p * PERMILLE_UM;
    s->now_ms = now_ms;
    s->reed_fault = LG_REED_OK;
    if (p == 0) {
        s->next_opens = true;
    } else if (p == 1000) {
        s->next_opens = false;
    } else {
        s->next_opens = cfg->power_up == LG_POWER_UP_OPENS;
    }
    enter(s, LG_PHASE_IDLE);
}

static void note_closure_length(lg_sim_t *s)
{
    const uint32_t len = s->now_ms - s->sbs_since_ms;
    if (len > s->oracle.longest_closure_ms) {
        s->oracle.longest_closure_ms = len;
    }
    if (len > OVER_LIMIT_MS) {
        s->oracle.closure_over_1500_seen = true;
    }
}

/* One SBS step, taken on the closing edge. */
static void sbs_step(lg_sim_t *s)
{
    switch (s->phase) {
    case LG_PHASE_IDLE:
        begin_delay(s, s->next_opens);
        break;
    case LG_PHASE_DELAY:
    case LG_PHASE_REVERSE_PAUSE:
        if (s->cfg.delay_pulse == LG_DELAY_PULSE_STOPS) {
            stop_step(s);
        } else if (s->cfg.delay_pulse == LG_DELAY_PULSE_NEXT_STEP) {
            begin_delay(s, !s->opening);
        }
        break;
    case LG_PHASE_MOVING:
        stop_step(s);
        break;
    case LG_PHASE_AUTOCLOSE_PAUSE:
        if (s->cfg.pause_pulse == LG_PAUSE_PULSE_CLOSES) {
            begin_delay(s, false);
        } else if (s->cfg.pause_pulse == LG_PAUSE_PULSE_RESTARTS_PAUSE) {
            enter(s, LG_PHASE_AUTOCLOSE_PAUSE);
        } else {
            stand(s, false);
        }
        break;
    case LG_PHASE_OFF:
    default:
        break;
    }
}

void lg_sim_set_sbs(lg_sim_t *s, bool closed, uint32_t now_ms)
{
    advance(s, now_ms);
    if (closed == s->sbs_closed) {
        return;
    }
    s->sbs_closed = closed;
    if (!closed) {
        note_closure_length(s);
        s->oracle.last_closure_ms = s->now_ms - s->sbs_since_ms;
        return;
    }
    s->sbs_since_ms = s->now_ms;
    s->oracle.closures++;
    if (lg_sim_moving(s)) {
        s->oracle.pulses_while_moving++;
    }
    if (!s->stop_active) {
        sbs_step(s);
        settle(s);
    }
}

void lg_sim_obstacle(lg_sim_t *s, uint32_t now_ms)
{
    advance(s, now_ms);
    if (s->phase != LG_PHASE_MOVING) {
        return;
    }
    if (s->opening) {
        stand(s, s->cfg.after_open_stop == LG_AFTER_OPEN_STOP_OPENS);
    } else {
        reverse(s);
        settle(s);
    }
}

void lg_sim_set_photocell(lg_sim_t *s, bool blocked, uint32_t now_ms)
{
    advance(s, now_ms);
    const bool newly_blocked = blocked && !s->photocell_blocked;
    s->photocell_blocked = blocked;
    if (newly_blocked && s->phase == LG_PHASE_MOVING && !s->opening) {
        reverse(s);
        settle(s);
    }
}

void lg_sim_set_stop_input(lg_sim_t *s, bool active, uint32_t now_ms)
{
    advance(s, now_ms);
    s->stop_active = active;
    if (!active) {
        return;
    }
    switch (s->phase) {
    case LG_PHASE_DELAY:
    case LG_PHASE_MOVING:
    case LG_PHASE_REVERSE_PAUSE:
        stop_step(s);
        break;
    case LG_PHASE_AUTOCLOSE_PAUSE:
        stand(s, false);
        break;
    case LG_PHASE_OFF:
    case LG_PHASE_IDLE:
    default:
        break;
    }
}

void lg_sim_set_power(lg_sim_t *s, bool on, uint32_t now_ms)
{
    advance(s, now_ms);
    if (on == (s->phase != LG_PHASE_OFF)) {
        return;
    }
    if (!on) {
        s->blind_start = false;
        s->homing_travel = false;
        enter(s, LG_PHASE_OFF);
        return;
    }
    s->homing_pending = true;
    stand(s, s->cfg.power_up == LG_POWER_UP_OPENS);
}

void lg_sim_set_reed_fault(lg_sim_t *s, lg_reed_fault_t fault)
{
    s->reed_fault = fault;
}

void lg_sim_tick(lg_sim_t *s, uint32_t now_ms)
{
    advance(s, now_ms);
    if (s->sbs_closed) {
        note_closure_length(s);
    }
}

bool lg_sim_reed_closed(const lg_sim_t *s)
{
    switch (s->reed_fault) {
    case LG_REED_BOTH_CLOSED:
    case LG_REED_CLOSED_STUCK:
        return true;
    case LG_REED_CLOSED_CUT:
        return false;
    case LG_REED_OK:
    case LG_REED_OPEN_CUT:
    default:
        return s->pos_um <= (int32_t)s->cfg.closed_zone_permille * PERMILLE_UM;
    }
}

bool lg_sim_reed_open(const lg_sim_t *s)
{
    switch (s->reed_fault) {
    case LG_REED_BOTH_CLOSED:
        return true;
    case LG_REED_OPEN_CUT:
        return false;
    case LG_REED_OK:
    case LG_REED_CLOSED_STUCK:
    case LG_REED_CLOSED_CUT:
    default:
        return s->pos_um >= LG_SIM_TRAVEL_UM - (int32_t)s->cfg.open_zone_permille * PERMILLE_UM;
    }
}

int32_t lg_sim_position_permille(const lg_sim_t *s)
{
    return (s->pos_um + PERMILLE_UM / 2) / PERMILLE_UM;
}

bool lg_sim_moving(const lg_sim_t *s)
{
    return s->phase == LG_PHASE_DELAY || s->phase == LG_PHASE_MOVING || s->phase == LG_PHASE_REVERSE_PAUSE;
}

lg_sim_oracle_t lg_sim_oracle(const lg_sim_t *s)
{
    return s->oracle;
}
