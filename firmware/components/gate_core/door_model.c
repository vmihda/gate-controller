#include "door_model.h"

#include "door_timing.h"

/* Longest time on an end reed the model keeps; door_model_tick runs far more often than every 2^32 - this. */
#define END_HELD_MAX_MS 0x40000000u

_Static_assert(DOOR_END_SETTLE_MS + GATE_DELAY_MAX_S * 1000u + DOOR_REVERSE_MARGIN_MS < END_HELD_MAX_MS,
               "the longest settle time fits below the held time");

static uint32_t elapsed(uint32_t now_ms, uint32_t since_ms)
{
    return now_ms - since_ms;
}

static door_reeds_t reeds_of(bool closed_active, bool open_active)
{
    if (closed_active && open_active) {
        return DOOR_REEDS_BOTH;
    }
    if (closed_active) {
        return DOOR_REEDS_CLOSED;
    }
    return open_active ? DOOR_REEDS_OPEN : DOOR_REEDS_NONE;
}

static bool closed_reed_active(door_reeds_t reeds)
{
    return reeds == DOOR_REEDS_CLOSED || reeds == DOOR_REEDS_BOTH;
}

static bool open_reed_active(door_reeds_t reeds)
{
    return reeds == DOOR_REEDS_OPEN || reeds == DOOR_REEDS_BOTH;
}

static bool is_end(door_reeds_t reeds)
{
    return reeds == DOOR_REEDS_CLOSED || reeds == DOOR_REEDS_OPEN;
}

static void start_window(door_model_t *m, gate_state_t state, uint32_t now_ms)
{
    m->out.state = state;
    m->window_start_ms = now_ms;
    m->window_ms = gate_settings_window_ms(&m->settings);
    m->out.window_end_ms = now_ms + m->window_ms;
}

/* CLOSED or OPEN, the settle time counted from now. */
static void enter_end(door_model_t *m, door_reeds_t end, uint32_t now_ms)
{
    m->out.state = end == DOOR_REEDS_CLOSED ? GATE_STATE_CLOSED : GATE_STATE_OPEN;
    m->out.settled = false;
    m->end_since_ms = now_ms;
}

/* Both reeds closed: MOVING until the fault time. A pulse awaiting its departure keeps waiting, with
 * its window end; otherwise the window starts now. */
static void enter_both(door_model_t *m, uint32_t now_ms)
{
    m->out.settled = false;
    m->left = DOOR_REEDS_NONE;
    m->both_since_ms = now_ms;
    if (m->out.awaiting_departure) {
        m->out.state = GATE_STATE_MOVING;
    } else {
        start_window(m, GATE_STATE_MOVING, now_ms);
    }
}

/* The state by the levels alone, with no travel behind it: the first levels, and leaving both reeds or
 * FAULT. Between the reeds the door may be moving, so MOVING with a window from now. */
static void enter_by_levels(door_model_t *m, uint32_t now_ms)
{
    m->out.awaiting_departure = false;
    m->out.settled = false;
    m->left = DOOR_REEDS_NONE;
    if (is_end(m->reeds)) {
        enter_end(m, m->reeds, now_ms);
    } else if (m->reeds == DOOR_REEDS_BOTH) {
        enter_both(m, now_ms);
    } else {
        start_window(m, GATE_STATE_MOVING, now_ms);
    }
}

static void depart(door_model_t *m, door_reeds_t from, uint32_t now_ms)
{
    m->out.departures++;
    if (m->out.awaiting_departure) {
        m->out.depart_ms = elapsed(now_ms, m->pulse_ms);
        m->out.awaiting_departure = false;
    }
    m->out.settled = false;
    m->left = from;
    m->left_ms = now_ms;
    start_window(m, from == DOOR_REEDS_CLOSED ? GATE_STATE_OPENING : GATE_STATE_CLOSING, now_ms);
}

/* Arrival on an end reed. A return to the reed the door left is an arrival too, but not a travel. */
static void arrive(door_model_t *m, door_reeds_t end, uint32_t now_ms)
{
    if (is_end(m->left) && m->left != end) {
        const uint32_t travel_ms = elapsed(now_ms, m->left_ms);
        if (end == DOOR_REEDS_OPEN) {
            m->out.open_travel_ms = travel_ms;
        } else {
            m->out.close_travel_ms = travel_ms;
        }
        m->out.travels++;
    }
    m->left = DOOR_REEDS_NONE;
    enter_end(m, end, now_ms);
}

/* Both reeds closed for less than DOOR_FAULT_MS while our pulse awaits its departure. Past the
 * confirmation time the reed was held too long for the pulse: by the levels. Still on the reed of the
 * pulse: the wait goes on, and the settle time counts from now. That reed open: the departure, then the
 * state by the levels. */
static void leave_both_awaiting(door_model_t *m, uint32_t now_ms)
{
    if (elapsed(now_ms, m->pulse_ms) >= m->confirm_ms) {
        enter_by_levels(m, now_ms);
        return;
    }
    if (m->reeds == m->pulse_from) {
        m->out.state = m->pulse_from == DOOR_REEDS_CLOSED ? GATE_STATE_OPENING : GATE_STATE_CLOSING;
        m->end_since_ms = now_ms;
        return;
    }
    depart(m, m->pulse_from, now_ms);
    if (is_end(m->reeds)) {
        /* On the opposite reed at once: by the levels, not a measured travel. */
        m->left = DOOR_REEDS_NONE;
        enter_end(m, m->reeds, now_ms);
    }
}

/* FAULT ends when at least one reed has stayed open for DOOR_FAULT_MS. */
static bool fault_cleared(const door_model_t *m, uint32_t now_ms)
{
    return (!closed_reed_active(m->reeds) && elapsed(now_ms, m->closed_open_ms) >= DOOR_FAULT_MS) ||
           (!open_reed_active(m->reeds) && elapsed(now_ms, m->open_open_ms) >= DOOR_FAULT_MS);
}

/* CLOSED or OPEN held long enough to be standing, with the settings in force: a stop inside an end reed zone
 * (just before the floor, or just after a closing from "open" started) may still reverse after the drive's
 * pause and maybe D (gate_settings_end_settle_ms). */
static bool end_settled(door_model_t *m, uint32_t now_ms)
{
    /* The time on the reed is counted by subtraction and would wrap to 0 after 2^32 ms. Held at END_HELD_MAX_MS,
     * far above any settle time, it stays above it whatever the settings become. */
    if (elapsed(now_ms, m->end_since_ms) > END_HELD_MAX_MS) {
        m->end_since_ms = now_ms - END_HELD_MAX_MS;
    }
    return elapsed(now_ms, m->end_since_ms) >= gate_settings_end_settle_ms(&m->settings);
}

/* OPENING, CLOSING, MOVING: the fault time, the confirmation time of our pulse, or the travel window. */
static void run_motion_limits(door_model_t *m, uint32_t now_ms)
{
    if (m->reeds == DOOR_REEDS_BOTH) {
        if (elapsed(now_ms, m->both_since_ms) >= DOOR_FAULT_MS) {
            m->out.state = GATE_STATE_FAULT;
            m->out.awaiting_departure = false;
        }
    } else if (m->out.awaiting_departure) {
        if (elapsed(now_ms, m->pulse_ms) >= m->confirm_ms) {
            /* The reed was held all along, but the drive may still stand in its reversal pause or repeated delay
             * with the leaf in the reed zone: the settle time starts again now. */
            m->out.awaiting_departure = false;
            enter_end(m, m->reeds, now_ms);
        }
    } else if (elapsed(now_ms, m->window_start_ms) >= m->window_ms) {
        m->out.state = GATE_STATE_PARTIAL;
        m->left = DOOR_REEDS_NONE;
    }
}

static void run_limits(door_model_t *m, uint32_t now_ms)
{
    switch (m->out.state) {
    case GATE_STATE_CLOSED:
    case GATE_STATE_OPEN:
        m->out.settled = end_settled(m, now_ms);
        break;
    case GATE_STATE_OPENING:
    case GATE_STATE_CLOSING:
    case GATE_STATE_MOVING:
        run_motion_limits(m, now_ms);
        break;
    case GATE_STATE_FAULT:
        if (fault_cleared(m, now_ms)) {
            enter_by_levels(m, now_ms);
        }
        break;
    case GATE_STATE_UNKNOWN:
    case GATE_STATE_PARTIAL:
        break;
    }
}

void door_model_init(door_model_t *m, const gate_settings_t *s, uint32_t now_ms)
{
    const door_model_t fresh = {.settings = *s, .out = {.state = GATE_STATE_UNKNOWN}};
    *m = fresh;
    (void)now_ms; /* nothing is timed before the first levels */
}

void door_model_on_reeds(door_model_t *m, bool closed_active, bool open_active, bool steady, uint32_t now_ms)
{
    m->out.reeds_steady = steady;
    const door_reeds_t was = m->reeds;
    const bool first = m->out.state == GATE_STATE_UNKNOWN;
    m->reeds = reeds_of(closed_active, open_active);
    if (!closed_active && (first || closed_reed_active(was))) {
        m->closed_open_ms = now_ms;
    }
    if (!open_active && (first || open_reed_active(was))) {
        m->open_open_ms = now_ms;
    }

    if (first) {
        enter_by_levels(m, now_ms);
    } else if (m->out.state != GATE_STATE_FAULT && m->reeds != was) {
        if (m->reeds == DOOR_REEDS_BOTH) {
            enter_both(m, now_ms);
        } else if (was == DOOR_REEDS_BOTH && m->out.awaiting_departure) {
            leave_both_awaiting(m, now_ms);
        } else if (was == DOOR_REEDS_BOTH) {
            /* Leaving both reeds before the fault time: by the levels, the settle time from now. */
            enter_by_levels(m, now_ms);
        } else {
            if (is_end(was)) {
                depart(m, was, now_ms);
            }
            if (is_end(m->reeds)) {
                arrive(m, m->reeds, now_ms);
            }
        }
    }
    run_limits(m, now_ms);
}

void door_model_on_pulse(door_model_t *m, uint32_t now_ms)
{
    const gate_state_t state = m->out.state;
    if (state == GATE_STATE_UNKNOWN || state == GATE_STATE_FAULT || m->reeds == DOOR_REEDS_BOTH) {
        return;
    }
    if (is_end(m->reeds)) {
        /* On an end reed: CLOSED, OPEN, or already awaiting the departure, when the latest pulse restarts
         * the confirmation time. */
        m->out.state = m->reeds == DOOR_REEDS_CLOSED ? GATE_STATE_OPENING : GATE_STATE_CLOSING;
        m->out.settled = false;
        m->out.awaiting_departure = true;
        m->pulse_from = m->reeds;
        m->pulse_ms = now_ms;
        m->confirm_ms = gate_settings_confirm_ms(&m->settings);
        m->out.window_end_ms = now_ms + m->confirm_ms + gate_settings_window_ms(&m->settings);
        return;
    }
    /* Between the reeds a pulse may start, stop or turn the door: the direction is unknown. */
    m->left = DOOR_REEDS_NONE;
    start_window(m, GATE_STATE_MOVING, now_ms);
}

void door_model_set_settings(door_model_t *m, const gate_settings_t *s)
{
    m->settings = *s;
}

void door_model_tick(door_model_t *m, uint32_t now_ms)
{
    run_limits(m, now_ms);
}

door_snapshot_t door_model_snapshot(const door_model_t *m)
{
    return m->out;
}

bool door_snapshot_at_rest(const door_snapshot_t *s)
{
    if (!s->reeds_steady) {
        return false;  /* a level may be up to REED_STABLE_MS old: the door may have just left its reed */
    }
    return ((s->state == GATE_STATE_CLOSED || s->state == GATE_STATE_OPEN) && s->settled) ||
           s->state == GATE_STATE_PARTIAL;
}
