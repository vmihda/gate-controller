// Closed-loop host test: the whole gate logic against the LG-800 drive model. Every 10 ms step goes in the
// order of the gate task: the reed levels of lg_sim -> reed_filter x2 -> door_model_on_reeds ->
// door_model_tick -> gate_controller_step -> on a started pulse: pulse_spacing, SBS closed in lg_sim for
// GATE_PULSE_MS and door_model_on_pulse in the same step -> a fresh snapshot -> gate_status_make ->
// gate_view_update. After every step the invariants of the spec ("Тести на комп'ютері", 1-9) are checked.
// The scenarios follow the bench list of the spec ("Стенд", 1-12); the random sequences run a settings grid
// with every lg_sim variant. The whole file runs from t0 = 0 and from just before the uint32_t wrap.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "door_model.h"
#include "door_timing.h"
#include "gate_config.h"
#include "gate_controller.h"
#include "gate_settings.h"
#include "gate_status.h"
#include "gate_view.h"
#include "lg_sim.h"
#include "minitest.h"
#include "pulse_spacing.h"
#include "reed_filter.h"

#define SEED 0x5EED0001u
// Invariant 8 with the brief's tolerance: one step on top of the pulse length.
#define PULSE_LIMIT_MS (GATE_PULSE_MS + GATE_STEP_MS)
// Home must show a change made outside Home within this time of the reed switch (spec, global constraints).
#define HOME_LAG_MS 2000u
#define WALL_PRESS_MS 200u
// The filter changes level on its REED_FILTER_MAX-th sample; the first of them is the step that first reads the
// new contact level.
#define LEVEL_LAG_MS ((REED_FILTER_MAX - 1u) * GATE_STEP_MS)
// Violations printed per rig; every one is counted.
#define MAX_PRINTED 5u

static uint32_t g_t0;

// How often the conditional invariants were really checked, printed after the random sequences.
typedef struct coverage {
    unsigned long steps, pulses, standing_checked, success_checked, invisible_skipped, reboots, power_cuts;
} coverage_t;
static coverage_t g_cov;

static uint32_t at(uint32_t rel_ms)
{
    return g_t0 + rel_ms;
}

typedef struct rig {
    // Run context, printed with every violation.
    const char *name;
    long seq;        // random sequence number; -1 in a scenario
    bool invisible;  // the run has presses the device does not see: invariants 1 (drive standing) and 7 are off

    gate_settings_t settings;
    lg_sim_t sim;

    // The device: every gate_core module, initialised again by a device reboot.
    reed_filter_t f_closed, f_open;
    door_model_t model;
    gate_controller_t ctrl;
    pulse_spacing_t spacing;
    door_snapshot_t door;  // the fresh snapshot after the step
    gate_status_t status;
    gate_view_t view;
    const door_snapshot_t *step_door;  // the snapshot the controller is stepping with

    uint32_t now;  // relative time of the last step
    unsigned long steps;

    // The SBS line: the relay contact and the wall button in parallel.
    bool relay_closed;
    uint32_t relay_start;
    bool button_closed;
    uint32_t button_until;
    bool button_used;
    // A remote that keeps the drive busy until shuttle_until (random sequences with invisible presses).
    bool shuttle;
    uint32_t shuttle_until;
    uint32_t shuttle_next;
    // Timed outside events of the random sequences.
    bool photocell_blocked;
    uint32_t photocell_until;
    bool drive_off;
    uint32_t power_on_at;
    bool reed_fault;

    // Physical reed contacts of lg_sim, as sampled at each step.
    bool phys_closed, phys_open;
    uint32_t closed_hit_at, closed_left_at, open_hit_at, open_left_at;
    // The drive is busy with motion the running device did not see start (a wall or remote press, the
    // auto-close, or a travel already under way on an end reed at a device reboot); see unseen_activity().
    bool unseen;
    // The drive's first travel after its power came back (slow or shifted homing), from its first motion until
    // it stands again: invisible motion by the spec too (invariant 1, "Ризики").
    bool power_travel_pending;
    bool power_travel;

    // Command bookkeeping for invariants 2, 4, 5, 6, 7 and 9.
    bool cmd_open;  // a command runs and has not been seen to end
    gate_cmd_t cmd;
    uint32_t cmd_arrival;
    uint32_t cmd_max;
    unsigned cmd_pulses;
    bool after_error;  // the last command ended with an error, no new command since
    bool after_fault;  // FAULT was cleared, no new command and no FAULT since
    gate_state_t prev_state;

    // Results for the scenario checks.
    unsigned pulses;  // relay pulses started
    unsigned refused;
    unsigned finished;
    gate_error_t result;  // of the last command seen to end
    uint32_t last_pulse_at;
    unsigned violations;
} rig_t;

static void violation(rig_t *r, const char *invariant, const char *expr)
{
    r->violations++;
    minitest_failures++;
    if (r->violations <= MAX_PRINTED) {
        printf("VIOLATION invariant %s (%s) in %s: seed=0x%08X seq=%ld step=%lu t=%lu ms state=%s error=%s\n",
               invariant, expr, r->name, SEED, r->seq, r->steps, (unsigned long)r->now,
               gate_state_name(r->door.state), gate_error_name(gate_controller_last_error(&r->ctrl)));
    }
}

#define INVARIANT(r, cond, invariant)          \
    do {                                       \
        if (!(cond)) {                         \
            violation((r), (invariant), #cond); \
        }                                      \
    } while (0)

// The drive's motion is all the device saw start: no invisible presses in the run, no unseen motion, no
// travel after the drive's power came back. Invariants 1 (drive standing) and 7 are checked only then.
static bool motion_seen(const rig_t *r)
{
    return !r->invisible && !r->unseen && !r->power_travel;
}

static void drive_sbs(rig_t *r)
{
    lg_sim_set_sbs(&r->sim, r->relay_closed || r->button_closed, at(r->now));
}

// The relay: relay_out's spacing guard, then the contact closed for GATE_PULSE_MS. Invariants 1, 2, 4 and 5
// are checked at the start of every pulse.
static bool relay(void *ctx)
{
    rig_t *r = ctx;
    const uint32_t now = at(r->now);
    if (!pulse_spacing_allows(&r->spacing, now)) {
        r->refused++;
        return false;
    }
    INVARIANT(r, door_snapshot_at_rest(r->step_door), "1");
    g_cov.pulses++;
    if (motion_seen(r)) {
        g_cov.standing_checked++;
        INVARIANT(r, !lg_sim_moving(&r->sim), "1");
    } else if (!r->invisible) {
        g_cov.invisible_skipped++;
    }
    INVARIANT(r, r->cmd_pulses == 0u, "2");
    INVARIANT(r, !r->after_error, "4");
    INVARIANT(r, r->cmd_open, "5");
    pulse_spacing_started(&r->spacing, now);
    r->relay_closed = true;
    r->relay_start = r->now;
    r->pulses++;
    r->cmd_pulses++;
    r->last_pulse_at = r->now;
    drive_sbs(r);
    return true;
}

// Power-up or reboot of the device: every gate_core module from scratch, the relay off (hardware), no
// command. A drive already busy on an end reed is motion this device instance never saw start.
static void device_boot(rig_t *r)
{
    if (r->relay_closed) {
        r->relay_closed = false;
        drive_sbs(r);
    }
    reed_filter_init(&r->f_closed);
    reed_filter_init(&r->f_open);
    door_model_init(&r->model, &r->settings, at(r->now));
    gate_controller_init(&r->ctrl, at(r->now), relay, r);
    gate_controller_set_settings(&r->ctrl, &r->settings);
    pulse_spacing_init(&r->spacing);
    gate_view_init(&r->view);
    r->door = door_model_snapshot(&r->model);
    r->status = gate_status_make(&r->door, &r->ctrl);
    r->prev_state = r->door.state;
    r->cmd_open = false;
    r->after_error = false;
    r->after_fault = false;
    if (lg_sim_moving(&r->sim) && (r->phys_closed || r->phys_open)) {
        r->unseen = true;
    }
}

// DOOR_END_SETTLE_MS is the measured time from a reed switching to the motor stop, plus 1 s (spec,
// "Таймінги"); a drive that takes longer gets a larger constant from the site measurement. The test drive
// keeps to that: its reed zones are narrowed until the slowest travel, slow homing included, crosses a zone
// in DOOR_END_SETTLE_MS - 1 s. The zones lie in the soft stop, where a permille takes
// 2 x travel / (1000 + soft) ms (lg_sim.c, budget_per_ms and SOFT_COST_FACTOR).
#define SETTLE_MARGIN_MS 1000u

static uint16_t fitted_zone(uint16_t zone_permille, uint32_t slowest_ms, uint16_t soft_permille)
{
    const uint32_t fit =
        (DOOR_END_SETTLE_MS - SETTLE_MARGIN_MS) * (1000u + soft_permille) / (2u * slowest_ms);
    const uint32_t zone = fit < zone_permille ? fit : zone_permille;
    return (uint16_t)(zone > 0u ? zone : 1u);
}

static void fit_reed_zones(lg_sim_config_t *cfg)
{
    const uint32_t slowest = (cfg->open_ms > cfg->close_ms ? cfg->open_ms : cfg->close_ms) *
                             (cfg->homing == LG_HOMING_SLOW ? LG_HOMING_SLOW_FACTOR : 1u);
    cfg->closed_zone_permille = fitted_zone(cfg->closed_zone_permille, slowest, cfg->soft_stop_permille);
    cfg->open_zone_permille = fitted_zone(cfg->open_zone_permille, slowest, cfg->soft_stop_permille);
}

static void rig_init(rig_t *r, const char *name, long seq, const lg_sim_config_t *cfg, const gate_settings_t *s,
                     int32_t position_permille)
{
    CHECK(gate_settings_validate(s));
    *r = (rig_t){.name = name, .seq = seq, .settings = *s, .result = GATE_ERR_NONE};
    lg_sim_config_t drive = *cfg;
    fit_reed_zones(&drive);
    lg_sim_init(&r->sim, &drive, position_permille, at(0));
    r->phys_closed = lg_sim_reed_closed(&r->sim);
    r->phys_open = lg_sim_reed_open(&r->sim);
    device_boot(r);
}

static void track_reeds(rig_t *r)
{
    const bool closed = lg_sim_reed_closed(&r->sim);
    const bool open = lg_sim_reed_open(&r->sim);
    if (closed != r->phys_closed) {
        *(closed ? &r->closed_hit_at : &r->closed_left_at) = r->now;
    }
    if (open != r->phys_open) {
        *(open ? &r->open_hit_at : &r->open_left_at) = r->now;
    }
    r->phys_closed = closed;
    r->phys_open = open;
}

// Timed outside events: the end of the relay pulse and of a wall press, photocell clearing, drive power.
static void run_schedules(rig_t *r)
{
    if (r->relay_closed && r->now - r->relay_start >= GATE_PULSE_MS) {
        r->relay_closed = false;
        INVARIANT(r, r->now - r->relay_start <= PULSE_LIMIT_MS, "8");
        drive_sbs(r);
    }
    if (r->button_closed && r->now >= r->button_until) {
        r->button_closed = false;
        drive_sbs(r);
    }
    if (r->photocell_blocked && r->photocell_until != 0u && r->now >= r->photocell_until) {
        r->photocell_blocked = false;
        lg_sim_set_photocell(&r->sim, false, at(r->now));
    }
    if (r->drive_off && r->power_on_at != 0u && r->now >= r->power_on_at) {
        r->drive_off = false;
        lg_sim_set_power(&r->sim, true, at(r->now));
        r->power_travel_pending = true;
    }
}

// Motion the device cannot see start: the drive turning busy by itself (only the auto-close does), checked
// right after lg_sim_tick so that a pulse in the same step already sees it; a wall or remote press
// (wall_press); a travel under way on an end reed at a device reboot (device_boot). It ends when the model sees
// a departure or the drive stands. Invariants 1 (drive standing) and 7 are not checked meanwhile: such motion
// is invisible for the device (spec, invariant 1 and "Ризики").
static void drive_started_by_itself(rig_t *r, bool busy_before_tick)
{
    if (!busy_before_tick && lg_sim_moving(&r->sim)) {
        r->unseen = true;
    }
}

// After the step: the end of unseen motion, and the drive's first travel after its power came back.
static void unseen_activity(rig_t *r, uint32_t departures_before)
{
    const bool busy = lg_sim_moving(&r->sim);
    if (r->power_travel_pending && busy) {
        r->power_travel_pending = false;
        r->power_travel = true;
    } else if (r->power_travel && !busy) {
        r->power_travel = false;
    }
    if (r->door.departures != departures_before || !busy) {
        r->unseen = false;
    }
}

static void command_ended(rig_t *r)
{
    r->cmd_open = false;
    r->finished++;
    r->result = gate_controller_last_error(&r->ctrl);
    if (r->result != GATE_ERR_NONE) {
        r->after_error = true;
        return;
    }
    if (motion_seen(r)) {
        g_cov.success_checked++;
        const bool at_target = r->cmd == GATE_CMD_OPEN ? lg_sim_reed_open(&r->sim) : lg_sim_reed_closed(&r->sim);
        INVARIANT(r, at_target && !lg_sim_moving(&r->sim), "7");
    }
}

static void check_after_step(rig_t *r)
{
    if (r->cmd_open && !gate_controller_busy(&r->ctrl)) {
        command_ended(r);
    }
    if (r->cmd_open) {
        INVARIANT(r, r->now - r->cmd_arrival < r->cmd_max, "6");
    }

    // Invariant 3, with the filter lag: "closed" only while the lower reed is closed, or opened at most
    // REED_STABLE_MS + one step ago. The opening is first read at closed_left_at and happened within the step
    // before, so REED_STABLE_MS from that reading is the bound. Never "closed" while the upper reed is closed;
    // an injected reed fault gets the same lag on that reed.
    if (r->view.position == GATE_POSITION_CLOSED) {
        INVARIANT(r, r->phys_closed || r->now - r->closed_left_at <= REED_STABLE_MS, "3");
        INVARIANT(r, !r->phys_open || (r->reed_fault && r->now - r->open_hit_at <= REED_STABLE_MS), "3");
    }

    if (r->relay_closed) {
        INVARIANT(r, r->now - r->relay_start <= PULSE_LIMIT_MS, "8");
    }
    if (!r->button_used) {
        const lg_sim_oracle_t o = lg_sim_oracle(&r->sim);
        INVARIANT(r, o.longest_closure_ms <= PULSE_LIMIT_MS && !o.closure_over_1500_seen, "8");
    }

    if (r->door.state == GATE_STATE_FAULT) {
        r->after_fault = false;
    } else if (r->prev_state == GATE_STATE_FAULT) {
        r->after_fault = true;
    }
    if (r->after_fault) {
        INVARIANT(r, r->status.error == GATE_ERR_NONE, "9");
    }
    r->prev_state = r->door.state;
}

static void shuttle_step(rig_t *r);

// One gate task step.
static void step(rig_t *r)
{
    r->now += GATE_STEP_MS;
    r->steps++;
    g_cov.steps++;
    const uint32_t now = at(r->now);
    run_schedules(r);
    shuttle_step(r);
    const bool busy_before_tick = lg_sim_moving(&r->sim);
    const uint32_t departures_before = r->door.departures;
    lg_sim_tick(&r->sim, now);
    drive_started_by_itself(r, busy_before_tick);
    track_reeds(r);

    (void)reed_filter_sample(&r->f_closed, r->phys_closed);
    (void)reed_filter_sample(&r->f_open, r->phys_open);
    if (reed_filter_known(&r->f_closed) && reed_filter_known(&r->f_open)) {
        const bool steady =
            reed_filter_steady(&r->f_closed, r->phys_closed) && reed_filter_steady(&r->f_open, r->phys_open);
        door_model_on_reeds(&r->model, reed_filter_active(&r->f_closed), reed_filter_active(&r->f_open), steady, now);
    }
    door_model_tick(&r->model, now);
    const door_snapshot_t door = door_model_snapshot(&r->model);
    r->step_door = &door;
    if (gate_controller_step(&r->ctrl, &door, now)) {
        door_model_on_pulse(&r->model, now);
    }
    r->step_door = NULL;
    r->door = door_model_snapshot(&r->model);
    r->status = gate_status_make(&r->door, &r->ctrl);
    gate_view_update(&r->view, &r->status);

    unseen_activity(r, departures_before);
    check_after_step(r);
}

static void run_for(rig_t *r, uint32_t ms)
{
    const uint32_t end = r->now + ms;
    while (r->now < end) {
        step(r);
    }
}

typedef bool (*rig_pred_t)(const rig_t *r);

// Steps until pred holds, at most limit_ms; true if it held.
static bool run_until(rig_t *r, rig_pred_t pred, uint32_t limit_ms)
{
    const uint32_t end = r->now + limit_ms;
    while (!pred(r)) {
        if (r->now >= end) {
            return false;
        }
        step(r);
    }
    return true;
}

static bool idle(const rig_t *r)
{
    return !gate_controller_busy(&r->ctrl);
}

static bool at_rest(const rig_t *r)
{
    return door_snapshot_at_rest(&r->door);
}

static bool partial(const rig_t *r)
{
    return r->door.state == GATE_STATE_PARTIAL;
}

static bool view_open(const rig_t *r)
{
    return r->view.position == GATE_POSITION_OPEN;
}

static bool view_closed(const rig_t *r)
{
    return r->view.position == GATE_POSITION_CLOSED;
}

static bool view_not_closed(const rig_t *r)
{
    return r->view.position != GATE_POSITION_CLOSED;
}

static bool view_not_open(const rig_t *r)
{
    return r->view.position != GATE_POSITION_OPEN;
}

static bool view_opening(const rig_t *r)
{
    return r->view.motion == GATE_MOTION_OPENING;
}

static bool view_closing(const rig_t *r)
{
    return r->view.motion == GATE_MOTION_CLOSING;
}

static bool pulsed(const rig_t *r)
{
    return r->relay_closed;
}

static bool closed_reed_left(const rig_t *r)
{
    return !r->phys_closed;
}

static bool open_reed_left(const rig_t *r)
{
    return !r->phys_open;
}

static bool fault(const rig_t *r)
{
    return r->door.state == GATE_STATE_FAULT;
}

static bool not_fault(const rig_t *r)
{
    return r->door.state != GATE_STATE_FAULT;
}

// A Home command. The same command as the running one changes nothing (spec, "Команди"), so it is not a
// new command for the bookkeeping either.
static void command(rig_t *r, gate_cmd_t cmd)
{
    const gate_target_t want = cmd == GATE_CMD_OPEN ? GATE_TARGET_OPEN : GATE_TARGET_CLOSED;
    const bool same = gate_controller_busy(&r->ctrl) && gate_controller_target(&r->ctrl) == want;
    gate_controller_command(&r->ctrl, cmd, at(r->now));
    if (same) {
        return;
    }
    r->cmd_open = true;
    r->cmd = cmd;
    r->cmd_arrival = r->now;
    r->cmd_max = gate_settings_max_command_ms(&r->settings);
    r->cmd_pulses = 0;
    r->after_error = false;
    r->after_fault = false;
}

// Gives a command and runs it to its end; returns its result.
static gate_error_t run_command(rig_t *r, gate_cmd_t cmd)
{
    command(r, cmd);
    CHECK(run_until(r, idle, gate_settings_max_command_ms(&r->settings)));
    CHECK(!r->cmd_open);
    return r->result;
}

// The wall button or a remote: a press the device does not see. Motion it starts is unseen.
static void wall_press(rig_t *r)
{
    const bool busy_before = lg_sim_moving(&r->sim);
    r->button_used = true;
    r->button_closed = true;
    r->button_until = r->now + WALL_PRESS_MS;
    drive_sbs(r);
    if (!busy_before && lg_sim_moving(&r->sim)) {
        r->unseen = true;
    }
}

// Pause between the drive standing and the next remote press of the shuttle.
#define SHUTTLE_IDLE_MS 800u

// Someone driving the door with the remote again and again (spec, "Терміни команди": "їх знову й знову ганяють
// пультом"): a press soon after every stop, so the door travels from reed to reed and, with a short pre-move
// delay, leaves each reed before it settles.
static void shuttle_step(rig_t *r)
{
    if (!r->shuttle) {
        return;
    }
    if (r->now >= r->shuttle_until) {
        r->shuttle = false;
        return;
    }
    if (lg_sim_moving(&r->sim)) {
        r->shuttle_next = r->now + SHUTTLE_IDLE_MS;
        return;
    }
    if (!r->button_closed && r->now >= r->shuttle_next) {
        wall_press(r);
    }
}

static void obstacle(rig_t *r)
{
    lg_sim_obstacle(&r->sim, at(r->now));
}

static void photocell(rig_t *r, bool blocked)
{
    r->photocell_blocked = blocked;
    r->photocell_until = 0;
    lg_sim_set_photocell(&r->sim, blocked, at(r->now));
}

static void drive_power(rig_t *r, bool on)
{
    r->drive_off = !on;
    r->power_on_at = 0;
    lg_sim_set_power(&r->sim, on, at(r->now));
    r->power_travel_pending = on;
    r->power_travel = false;
}

static void reed_fault(rig_t *r, lg_reed_fault_t f)
{
    r->reed_fault = f != LG_REED_OK;
    lg_sim_set_reed_fault(&r->sim, f);
}

static unsigned closures(const rig_t *r)
{
    return lg_sim_oracle(&r->sim).closures;
}

// --- Scenarios: the bench list of the spec. The drive opens in 30 s, closes in 35 s, waits 10 s before every
// start; the settings on the page equal it unless a scenario says otherwise. ---

#define SC_OPEN_MS 30000u
#define SC_CLOSE_MS 35000u
#define SC_DELAY_S 10u
#define SC_CLOSED 0
#define SC_OPEN 1000
#define SC_MIDDLE 500

static void scenario_config(lg_sim_config_t *cfg, gate_settings_t *s)
{
    lg_sim_default_config(cfg);
    cfg->open_ms = SC_OPEN_MS;
    cfg->close_ms = SC_CLOSE_MS;
    cfg->delay_ms = SC_DELAY_S * 1000u;
    *s = (gate_settings_t){.open_s = SC_OPEN_MS / 1000u, .close_s = SC_CLOSE_MS / 1000u, .delay_s = SC_DELAY_S};
}

// Boots the device next to a standing drive and runs until the model stands too.
static void start_at(rig_t *r, const char *name, const lg_sim_config_t *cfg, const gate_settings_t *s,
                     int32_t position_permille)
{
    rig_init(r, name, -1, cfg, s, position_permille);
    CHECK(run_until(r, at_rest, gate_settings_window_ms(s) + REED_STABLE_MS + gate_settings_end_settle_ms(s)));
}

static void start_default(rig_t *r, const char *name, int32_t position_permille)
{
    lg_sim_config_t cfg;
    gate_settings_t s;
    scenario_config(&cfg, &s);
    start_at(r, name, &cfg, &s, position_permille);
}

static uint32_t window_ms(const rig_t *r)
{
    return gate_settings_window_ms(&r->settings);
}

// 1. "Open" from closed, "close" from open; a repeated command in an end position gives no pulse.
static void test_scenario_01_commands_from_end_positions(void)
{
    rig_t r;
    start_default(&r, "scenario 1", SC_CLOSED);
    CHECK(view_closed(&r));

    CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_NONE);
    CHECK(r.pulses == 1u);
    CHECK(view_open(&r));
    CHECK(lg_sim_position_permille(&r.sim) == 1000);
    CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_NONE);
    CHECK(r.pulses == 1u);

    CHECK(run_command(&r, GATE_CMD_CLOSE) == GATE_ERR_NONE);
    CHECK(r.pulses == 2u);
    CHECK(view_closed(&r));
    CHECK(lg_sim_position_permille(&r.sim) == 0);
    CHECK(run_command(&r, GATE_CMD_CLOSE) == GATE_ERR_NONE);
    CHECK(r.pulses == 2u);

    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);
}

// 2. The wall button without a command: Home follows each reed change within 2 s, the arrivals included.
static void test_scenario_02_wall_button_shows_in_home_within_2s(void)
{
    rig_t r;
    start_default(&r, "scenario 2", SC_CLOSED);
    r.invisible = true;  // wall presses

    wall_press(&r);
    CHECK(run_until(&r, view_not_closed, SC_DELAY_S * 1000u + SC_OPEN_MS));
    CHECK(!r.phys_closed);
    CHECK(r.now - r.closed_left_at <= HOME_LAG_MS);
    CHECK(run_until(&r, view_open, SC_OPEN_MS + HOME_LAG_MS));
    CHECK(r.phys_open);
    CHECK(r.now - r.open_hit_at <= HOME_LAG_MS);
    run_for(&r, DOOR_END_SETTLE_MS);

    wall_press(&r);
    CHECK(run_until(&r, view_not_open, SC_DELAY_S * 1000u + SC_CLOSE_MS));
    CHECK(r.now - r.open_left_at <= HOME_LAG_MS);
    CHECK(run_until(&r, view_closed, SC_CLOSE_MS + HOME_LAG_MS));
    CHECK(r.now - r.closed_hit_at <= HOME_LAG_MS);

    CHECK(r.pulses == 0u);
    CHECK(r.finished == 0u);
    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);
}

// 3. "Close" while opening and "open" while closing wait for the end of the travel, then give one pulse; a
// command the travel already fulfils ends without one.
static void test_scenario_03_opposite_command_waits_for_the_end_of_travel(void)
{
    rig_t r;
    start_default(&r, "scenario 3 close while opening", SC_CLOSED);
    wall_press(&r);
    CHECK(run_until(&r, view_opening, SC_DELAY_S * 1000u + HOME_LAG_MS));
    command(&r, GATE_CMD_CLOSE);
    CHECK(run_until(&r, pulsed, SC_OPEN_MS + REED_STABLE_MS + gate_settings_end_settle_ms(&r.settings) + HOME_LAG_MS));
    CHECK(r.phys_open);
    CHECK(r.last_pulse_at - r.open_hit_at >= LEVEL_LAG_MS + gate_settings_end_settle_ms(&r.settings));
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_NONE);
    CHECK(view_closed(&r));
    CHECK(r.pulses == 1u);
    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);

    start_default(&r, "scenario 3 open while closing", SC_OPEN);
    wall_press(&r);
    CHECK(run_until(&r, view_closing, SC_DELAY_S * 1000u + HOME_LAG_MS));
    command(&r, GATE_CMD_OPEN);
    CHECK(run_until(&r, pulsed, SC_CLOSE_MS + REED_STABLE_MS + gate_settings_end_settle_ms(&r.settings) + HOME_LAG_MS));
    CHECK(r.phys_closed);
    // An end reed settles after DOOR_END_SETTLE_MS + D + DOOR_REVERSE_MARGIN_MS.
    CHECK(r.last_pulse_at - r.closed_hit_at >= LEVEL_LAG_MS + gate_settings_end_settle_ms(&r.settings));
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_NONE);
    CHECK(view_open(&r));
    CHECK(r.pulses == 1u);
    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);

    start_default(&r, "scenario 3 open while opening", SC_CLOSED);
    wall_press(&r);
    CHECK(run_until(&r, view_opening, SC_DELAY_S * 1000u + HOME_LAG_MS));
    CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_NONE);
    CHECK(view_open(&r));
    CHECK(r.pulses == 0u);
    CHECK(closures(&r) == 1u);
    CHECK(r.violations == 0u);
}

// 4. "Close" right after "open" from closed, in the pre-move delay (D = 10 s): no pulse until the door is on
// "open" and settled; then one pulse.
static void test_scenario_04_close_in_pre_move_delay_waits_for_open(void)
{
    rig_t r;
    start_default(&r, "scenario 4", SC_CLOSED);
    command(&r, GATE_CMD_OPEN);
    CHECK(run_until(&r, pulsed, GATE_STEP_MS));
    run_for(&r, 2000u);
    CHECK(lg_sim_moving(&r.sim) && r.phys_closed);  // still in the pre-move delay
    command(&r, GATE_CMD_CLOSE);
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_NONE);
    CHECK(r.pulses == 2u);
    CHECK(r.open_hit_at > 0u);
    CHECK(r.last_pulse_at - r.open_hit_at >= LEVEL_LAG_MS + gate_settings_end_settle_ms(&r.settings));
    CHECK(view_closed(&r));
    CHECK(lg_sim_position_permille(&r.sim) == 0);
    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);
}

// Runs from the departure of the "open" reed until the leaf is 15 s into the closing.
static void close_until_mid_travel(rig_t *r)
{
    command(r, GATE_CMD_CLOSE);
    CHECK(run_until(r, open_reed_left, SC_DELAY_S * 1000u + 2000u));
    run_for(r, 15000u);
}

// 5. Obstacle and photocell while closing: OBSTACLE, the door back on "open", no more pulses; the next
// "close" gives one pulse. A photocell blocked before the pulse or in the pre-move delay: one pulse, then
// NO_CONFIRM (the leaf did not move) or OBSTACLE (it moved and came back), by the lg_sim variant.
static void test_scenario_05_obstacle_and_photocell_while_closing(void)
{
    rig_t r;
    start_default(&r, "scenario 5 obstacle", SC_OPEN);
    close_until_mid_travel(&r);
    obstacle(&r);
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_OBSTACLE);
    CHECK(view_open(&r));
    run_for(&r, window_ms(&r));
    CHECK(r.pulses == 1u);
    CHECK(run_command(&r, GATE_CMD_CLOSE) == GATE_ERR_NONE);
    CHECK(view_closed(&r));
    CHECK(r.pulses == 2u);
    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);

    start_default(&r, "scenario 5 photocell", SC_OPEN);
    close_until_mid_travel(&r);
    photocell(&r, true);
    run_for(&r, 500u);
    photocell(&r, false);
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_OBSTACLE);
    CHECK(view_open(&r));
    run_for(&r, window_ms(&r));
    CHECK(r.pulses == 1u);
    CHECK(run_command(&r, GATE_CMD_CLOSE) == GATE_ERR_NONE);
    CHECK(r.pulses == 2u);
    CHECK(closures(&r) == 2u);
    CHECK(r.violations == 0u);

    const lg_photocell_start_t variants[2] = {LG_PHOTOCELL_START_REFUSED, LG_PHOTOCELL_START_THEN_REVERSE};
    const gate_error_t expected[2] = {GATE_ERR_NO_CONFIRM, GATE_ERR_OBSTACLE};
    for (unsigned v = 0; v < 2u; v++) {
        for (unsigned in_delay = 0; in_delay < 2u; in_delay++) {
            lg_sim_config_t cfg;
            gate_settings_t s;
            scenario_config(&cfg, &s);
            cfg.photocell_start = variants[v];
            start_at(&r, in_delay ? "scenario 5 photocell in the delay" : "scenario 5 photocell before the pulse", &cfg,
                     &s, SC_OPEN);
            if (!in_delay) {
                photocell(&r, true);
            }
            command(&r, GATE_CMD_CLOSE);
            CHECK(run_until(&r, pulsed, GATE_STEP_MS));
            if (in_delay) {
                run_for(&r, 2000u);
                photocell(&r, true);
            }
            CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
            CHECK(r.result == expected[v]);
            CHECK(r.phys_open);
            run_for(&r, window_ms(&r));
            CHECK(r.pulses == 1u);
            CHECK(closures(&r) == 1u);
            CHECK(r.violations == 0u);
        }
    }
}

// 6. Obstacle while opening: TRAVEL_TIMEOUT by the travel window, no more pulses.
static void test_scenario_06_obstacle_while_opening_times_out(void)
{
    rig_t r;
    start_default(&r, "scenario 6", SC_CLOSED);
    command(&r, GATE_CMD_OPEN);
    CHECK(run_until(&r, closed_reed_left, SC_DELAY_S * 1000u + 2000u));
    const uint32_t departed = r.now;
    run_for(&r, 10000u);
    obstacle(&r);
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_TRAVEL_TIMEOUT);
    CHECK(r.now - departed >= window_ms(&r));
    CHECK(r.view.position == GATE_POSITION_PARTIAL);
    run_for(&r, window_ms(&r));
    CHECK(r.pulses == 1u);
    CHECK(closures(&r) == 1u);
    CHECK(r.violations == 0u);
}

typedef enum { PARTIAL_NEXT_CLOSES, PARTIAL_NEXT_OPENS_AFTER_OBSTACLE, PARTIAL_NEXT_OPENS_AFTER_STOP } partial_kind_t;

// Leaves the door in PARTIAL, with the drive's next SBS step known: an obstacle stops the opening (the next
// step by after_open_stop), or a wall press stops the closing (the next step opens).
static void start_partial(rig_t *r, const char *name, partial_kind_t kind, lg_delay_pulse_t delay_pulse)
{
    lg_sim_config_t cfg;
    gate_settings_t s;
    scenario_config(&cfg, &s);
    cfg.delay_pulse = delay_pulse;
    cfg.after_open_stop =
        kind == PARTIAL_NEXT_OPENS_AFTER_OBSTACLE ? LG_AFTER_OPEN_STOP_OPENS : LG_AFTER_OPEN_STOP_CLOSES;
    const bool from_closed = kind != PARTIAL_NEXT_OPENS_AFTER_STOP;
    start_at(r, name, &cfg, &s, from_closed ? SC_CLOSED : SC_OPEN);
    r->invisible = true;  // wall presses
    wall_press(r);
    CHECK(run_until(r, from_closed ? closed_reed_left : open_reed_left, SC_DELAY_S * 1000u + 2000u));
    run_for(r, 10000u);
    if (from_closed) {
        obstacle(r);
    } else {
        wall_press(r);
    }
    CHECK(run_until(r, partial, window_ms(r)));
    CHECK(!lg_sim_moving(&r->sim));
}

// 7. "Close" and "open" from PARTIAL for every next step of the drive, with invisible presses too: one pulse;
// arrival at the target is a success, at the other reed WRONG_DIRECTION; never a second pulse.
static void test_scenario_07_commands_from_partial_for_every_next_step(void)
{
    const partial_kind_t kinds[3] = {PARTIAL_NEXT_CLOSES, PARTIAL_NEXT_OPENS_AFTER_OBSTACLE,
                                     PARTIAL_NEXT_OPENS_AFTER_STOP};
    for (unsigned k = 0; k < 3u; k++) {
        for (unsigned c = 0; c < 2u; c++) {
            rig_t r;
            start_partial(&r, "scenario 7 from PARTIAL", kinds[k], LG_DELAY_PULSE_STOPS);
            const unsigned presses = closures(&r);
            const gate_cmd_t cmd = c == 0u ? GATE_CMD_OPEN : GATE_CMD_CLOSE;
            const bool next_opens = kinds[k] != PARTIAL_NEXT_CLOSES;
            const bool to_target = next_opens == (cmd == GATE_CMD_OPEN);
            CHECK(run_command(&r, cmd) == (to_target ? GATE_ERR_NONE : GATE_ERR_WRONG_DIRECTION));
            CHECK(next_opens ? r.phys_open : r.phys_closed);
            run_for(&r, window_ms(&r));
            CHECK(r.pulses == 1u);
            CHECK(closures(&r) == presses + 1u);
            CHECK(r.violations == 0u);
        }
    }

    // An invisible press starts the closing from PARTIAL; "open" comes in the pre-move delay. What the pulse
    // does there is the lg_sim variant.
    const lg_delay_pulse_t variants[3] = {LG_DELAY_PULSE_IGNORED, LG_DELAY_PULSE_STOPS, LG_DELAY_PULSE_NEXT_STEP};
    const gate_error_t expected[3] = {GATE_ERR_WRONG_DIRECTION, GATE_ERR_TRAVEL_TIMEOUT, GATE_ERR_NONE};
    for (unsigned v = 0; v < 3u; v++) {
        rig_t r;
        start_partial(&r, "scenario 7 invisible press, then open in the delay", PARTIAL_NEXT_CLOSES, variants[v]);
        wall_press(&r);
        run_for(&r, 2000u);
        const unsigned presses = closures(&r);
        CHECK(run_command(&r, GATE_CMD_OPEN) == expected[v]);
        run_for(&r, window_ms(&r));
        CHECK(r.pulses == 1u);
        CHECK(closures(&r) == presses + 1u);
        CHECK(r.violations == 0u);
    }

    // An invisible press moves the leaf from PARTIAL; the pulse of "open" stops it between the reeds.
    rig_t r;
    start_partial(&r, "scenario 7 invisible press, then open while moving", PARTIAL_NEXT_CLOSES, LG_DELAY_PULSE_STOPS);
    wall_press(&r);
    run_for(&r, SC_DELAY_S * 1000u + 3000u);
    CHECK(lg_sim_moving(&r.sim) && !r.phys_closed);
    const unsigned presses = closures(&r);
    CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_TRAVEL_TIMEOUT);
    run_for(&r, window_ms(&r));
    CHECK(r.pulses == 1u);
    CHECK(closures(&r) == presses + 1u);
    CHECK(r.violations == 0u);
}

// 8. The STOP input S active: the pulse does nothing, NO_CONFIRM.
static void test_scenario_08_stop_input_gives_no_confirm(void)
{
    rig_t r;
    start_default(&r, "scenario 8", SC_CLOSED);
    lg_sim_set_stop_input(&r.sim, true, at(r.now));
    CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_NO_CONFIRM);
    CHECK(r.pulses == 1u);
    CHECK(lg_sim_position_permille(&r.sim) == 0);
    CHECK(view_closed(&r));
    CHECK(closures(&r) == 1u);
    CHECK(r.violations == 0u);
}

// One lg_sim variant away from the defaults.
typedef struct variant {
    const char *name;
    void (*apply)(lg_sim_config_t *cfg);
} variant_t;

static void v_default(lg_sim_config_t *cfg)
{
    (void)cfg;
}
static void v_delay_ignored(lg_sim_config_t *cfg)
{
    cfg->delay_pulse = LG_DELAY_PULSE_IGNORED;
}
static void v_delay_next_step(lg_sim_config_t *cfg)
{
    cfg->delay_pulse = LG_DELAY_PULSE_NEXT_STEP;
}
static void v_pause_restarts(lg_sim_config_t *cfg)
{
    cfg->pause_pulse = LG_PAUSE_PULSE_RESTARTS_PAUSE;
}
static void v_pause_stops(lg_sim_config_t *cfg)
{
    cfg->pause_pulse = LG_PAUSE_PULSE_STOPS;
}
static void v_power_up_closes(lg_sim_config_t *cfg)
{
    cfg->power_up = LG_POWER_UP_CLOSES;
}
static void v_homing_slow(lg_sim_config_t *cfg)
{
    cfg->homing = LG_HOMING_SLOW;
}
static void v_homing_shifted(lg_sim_config_t *cfg)
{
    cfg->homing = LG_HOMING_SHIFTED;
}
static void v_after_open_stop_opens(lg_sim_config_t *cfg)
{
    cfg->after_open_stop = LG_AFTER_OPEN_STOP_OPENS;
}
static void v_photocell_then_reverse(lg_sim_config_t *cfg)
{
    cfg->photocell_start = LG_PHOTOCELL_START_THEN_REVERSE;
}
static void v_delay_before_reverse(lg_sim_config_t *cfg)
{
    cfg->delay_before_reverse = true;
}

static const variant_t VARIANTS[] = {
    {"default", v_default},
    {"delay pulse ignored", v_delay_ignored},
    {"delay pulse next step", v_delay_next_step},
    {"pause pulse restarts", v_pause_restarts},
    {"pause pulse stops", v_pause_stops},
    {"power-up closes", v_power_up_closes},
    {"homing slow", v_homing_slow},
    {"homing shifted", v_homing_shifted},
    {"after open stop opens", v_after_open_stop_opens},
    {"photocell start then reverse", v_photocell_then_reverse},
    {"delay before reverse", v_delay_before_reverse},
};
#define VARIANT_COUNT (sizeof VARIANTS / sizeof VARIANTS[0])

#define SC9_AUTOCLOSE_MS 20000u

// 9. Pre-move delay 0 and 10 s, auto-close on, every lg_sim variant; the settings equal the drive and differ
// from it by -20 % and +20 %. "Open" succeeds with one pulse; "close" in the auto-close pause succeeds if the
// pulse closes the door, else NO_CONFIRM, and the door still ends closed.
static void test_scenario_09_delay_autoclose_variants_and_settings_off_by_20_percent(void)
{
    const uint16_t delays_s[2] = {0u, 10u};
    const uint16_t tenths[3] = {8u, 10u, 12u};
    for (unsigned d = 0; d < 2u; d++) {
        for (unsigned f = 0; f < 3u; f++) {
            for (unsigned v = 0; v < VARIANT_COUNT; v++) {
                lg_sim_config_t cfg;
                gate_settings_t s;
                scenario_config(&cfg, &s);
                cfg.delay_ms = delays_s[d] * 1000u;
                cfg.autoclose_ms = SC9_AUTOCLOSE_MS;
                VARIANTS[v].apply(&cfg);
                s.delay_s = delays_s[d];
                s.open_s = (uint16_t)(SC_OPEN_MS / 1000u * tenths[f] / 10u);
                s.close_s = (uint16_t)(SC_CLOSE_MS / 1000u * tenths[f] / 10u);
                rig_t r;
                start_at(&r, VARIANTS[v].name, &cfg, &s, SC_CLOSED);

                CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_NONE);
                CHECK(view_open(&r));
                CHECK(r.pulses == 1u);

                const gate_error_t closed = run_command(&r, GATE_CMD_CLOSE);
                CHECK(r.pulses == 2u);
                if (cfg.pause_pulse == LG_PAUSE_PULSE_CLOSES) {
                    CHECK(closed == GATE_ERR_NONE);
                } else {
                    CHECK(closed == GATE_ERR_NO_CONFIRM);
                }
                if (cfg.pause_pulse == LG_PAUSE_PULSE_RESTARTS_PAUSE) {
                    // The auto-close closes the door after the restarted pause.
                    CHECK(run_until(&r, view_closed, SC9_AUTOCLOSE_MS + cfg.delay_ms + SC_CLOSE_MS + HOME_LAG_MS));
                }
                if (cfg.pause_pulse == LG_PAUSE_PULSE_STOPS) {
                    CHECK(run_command(&r, GATE_CMD_CLOSE) == GATE_ERR_NONE);
                    CHECK(r.pulses == 3u);
                }
                CHECK(view_closed(&r));
                CHECK(closures(&r) == r.pulses);
                CHECK(r.violations == 0u);
            }
        }
    }
}

// 10. Device reboot during a travel: no pulses, MOVING, then the right state.
static void test_scenario_10_device_reboot_during_travel(void)
{
    rig_t r;
    start_default(&r, "scenario 10", SC_CLOSED);
    command(&r, GATE_CMD_OPEN);
    CHECK(run_until(&r, closed_reed_left, SC_DELAY_S * 1000u + 2000u));
    run_for(&r, 10000u);
    device_boot(&r);
    CHECK(r.door.state == GATE_STATE_UNKNOWN);
    run_for(&r, REED_STABLE_MS);
    CHECK(r.door.state == GATE_STATE_MOVING);
    CHECK(run_until(&r, view_open, SC_OPEN_MS));
    run_for(&r, window_ms(&r));
    CHECK(view_open(&r));
    CHECK(r.pulses == 1u);
    CHECK(closures(&r) == 1u);
    CHECK(r.violations == 0u);
}

// 11. The drive's power cut during a travel: the door stops, TRAVEL_TIMEOUT. With the power back, "close" from
// PARTIAL gives one pulse; where the door goes is the power-up and homing variant.
static void test_scenario_11_drive_power_cut_during_travel(void)
{
    const lg_power_up_t power_ups[2] = {LG_POWER_UP_CLOSES, LG_POWER_UP_OPENS};
    const lg_homing_t homings[3] = {LG_HOMING_SAME, LG_HOMING_SLOW, LG_HOMING_SHIFTED};
    for (unsigned p = 0; p < 2u; p++) {
        for (unsigned h = 0; h < 3u; h++) {
            lg_sim_config_t cfg;
            gate_settings_t s;
            scenario_config(&cfg, &s);
            cfg.power_up = power_ups[p];
            cfg.homing = homings[h];
            rig_t r;
            start_at(&r, "scenario 11", &cfg, &s, SC_CLOSED);
            command(&r, GATE_CMD_OPEN);
            CHECK(run_until(&r, closed_reed_left, SC_DELAY_S * 1000u + 2000u));
            run_for(&r, 10000u);
            drive_power(&r, false);
            CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
            CHECK(r.result == GATE_ERR_TRAVEL_TIMEOUT);
            CHECK(partial(&r));
            drive_power(&r, true);

            gate_error_t expected = GATE_ERR_TRAVEL_TIMEOUT;  // the shifted stop leaves the leaf off the reed
            if (homings[h] != LG_HOMING_SHIFTED) {
                expected = power_ups[p] == LG_POWER_UP_CLOSES ? GATE_ERR_NONE : GATE_ERR_WRONG_DIRECTION;
            }
            CHECK(run_command(&r, GATE_CMD_CLOSE) == expected);
            run_for(&r, window_ms(&r));
            CHECK(r.pulses == 2u);
            CHECK(closures(&r) == 2u);
            CHECK(r.violations == 0u);
        }
    }
}

// 12. Both reeds closed: FAULT, Home shows the sensor failure for every Matter type, the status carries
// SENSOR_FAULT (the LED blinks fast), commands are refused; after the fault neither error nor blinking. The
// "closed" line cut with the door closed: Home "not closed".
static void test_scenario_12_both_reeds_and_cut_line(void)
{
    rig_t r;
    start_default(&r, "scenario 12", SC_CLOSED);
    reed_fault(&r, LG_REED_BOTH_CLOSED);
    CHECK(run_until(&r, fault, REED_STABLE_MS + DOOR_FAULT_MS + GATE_STEP_MS));
    CHECK(r.view.fault);
    CHECK(r.status.error == GATE_ERR_SENSOR_FAULT);
    CHECK(gate_view_failure(&r.view) == GATE_FAILURE_SENSORS);
    CHECK(gate_view_wc_position(&r.view) == GATE_GOAL_NULL);
    CHECK(gate_view_lock_state(&r.view) == GATE_LOCK_NULL);
    CHECK(gate_view_closure_target(&r.view) == GATE_GOAL_KEEP);

    CHECK(run_command(&r, GATE_CMD_OPEN) == GATE_ERR_SENSOR_FAULT);
    run_for(&r, 5000u);
    CHECK(r.pulses == 0u);

    reed_fault(&r, LG_REED_OK);
    CHECK(run_until(&r, not_fault, REED_STABLE_MS + DOOR_FAULT_MS + GATE_STEP_MS));
    CHECK(view_closed(&r));
    CHECK(r.status.error == GATE_ERR_NONE);
    CHECK(gate_view_failure(&r.view) == GATE_FAILURE_NONE);
    run_for(&r, 5000u);
    CHECK(r.status.error == GATE_ERR_NONE);

    reed_fault(&r, LG_REED_CLOSED_CUT);
    CHECK(run_until(&r, view_not_closed, REED_STABLE_MS + GATE_STEP_MS));
    run_for(&r, window_ms(&r));
    CHECK(r.view.position == GATE_POSITION_PARTIAL);
    CHECK(gate_view_lock_state(&r.view) == GATE_LOCK_UNLOCKED);
    CHECK(r.pulses == 0u);
    CHECK(closures(&r) == 0u);
    CHECK(r.violations == 0u);
}

// --- Random sequences ---

typedef struct rng {
    uint64_t s;
} rng_t;

// splitmix64, upper half.
static uint32_t rng_next(rng_t *g)
{
    g->s += 0x9E3779B97F4A7C15ull;
    uint64_t z = g->s;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z ^= z >> 31;
    return (uint32_t)(z >> 32);
}

static uint32_t rng_below(rng_t *g, uint32_t n)
{
    return rng_next(g) % n;
}

// Settings grid of the brief: D in {0, 5, 10} s, T in {5, 30, 90} s, the drive at 0.8, 1.0 and 1.2 of T.
static const uint16_t GRID_DELAY_S[3] = {0u, 5u, 10u};
static const uint16_t GRID_TRAVEL_S[3] = {5u, 30u, 90u};
static const uint32_t GRID_TENTHS[3] = {8u, 10u, 12u};
#define GRID_CELLS 27u
// Each cell runs without and with invisible presses this many times; -DSEQ_REPEATS=<n> runs a deeper sample.
#ifndef SEQ_REPEATS
#define SEQ_REPEATS 2u
#endif
#define SEQ_COUNT (GRID_CELLS * 2u * SEQ_REPEATS)
#define SEQ_EVENTS 30u

static void random_variants(rng_t *g, lg_sim_config_t *cfg)
{
    cfg->delay_pulse = (lg_delay_pulse_t)rng_below(g, 3u);
    cfg->pause_pulse = (lg_pause_pulse_t)rng_below(g, 3u);
    cfg->power_up = (lg_power_up_t)rng_below(g, 2u);
    cfg->homing = (lg_homing_t)rng_below(g, 3u);
    cfg->after_open_stop = (lg_after_open_stop_t)rng_below(g, 2u);
    cfg->photocell_start = (lg_photocell_start_t)rng_below(g, 2u);
    cfg->delay_before_reverse = rng_below(g, 2u) == 1u;
    cfg->autoclose_ms = rng_below(g, 3u) == 0u ? (5u + rng_below(g, 26u)) * 1000u : 0u;
}

// A wait in whole steps: mostly short, sometimes up to a travel, sometimes up to the longest wait.
static uint32_t random_wait(rng_t *g, const rig_t *r, uint32_t travel_ms)
{
    const uint32_t kind = rng_below(g, 10u);
    uint32_t max_ms = 3000u;
    if (kind >= 8u) {
        max_ms = gate_settings_max_wait_ms(&r->settings);
    } else if (kind >= 5u) {
        max_ms = r->sim.cfg.delay_ms + travel_ms + 5000u;
    }
    return (rng_below(g, max_ms / GATE_STEP_MS) + 1u) * GATE_STEP_MS;
}

typedef enum {
    ACT_OPEN,
    ACT_CLOSE,
    ACT_PRESS,
    ACT_SHUTTLE,
    ACT_OBSTACLE,
    ACT_PHOTOCELL,
    ACT_REBOOT,
    ACT_POWER,
    ACT_NONE
} action_t;

static action_t random_action(rng_t *g, bool invisible)
{
    // Weights out of 100; without invisible presses their share goes to "nothing".
    const uint32_t x = rng_below(g, 100u);
    if (x < 25u) {
        return ACT_OPEN;
    }
    if (x < 50u) {
        return ACT_CLOSE;
    }
    if (x < 58u) {
        return invisible ? ACT_PRESS : ACT_NONE;
    }
    if (x < 62u) {
        return invisible ? ACT_SHUTTLE : ACT_NONE;
    }
    if (x < 72u) {
        return ACT_OBSTACLE;
    }
    if (x < 80u) {
        return ACT_PHOTOCELL;
    }
    if (x < 86u) {
        return ACT_REBOOT;
    }
    if (x < 92u) {
        return ACT_POWER;
    }
    return ACT_NONE;
}

static void random_event(rig_t *r, rng_t *g, action_t a)
{
    switch (a) {
    case ACT_OPEN: command(r, GATE_CMD_OPEN); break;
    case ACT_CLOSE: command(r, GATE_CMD_CLOSE); break;
    case ACT_PRESS:
        if (!r->button_closed) {
            wall_press(r);
        }
        break;
    case ACT_SHUTTLE:
        // One command, then only the remote for 1.5 longest commands: nothing else ends or replaces it.
        command(r, rng_below(g, 2u) == 0u ? GATE_CMD_OPEN : GATE_CMD_CLOSE);
        r->shuttle = true;
        r->shuttle_next = r->now;
        r->shuttle_until = r->now + gate_settings_max_command_ms(&r->settings) / 2u * 3u;
        run_for(r, r->shuttle_until - r->now);
        r->shuttle = false;
        break;
    case ACT_OBSTACLE: obstacle(r); break;
    case ACT_PHOTOCELL:
        if (!r->photocell_blocked) {
            photocell(r, true);
            r->photocell_until = r->now + 500u + rng_below(g, 1000u) * GATE_STEP_MS;
        }
        break;
    case ACT_REBOOT:
        g_cov.reboots++;
        device_boot(r);
        break;
    case ACT_POWER:
        if (!r->drive_off) {
            g_cov.power_cuts++;
            drive_power(r, false);
            r->power_on_at = r->now + 1000u + rng_below(g, 2000u) * GATE_STEP_MS;
        }
        break;
    case ACT_NONE: break;
    }
}

static void run_sequence(unsigned long seq)
{
    rng_t g = {.s = ((uint64_t)SEED << 32) | seq};
    const unsigned cell = (unsigned)(seq % GRID_CELLS);
    const bool invisible = (seq / GRID_CELLS) % 2u == 1u;
    const uint16_t delay_s = GRID_DELAY_S[cell % 3u];
    const uint16_t travel_s = GRID_TRAVEL_S[(cell / 3u) % 3u];
    const uint32_t tenths = GRID_TENTHS[cell / 9u];

    lg_sim_config_t cfg;
    lg_sim_default_config(&cfg);
    cfg.open_ms = travel_s * 100u * tenths;
    cfg.close_ms = cfg.open_ms;
    cfg.delay_ms = delay_s * 1000u;
    random_variants(&g, &cfg);
    const gate_settings_t s = {.open_s = travel_s, .close_s = travel_s, .delay_s = delay_s};
    const int32_t starts[3] = {0, 1000, (int32_t)rng_below(&g, 1001u)};

    rig_t r;
    rig_init(&r, "random sequence", (long)seq, &cfg, &s, starts[rng_below(&g, 3u)]);
    r.invisible = invisible;
    for (unsigned e = 0; e < SEQ_EVENTS; e++) {
        run_for(&r, random_wait(&g, &r, cfg.open_ms));
        random_event(&r, &g, random_action(&g, invisible));
    }

    // Drain: the outside world back to normal, then every command must end (invariant 6 holds meanwhile).
    r.shuttle = false;
    if (r.photocell_blocked) {
        photocell(&r, false);
    }
    if (r.drive_off) {
        drive_power(&r, true);
    }
    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings) + GATE_STEP_MS));
    CHECK(!r.cmd_open);
    CHECK(r.refused == 0u);
}

static void test_random_sequences_hold_invariants(void)
{
    g_cov = (coverage_t){0};
    for (unsigned long seq = 0; seq < SEQ_COUNT; seq++) {
        run_sequence(seq);
    }
    printf("random: %lu sequences, %lu steps, %lu pulses, drive standing checked at %lu (invisible motion skipped %lu), "
           "%lu successes checked, %lu device reboots, %lu drive power cuts\n",
           (unsigned long)SEQ_COUNT, g_cov.steps, g_cov.pulses, g_cov.standing_checked, g_cov.invisible_skipped,
           g_cov.success_checked, g_cov.reboots, g_cov.power_cuts);
    CHECK(g_cov.standing_checked > 0u && g_cov.success_checked > 0u);
}

// A remote press takes the door off a settled end reed; for REED_STABLE_MS the filter still gives that reed's
// level, and the model still shows the settled end. A command in that time must neither pulse into the moving
// door ("open" from "closed") nor end as already there ("close" at "closed"): it waits like any command while the
// door may move, then follows the commands table.
static void run_command_during_departure_lag(gate_cmd_t cmd)
{
    rig_t r;
    start_default(&r, cmd == GATE_CMD_OPEN ? "open during the departure lag" : "close during the departure lag",
                  SC_CLOSED);
    r.invisible = true;  // the remote press
    wall_press(&r);
    CHECK(run_until(&r, closed_reed_left, SC_DELAY_S * 1000u + SC_OPEN_MS));
    CHECK(r.door.state == GATE_STATE_CLOSED && r.door.settled);  // the filter has not seen it yet
    command(&r, cmd);
    run_for(&r, REED_STABLE_MS + GATE_STEP_MS);
    CHECK(r.pulses == 0u);
    CHECK(gate_controller_busy(&r.ctrl));
    CHECK(r.door.state == GATE_STATE_OPENING);

    CHECK(run_until(&r, idle, gate_settings_max_command_ms(&r.settings)));
    CHECK(r.result == GATE_ERR_NONE);
    if (cmd == GATE_CMD_OPEN) {
        CHECK(r.pulses == 0u);  // the remote opened it
        CHECK(view_open(&r));
    } else {
        CHECK(r.pulses == 1u);  // one pulse from the settled "open"
        CHECK(view_closed(&r));
    }
    CHECK(r.violations == 0u);
}

static void test_command_during_the_departure_lag_of_the_filter_waits(void)
{
    run_command_during_departure_lag(GATE_CMD_OPEN);
    run_command_during_departure_lag(GATE_CMD_CLOSE);
}

// The reed part of a gate task step as gate_task.cpp runs it: the contacts read every step, the filters sampled
// only when the sample clock lets the step through, the steadiness from the filters and this step's contacts.
// A step on the same RTOS tick as the last one is a catch-up step xTaskDelayUntil runs late: its sample is
// skipped.
typedef struct task_mirror {
    reed_filter_t f_closed, f_open;
    reed_sample_clock_t clock;
    door_model_t model;
    gate_controller_t ctrl;
    uint32_t tick;
    uint32_t now;
    unsigned pulses;
} task_mirror_t;

static bool mirror_relay(void *ctx)
{
    ((task_mirror_t *)ctx)->pulses++;
    return true;
}

static void mirror_init(task_mirror_t *t)
{
    *t = (task_mirror_t){.now = 0};
    gate_settings_t s;
    gate_settings_defaults(&s);
    reed_filter_init(&t->f_closed);
    reed_filter_init(&t->f_open);
    reed_sample_clock_init(&t->clock);
    door_model_init(&t->model, &s, at(0));
    gate_controller_init(&t->ctrl, at(0), mirror_relay, t);
    gate_controller_set_settings(&t->ctrl, &s);
}

static void mirror_step(task_mirror_t *t, bool raw_closed, bool raw_open, bool new_tick)
{
    t->now += GATE_STEP_MS;
    t->tick += new_tick ? 1u : 0u;
    const uint32_t now = at(t->now);
    if (reed_sample_due(&t->clock, t->tick, 1u)) {
        (void)reed_filter_sample(&t->f_closed, raw_closed);
        (void)reed_filter_sample(&t->f_open, raw_open);
    }
    if (reed_filter_known(&t->f_closed) && reed_filter_known(&t->f_open)) {
        door_model_on_reeds(&t->model, reed_filter_active(&t->f_closed), reed_filter_active(&t->f_open),
                            reed_filter_steady(&t->f_closed, raw_closed) && reed_filter_steady(&t->f_open, raw_open),
                            now);
    }
    door_model_tick(&t->model, now);
    const door_snapshot_t door = door_model_snapshot(&t->model);
    if (gate_controller_step(&t->ctrl, &door, now)) {
        door_model_on_pulse(&t->model, now);
    }
}

// The door stands settled on "closed"; the magnet leaves exactly on a catch-up step whose sample is skipped. The
// filters still sit on the "closed" edge, but that step's contact is open: neither "open" may pulse into the
// moving door nor "close" end as already there.
static void run_command_on_a_skipped_sample(gate_cmd_t cmd)
{
    task_mirror_t t;
    mirror_init(&t);
    door_snapshot_t settled = door_model_snapshot(&t.model);
    while (!door_snapshot_at_rest(&settled) && t.now < 20000u) {
        mirror_step(&t, true, false, true);
        settled = door_model_snapshot(&t.model);
    }
    CHECK(settled.state == GATE_STATE_CLOSED && settled.settled && door_snapshot_at_rest(&settled));

    gate_controller_command(&t.ctrl, cmd, at(t.now));
    mirror_step(&t, false, false, false);  // the catch-up step: same tick, contact already open
    CHECK(t.pulses == 0u);
    CHECK(gate_controller_busy(&t.ctrl));
    for (unsigned i = 0; i < REED_FILTER_MAX; i++) {  // then on time, the magnet gone
        mirror_step(&t, false, false, true);
    }
    CHECK(t.pulses == 0u);
    CHECK(gate_controller_busy(&t.ctrl));
    CHECK(door_model_snapshot(&t.model).state == GATE_STATE_OPENING);
}

static void test_command_on_a_skipped_sample_with_the_contact_changed_waits(void)
{
    run_command_on_a_skipped_sample(GATE_CMD_OPEN);
    run_command_on_a_skipped_sample(GATE_CMD_CLOSE);
}

int main(void)
{
    const uint32_t starts[2] = {0u, UINT32_MAX - 3000u};
    for (unsigned i = 0; i < 2u; i++) {
        g_t0 = starts[i];
        printf("t0 = %lu\n", (unsigned long)g_t0);
        RUN_TEST(test_scenario_01_commands_from_end_positions);
        RUN_TEST(test_scenario_02_wall_button_shows_in_home_within_2s);
        RUN_TEST(test_scenario_03_opposite_command_waits_for_the_end_of_travel);
        RUN_TEST(test_scenario_04_close_in_pre_move_delay_waits_for_open);
        RUN_TEST(test_scenario_05_obstacle_and_photocell_while_closing);
        RUN_TEST(test_scenario_06_obstacle_while_opening_times_out);
        RUN_TEST(test_scenario_07_commands_from_partial_for_every_next_step);
        RUN_TEST(test_scenario_08_stop_input_gives_no_confirm);
        RUN_TEST(test_scenario_09_delay_autoclose_variants_and_settings_off_by_20_percent);
        RUN_TEST(test_scenario_10_device_reboot_during_travel);
        RUN_TEST(test_scenario_11_drive_power_cut_during_travel);
        RUN_TEST(test_scenario_12_both_reeds_and_cut_line);
        RUN_TEST(test_command_during_the_departure_lag_of_the_filter_waits);
        RUN_TEST(test_command_on_a_skipped_sample_with_the_contact_changed_waits);
        RUN_TEST(test_random_sequences_hold_invariants);
    }
    return MINITEST_RESULT();
}
