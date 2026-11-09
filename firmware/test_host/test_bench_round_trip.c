/* End-to-end bench test: the Nice model, the FLASH decoder and the command controller in one 1 ms loop. */
/* The decoder is fed every raw FLASH edge, the decoder and the controller tick every 10 ms, and a pulse */
/* requested by the controller closes the Step-by-step contact for GATE_PULSE_MS. */
#include <stdbool.h>
#include <stdint.h>

#include "flash_decoder.h"
#include "gate_config.h"
#include "gate_controller.h"
#include "minitest.h"
#include "nice_sim.h"

#define MAX_PULSES_LOGGED 16u
#define SETTLE_MS 2000u
#define COMMAND_LIMIT_MS 90000u
#define START_MS 5000u
#define NEAR_WRAP_START_MS (UINT32_MAX - 20000u)

typedef struct {
    nice_sim_t nice;
    flash_decoder_t decoder;
    gate_controller_t controller;
    uint32_t now;
    uint32_t steps;  /* 1 ms steps done: the 10 ms cadence must not depend on the wrapping clock */
    bool flash_level;
    bool relay_closed;
    uint32_t relay_end_ms;
    uint32_t pulse_starts[MAX_PULSES_LOGGED];
    uint32_t pulse_count;
    uint32_t min_pulse_spacing_ms;  /* smallest distance between two pulse starts, UINT32_MAX if fewer than two */
} bench_t;

static void bench_init(bench_t *b, uint16_t chop_hz, uint8_t chop_duty_pct, uint32_t start_ms)
{
    const nice_sim_config_t cfg = {.travel_ms = 15000u, .chop_hz = chop_hz, .chop_duty_pct = chop_duty_pct};
    *b = (bench_t){.now = start_ms, .min_pulse_spacing_ms = UINT32_MAX};
    nice_sim_init(&b->nice, &cfg, b->now);
    flash_decoder_init(&b->decoder, b->now);
    b->flash_level = nice_sim_flash(&b->nice, b->now);
    flash_decoder_on_level(&b->decoder, b->flash_level, b->now);  /* seed, see flash_decoder.h */
    gate_controller_init(&b->controller, b->now);
}

static void start_pulse(bench_t *b)
{
    if (b->pulse_count > 0u) {
        const uint32_t spacing = b->now - b->pulse_starts[b->pulse_count - 1u];
        if (spacing < b->min_pulse_spacing_ms) {
            b->min_pulse_spacing_ms = spacing;
        }
    }
    if (b->pulse_count < MAX_PULSES_LOGGED) {
        b->pulse_starts[b->pulse_count] = b->now;
    }
    b->pulse_count++;
    b->relay_closed = true;
    b->relay_end_ms = b->now + GATE_PULSE_MS;
    nice_sim_set_pp(&b->nice, true, b->now);
}

static void bench_step_1ms(bench_t *b)
{
    b->now++;
    b->steps++;
    if (b->relay_closed && (int32_t)(b->now - b->relay_end_ms) >= 0) {
        b->relay_closed = false;
        nice_sim_set_pp(&b->nice, false, b->now);
    }
    nice_sim_tick(&b->nice, b->now);
    const bool level = nice_sim_flash(&b->nice, b->now);
    if (level != b->flash_level) {
        b->flash_level = level;
        flash_decoder_on_level(&b->decoder, level, b->now);
    }
    if (b->steps % 10u == 0u) {
        flash_decoder_tick(&b->decoder, b->now);
        if (gate_controller_step(&b->controller, flash_decoder_state(&b->decoder),
                                 flash_decoder_last_motion(&b->decoder), b->now)) {
            start_pulse(b);
        }
    }
}

static void bench_run(bench_t *b, uint32_t duration_ms)
{
    for (uint32_t i = 0; i < duration_ms; i++) {
        bench_step_1ms(b);
    }
}

/* A press of the wall button: it closes the same contact as the relay. */
static void wall_press(bench_t *b, uint32_t hold_ms)
{
    nice_sim_set_pp(&b->nice, true, b->now);
    bench_run(b, hold_ms);
    nice_sim_set_pp(&b->nice, false, b->now);
}

typedef struct {
    bool press;
    uint32_t run_ms;
} setup_step_t;

typedef struct {
    const char *name;
    setup_step_t steps[5];
    uint32_t step_count;
    bool stopped_midway;  /* OPEN leaves such a gate alone: stopped midway counts as open (spec, commands) */
} start_pose_t;

/* Poses reached with the wall button only: the controller is idle while they are set up. */
static const start_pose_t POSES[] = {
    {"closed", {{false, 0}}, 0, false},
    {"opening", {{true, 5000}}, 1, false},
    {"fully open", {{true, 16000}}, 1, false},
    {"stopped after opening", {{true, 5000}, {true, 3000}}, 2, true},
    {"closing", {{true, 16000}, {true, 5000}}, 2, false},
    {"stopped after closing", {{true, 16000}, {true, 5000}, {true, 3000}}, 3, true},
};

static void set_up_pose(bench_t *b, const start_pose_t *pose)
{
    bench_run(b, SETTLE_MS);
    for (uint32_t i = 0; i < pose->step_count; i++) {
        wall_press(b, 200);
        bench_run(b, pose->steps[i].run_ms);
    }
}

/* Runs until the controller finishes and the gate stops moving. */
static void run_command(bench_t *b, gate_cmd_t cmd)
{
    gate_controller_command(&b->controller, cmd, b->now);
    uint32_t waited = 0;
    while (waited < COMMAND_LIMIT_MS) {
        bench_run(b, 10);
        waited += 10;
        const nice_sim_state_t state = nice_sim_state(&b->nice);
        if (!gate_controller_busy(&b->controller) && (state == NICE_SIM_CLOSED || state == NICE_SIM_STOPPED)) {
            break;
        }
    }
    bench_run(b, 2000);  /* let the decoder see the final steady level */
}

/* run_command, with the same command sent again every repeat_ms for the first REPEAT_FOR_MS: Home may resend
 * a command once Wi-Fi is back, while the first one still runs. */
#define REPEAT_FOR_MS 20000u
static void run_repeated_command(bench_t *b, gate_cmd_t cmd, uint32_t repeat_ms)
{
    gate_controller_command(&b->controller, cmd, b->now);
    uint32_t waited = 0;
    while (waited < COMMAND_LIMIT_MS) {
        bench_run(b, 10);
        waited += 10;
        if (waited < REPEAT_FOR_MS && waited % repeat_ms == 0u) {
            gate_controller_command(&b->controller, cmd, b->now);
        }
        const nice_sim_state_t state = nice_sim_state(&b->nice);
        if (waited >= REPEAT_FOR_MS && !gate_controller_busy(&b->controller) &&
            (state == NICE_SIM_CLOSED || state == NICE_SIM_STOPPED)) {
            break;
        }
    }
    bench_run(b, 2000);
}

static void check_common_invariants(const bench_t *b)
{
    CHECK(!nice_sim_always_open_seen(&b->nice));
    CHECK(b->min_pulse_spacing_ms == UINT32_MAX || b->min_pulse_spacing_ms >= GATE_PULSE_MS + GATE_PULSE_GAP_MS);
    CHECK(b->pulse_count <= GATE_MAX_PULSES);
    CHECK(nice_sim_last_pp_closure_ms(&b->nice) == GATE_PULSE_MS || b->pulse_count == 0u);
}

static void check_final(const bench_t *b, gate_cmd_t cmd, bool left_alone, int32_t position_before)
{
    if (left_alone) {
        CHECK(nice_sim_position_permille(&b->nice) == position_before);
        CHECK(flash_decoder_state(&b->decoder) == GATE_STATE_NOT_CLOSED);
        CHECK(b->pulse_count == 0u);
    } else if (cmd == GATE_CMD_OPEN) {
        CHECK(nice_sim_position_permille(&b->nice) == 1000);
        CHECK(flash_decoder_state(&b->decoder) == GATE_STATE_NOT_CLOSED);
    } else {
        CHECK(nice_sim_position_permille(&b->nice) == 0);
        CHECK(flash_decoder_state(&b->decoder) == GATE_STATE_CLOSED);
    }
    CHECK(gate_controller_last_error(&b->controller) == GATE_ERR_NONE);
    CHECK(!gate_controller_busy(&b->controller));
    check_common_invariants(b);
}

static void run_every_pose(gate_cmd_t cmd, uint16_t chop_hz, uint8_t chop_duty_pct, uint32_t start_ms)
{
    for (uint32_t i = 0; i < sizeof POSES / sizeof POSES[0]; i++) {
        bench_t b;
        bench_init(&b, chop_hz, chop_duty_pct, start_ms);
        set_up_pose(&b, &POSES[i]);
        const int32_t position_before = nice_sim_position_permille(&b.nice);
        run_command(&b, cmd);

        const int failures_before = minitest_failures;
        check_final(&b, cmd, cmd == GATE_CMD_OPEN && POSES[i].stopped_midway, position_before);
        if (minitest_failures != failures_before) {  /* name the scenario that failed */
            printf("  pose: %s, cmd %s, chop %u Hz, pulses %u, error %d, position %d\n", POSES[i].name,
                   cmd == GATE_CMD_OPEN ? "open" : "close", (unsigned)chop_hz, (unsigned)b.pulse_count,
                   (int)gate_controller_last_error(&b.controller), (int)nice_sim_position_permille(&b.nice));
        }
    }
}

static void test_open_from_every_pose(void) { run_every_pose(GATE_CMD_OPEN, 0, 0, START_MS); }

static void test_close_from_every_pose(void) { run_every_pose(GATE_CMD_CLOSE, 0, 0, START_MS); }

/* Chopping inside the supported envelope: 100 Hz / 30 % and the corner 50 Hz / 50 %. */
static void test_chopped_flash_open_and_close(void)
{
    run_every_pose(GATE_CMD_OPEN, 100, 30, START_MS);
    run_every_pose(GATE_CMD_CLOSE, 100, 30, START_MS);
    run_every_pose(GATE_CMD_OPEN, 50, 50, START_MS);
    run_every_pose(GATE_CMD_CLOSE, 50, 50, START_MS);
}

/* Margin check outside the supported envelope (spec: chopping from 50 Hz): documents the headroom only. */
static void test_chopped_flash_margin_50hz_30pct(void) { run_every_pose(GATE_CMD_CLOSE, 50, 30, START_MS); }

/* The setups and commands run across the 32-bit wrap of the millisecond clock. */
static void test_clock_wrap_open_and_close(void)
{
    run_every_pose(GATE_CMD_OPEN, 100, 30, NEAR_WRAP_START_MS);
    run_every_pose(GATE_CMD_CLOSE, 100, 30, NEAR_WRAP_START_MS);
}

static void test_obstacle_during_close_is_not_retried(void)
{
    bench_t b;
    bench_init(&b, 0, 0, START_MS);
    bench_run(&b, SETTLE_MS);
    wall_press(&b, 200);
    bench_run(&b, 16000);  /* fully open */

    gate_controller_command(&b.controller, GATE_CMD_CLOSE, b.now);
    bench_run(&b, 4000);
    CHECK(nice_sim_state(&b.nice) == NICE_SIM_CLOSING);
    const uint32_t pulses_before = b.pulse_count;
    CHECK(pulses_before == 1u);

    nice_sim_obstacle(&b.nice, b.now);
    CHECK(nice_sim_state(&b.nice) == NICE_SIM_REVERSING);
    bench_run(&b, 20000);

    CHECK(b.pulse_count == pulses_before);  /* no pulse once the reversal started */
    CHECK(nice_sim_state(&b.nice) == NICE_SIM_STOPPED);
    CHECK(nice_sim_position_permille(&b.nice) > 0 && nice_sim_position_permille(&b.nice) < 1000);
    CHECK(flash_decoder_state(&b.decoder) == GATE_STATE_NOT_CLOSED);
    const gate_error_t error = gate_controller_last_error(&b.controller);
    CHECK(error == GATE_ERR_OBSTACLE || error == GATE_ERR_UNEXPECTED_STOP);
    CHECK(!gate_controller_busy(&b.controller));
    check_common_invariants(&b);
}

/* A command sent again while it runs never adds a pulse, from any pose and at any moment of the run. */
static void test_repeated_command_adds_no_pulse(void)
{
    static const uint32_t REPEAT_MS[] = {250u, 700u, 1300u};
    static const gate_cmd_t CMDS[] = {GATE_CMD_OPEN, GATE_CMD_CLOSE};
    for (uint32_t c = 0; c < sizeof CMDS / sizeof CMDS[0]; c++) {
        for (uint32_t i = 0; i < sizeof POSES / sizeof POSES[0]; i++) {
            bench_t once;
            bench_init(&once, 0, 0, START_MS);
            set_up_pose(&once, &POSES[i]);
            run_command(&once, CMDS[c]);
            for (uint32_t r = 0; r < sizeof REPEAT_MS / sizeof REPEAT_MS[0]; r++) {
                bench_t b;
                bench_init(&b, 0, 0, NEAR_WRAP_START_MS);
                set_up_pose(&b, &POSES[i]);
                run_repeated_command(&b, CMDS[c], REPEAT_MS[r]);

                const int failures_before = minitest_failures;
                CHECK(b.pulse_count <= once.pulse_count);
                CHECK(gate_controller_last_error(&b.controller) == GATE_ERR_NONE);
                check_common_invariants(&b);
                if (minitest_failures != failures_before) {
                    printf("  pose: %s, cmd %s, repeat every %u ms, pulses %u (once: %u), error %d\n", POSES[i].name,
                           CMDS[c] == GATE_CMD_OPEN ? "open" : "close", (unsigned)REPEAT_MS[r],
                           (unsigned)b.pulse_count, (unsigned)once.pulse_count,
                           (int)gate_controller_last_error(&b.controller));
                }
            }
        }
    }
}

static void test_wall_button_is_followed_by_the_decoder(void)
{
    bench_t b;
    bench_init(&b, 0, 0, START_MS);
    bench_run(&b, SETTLE_MS);
    wall_press(&b, 200);
    bench_run(&b, 2000);
    CHECK(flash_decoder_state(&b.decoder) == GATE_STATE_OPENING);
    bench_run(&b, 16000);
    CHECK(flash_decoder_state(&b.decoder) == GATE_STATE_NOT_CLOSED);
    CHECK(nice_sim_position_permille(&b.nice) == 1000);

    wall_press(&b, 200);
    bench_run(&b, 2000);
    CHECK(flash_decoder_state(&b.decoder) == GATE_STATE_CLOSING);
    wall_press(&b, 200);  /* the user stops the gate halfway */
    bench_run(&b, 2000);
    CHECK(flash_decoder_state(&b.decoder) == GATE_STATE_NOT_CLOSED);
    CHECK(b.pulse_count == 0u);
    CHECK(!nice_sim_always_open_seen(&b.nice));
}

static void test_wall_button_stops_a_close_in_progress(void)
{
    bench_t b;
    bench_init(&b, 0, 0, START_MS);
    bench_run(&b, SETTLE_MS);
    wall_press(&b, 200);
    bench_run(&b, 16000);

    gate_controller_command(&b.controller, GATE_CMD_CLOSE, b.now);
    bench_run(&b, 5000);
    CHECK(nice_sim_state(&b.nice) == NICE_SIM_CLOSING);
    const uint32_t pulses_before = b.pulse_count;
    wall_press(&b, 200);
    bench_run(&b, 10000);

    CHECK(b.pulse_count == pulses_before);
    CHECK(nice_sim_state(&b.nice) == NICE_SIM_STOPPED);
    CHECK(gate_controller_last_error(&b.controller) == GATE_ERR_UNEXPECTED_STOP);
    CHECK(!nice_sim_always_open_seen(&b.nice));
}

int main(void)
{
    RUN_TEST(test_open_from_every_pose);
    RUN_TEST(test_close_from_every_pose);
    RUN_TEST(test_chopped_flash_open_and_close);
    RUN_TEST(test_chopped_flash_margin_50hz_30pct);
    RUN_TEST(test_clock_wrap_open_and_close);
    RUN_TEST(test_obstacle_during_close_is_not_retried);
    RUN_TEST(test_repeated_command_adds_no_pulse);
    RUN_TEST(test_wall_button_is_followed_by_the_decoder);
    RUN_TEST(test_wall_button_stops_a_close_in_progress);
    return MINITEST_RESULT();
}
