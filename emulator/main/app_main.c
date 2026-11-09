/* Bench emulator of the Nice SNA2 board: the same glue as virtual/wokwi/nice-sna2.chip.c on real hardware.
 * A 1 ms task samples PP and the obstacle button, steps the nice_sim model and drives FLASH and the stepper
 * target. The console task reads and reconfigures the model through emu_model_*() under a mutex. */
#include <inttypes.h>
#include <stdio.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "emu_board.h"
#include "emu_logic.h"

#define MODEL_TASK_PRIORITY 10
#define MODEL_TASK_STACK 4096

static nice_sim_t s_sim;
static nice_sim_config_t s_cfg = {.travel_ms = NICE_SIM_DEFAULT_TRAVEL_MS, .chop_hz = 0, .chop_duty_pct = 30};
static StaticSemaphore_t s_lock_storage;
static SemaphoreHandle_t s_lock;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void emu_model_status(emu_status_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->state = nice_sim_state(&s_sim);
    out->position_permille = nice_sim_position_permille(&s_sim);
    out->cfg = s_cfg;
    out->last_closure_ms = nice_sim_last_pp_closure_ms(&s_sim);
    out->always_open_seen = nice_sim_always_open_seen(&s_sim);
    xSemaphoreGive(s_lock);
}

bool emu_model_reconfigure(const nice_sim_config_t *cfg)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool allowed = nice_sim_state(&s_sim) == NICE_SIM_CLOSED;
    if (allowed) {
        s_cfg = *cfg;
        nice_sim_init(&s_sim, &s_cfg, now_ms());
    }
    xSemaphoreGive(s_lock);
    return allowed;
}

static void model_task(void *arg)
{
    (void)arg;
    emu_debounce_t pp;
    emu_debounce_t obstacle;
    emu_debounce_init(&pp, false);
    emu_debounce_init(&obstacle, false);
    bool always_open_reported = false;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, 1);
        const bool pp_changed = emu_debounce_update(&pp, pp_input_contact_closed());
        const bool obstacle_changed = emu_debounce_update(&obstacle, pp_input_obstacle_pressed());

        xSemaphoreTake(s_lock, portMAX_DELAY);
        const uint32_t now = now_ms();
        if (pp_changed) {
            nice_sim_set_pp(&s_sim, emu_debounce_stable(&pp), now);
        }
        if (obstacle_changed && emu_debounce_stable(&obstacle)) {
            nice_sim_obstacle(&s_sim, now);
        }
        nice_sim_tick(&s_sim, now);
        const bool flash_on = nice_sim_flash(&s_sim, now);
        const int32_t target = emu_steps_for_permille(nice_sim_position_permille(&s_sim));
        const uint32_t closure_ms = nice_sim_last_pp_closure_ms(&s_sim);
        const bool always_open = nice_sim_always_open_seen(&s_sim);
        xSemaphoreGive(s_lock);

        flash_out_set(flash_on);
        stepper_set_target(target);

        /* Console output happens outside the lock and only on change. */
        if (pp_changed && !emu_debounce_stable(&pp)) {
            printf("pp_closure_ms=%" PRIu32 "\n", closure_ms);
        }
        if (always_open && !always_open_reported) {
            printf("ALWAYS_OPEN fired: the contact was held for 3 s or longer\n");
        }
        always_open_reported = always_open;
    }
}

void app_main(void)
{
    /* Outputs first: FLASH off and the driver disabled as early as possible. */
    flash_out_init();
    stepper_init();
    pp_input_init();

    s_lock = xSemaphoreCreateMutexStatic(&s_lock_storage);
    nice_sim_init(&s_sim, &s_cfg, now_ms());

    xTaskCreate(model_task, "model", MODEL_TASK_STACK, NULL, MODEL_TASK_PRIORITY, NULL);
    emu_console_start();
    printf("nice emulator ready: travel %" PRIu32 " ms, type help\n", s_cfg.travel_ms);
}
