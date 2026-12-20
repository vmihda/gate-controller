/* Bench emulator of the LG-800 drive. A 1 ms task samples SBS and the two buttons, steps the lg_sim model and
 * drives the two reed outputs from it. The console task reads and changes the model through the emu_model_*
 * functions under a mutex; lines the task prints go through a queue to a printer task. */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "emu_board.h"
#include "emu_logic.h"

#define MODEL_TASK_PRIORITY 10
#define MODEL_TASK_STACK 4096
#define PRINT_TASK_PRIORITY 3  /* above the console REPL (2), far below the model task */
#define PRINT_TASK_STACK 3072
#define PRINT_QUEUE_LEN 16
/* A glitch line is printed at most this often; the count in `status` stays exact. */
#define GLITCH_PRINT_MIN_INTERVAL_MS 200u

typedef enum { PRINT_CLOSURE, PRINT_GLITCH } print_kind_t;

typedef struct {
    print_kind_t kind;
    uint32_t value_ms;
} print_event_t;

static StaticSemaphore_t s_lock_storage;
static SemaphoreHandle_t s_lock;
static lg_sim_t s_sim;             /* guarded by s_lock */
static emu_glitch_t s_glitch;      /* guarded by s_lock */
static uint32_t s_dropped_prints;  /* guarded by s_lock */
static QueueHandle_t s_print_queue;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void emu_model_status(emu_status_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const lg_sim_oracle_t oracle = lg_sim_oracle(&s_sim);
    out->powered = s_sim.phase != LG_PHASE_OFF;
    out->stop_active = s_sim.stop_active;
    out->photocell_blocked = s_sim.photocell_blocked;
    out->moving = lg_sim_moving(&s_sim);
    out->reed_fault = s_sim.reed_fault;
    out->position_permille = lg_sim_position_permille(&s_sim);
    out->reed_closed = lg_sim_reed_closed(&s_sim);
    out->reed_open = lg_sim_reed_open(&s_sim);
    out->closures = oracle.closures;
    out->last_closure_ms = oracle.last_closure_ms;
    out->longest_closure_ms = oracle.longest_closure_ms;
    out->closure_over_1500 = oracle.closure_over_1500_seen;
    out->pulses_while_moving = oracle.pulses_while_moving;
    out->sbs_edges = sbs_input_edge_count();
    out->glitch_count = emu_glitch_count(&s_glitch);
    out->dropped_prints = s_dropped_prints;
    xSemaphoreGive(s_lock);
}

void emu_model_get_config(lg_sim_config_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_sim.cfg;
    xSemaphoreGive(s_lock);
}

bool emu_model_apply_config(const lg_sim_config_t *cfg)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool allowed = !lg_sim_moving(&s_sim);
    if (allowed) {
        s_sim.cfg = *cfg;
    }
    xSemaphoreGive(s_lock);
    return allowed;
}

void emu_model_set_stop(bool active)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    lg_sim_set_stop_input(&s_sim, active, now_ms());
    xSemaphoreGive(s_lock);
}

void emu_model_set_power(bool on)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    lg_sim_set_power(&s_sim, on, now_ms());
    xSemaphoreGive(s_lock);
}

void emu_model_set_reed_fault(lg_reed_fault_t fault)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    lg_sim_set_reed_fault(&s_sim, fault);
    xSemaphoreGive(s_lock);
}

/* Lines go through a queue to a printer task, so a console write that blocks (UART FIFO full while the REPL
 * prints) never stalls the 1 ms task. Each line starts on its own line, never glued after the prompt. */
static void print_task(void *arg)
{
    (void)arg;
    for (;;) {
        print_event_t event;
        if (xQueueReceive(s_print_queue, &event, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        switch (event.kind) {
        case PRINT_CLOSURE:
            printf("\nsbs_closure_ms=%" PRIu32 "\n", event.value_ms);
            break;
        case PRINT_GLITCH:
            printf("\nsbs_glitch_ms=%" PRIu32 "\n", event.value_ms);
            break;
        }
    }
}

/* Called with s_lock held. Never blocks; a full queue is counted. */
static void post_print(print_kind_t kind, uint32_t value_ms)
{
    const print_event_t event = {.kind = kind, .value_ms = value_ms};
    if (xQueueSend(s_print_queue, &event, 0) != pdTRUE) {
        s_dropped_prints++;
    }
}

static void model_task(void *arg)
{
    (void)arg;
    emu_debounce_t sbs;
    emu_debounce_t obstacle;
    emu_debounce_t photocell;
    emu_debounce_init(&sbs, false);
    emu_debounce_init(&obstacle, false);
    emu_debounce_init(&photocell, false);
    uint32_t last_glitch_print_ms = 0;
    bool glitch_printed_once = false;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        if (xTaskDelayUntil(&wake, 1) != pdTRUE) {
            wake = xTaskGetTickCount();  /* woke late: resync instead of catching up with back-to-back samples */
        }
        const bool sbs_raw = sbs_input_contact_closed();
        const bool sbs_changed = emu_debounce_update(&sbs, sbs_raw);
        const bool obstacle_changed = emu_debounce_update(&obstacle, obstacle_button_pressed());
        const bool photocell_changed = emu_debounce_update(&photocell, photocell_button_pressed());

        xSemaphoreTake(s_lock, portMAX_DELAY);
        const uint32_t now = now_ms();
        if (sbs_changed) {
            lg_sim_set_sbs(&s_sim, emu_debounce_stable(&sbs), now);
            if (!emu_debounce_stable(&sbs)) {
                post_print(PRINT_CLOSURE, lg_sim_oracle(&s_sim).last_closure_ms);
            }
        }
        if (obstacle_changed && emu_debounce_stable(&obstacle)) {
            lg_sim_obstacle(&s_sim, now);
        }
        if (photocell_changed) {
            lg_sim_set_photocell(&s_sim, emu_debounce_stable(&photocell), now);
        }
        lg_sim_tick(&s_sim, now);
        reed_out_set(lg_sim_reed_closed(&s_sim), lg_sim_reed_open(&s_sim));

        const uint32_t glitch_ms = emu_glitch_update(&s_glitch, sbs_raw, emu_debounce_stable(&sbs));
        if (glitch_ms > 0 &&
            (!glitch_printed_once || now - last_glitch_print_ms >= GLITCH_PRINT_MIN_INTERVAL_MS)) {
            glitch_printed_once = true;
            last_glitch_print_ms = now;
            post_print(PRINT_GLITCH, glitch_ms);
        }
        xSemaphoreGive(s_lock);
    }
}

void app_main(void)
{
    reed_out_init();
    sbs_input_init();

    s_lock = xSemaphoreCreateMutexStatic(&s_lock_storage);
    s_print_queue = xQueueCreate(PRINT_QUEUE_LEN, sizeof(print_event_t));
    emu_glitch_init(&s_glitch);
    lg_sim_config_t cfg;
    lg_sim_default_config(&cfg);
    lg_sim_init(&s_sim, &cfg, 0, now_ms());  /* powered, standing closed */

    const bool tasks_ok = s_print_queue != NULL &&
                          xTaskCreate(print_task, "print", PRINT_TASK_STACK, NULL, PRINT_TASK_PRIORITY, NULL) == pdPASS &&
                          xTaskCreate(model_task, "model", MODEL_TASK_STACK, NULL, MODEL_TASK_PRIORITY, NULL) == pdPASS;
    if (!tasks_ok) {
        printf("FATAL: cannot start the model tasks (out of memory)\n");
        abort();
    }
    emu_console_start();
    printf("emulator ready, type help\n");
}
