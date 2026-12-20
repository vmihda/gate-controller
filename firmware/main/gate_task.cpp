#include "gate_task.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <limits>

#include <esp_check.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "clock_ms.h"
#include "door_model.h"
#include "event_store.h"
#include "gate_config.h"
#include "reed_filter.h"
#include "reed_in.h"
#include "relay_out.h"

namespace {

const char *const TAG = "gate_task";

// reed_filter counts samples, so a step must be a whole number of ticks.
static_assert(GATE_STEP_MS * configTICK_RATE_HZ % 1000u == 0u, "GATE_STEP_MS is not a whole number of ticks");
constexpr TickType_t loop_period = pdMS_TO_TICKS(GATE_STEP_MS);
static_assert(loop_period >= 1, "GATE_STEP_MS is shorter than a tick");
static_assert(sizeof(TickType_t) == sizeof(uint32_t), "reed_sample_due takes the tick count as uint32_t");
constexpr uint32_t task_stack_bytes = 4096;
constexpr UBaseType_t command_queue_length = 4;

// The data of EVENT_REED_UNSTABLE (event_store.h).
constexpr int32_t reed_id_closed = 0;
constexpr int32_t reed_id_open = 1;

QueueHandle_t s_commands = nullptr;
gate_state_listener s_listener = nullptr;
gate_settings_t s_start_settings{};  // written before the task is created

// Guards the values below it. The gate task writes s_status and s_page and takes s_new_settings; any task
// reads the first two and writes the last.
portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED;
gate_status_t s_status = {GATE_STATE_UNKNOWN, false, GATE_ERR_NONE, GATE_TARGET_NONE};
web_gate_t s_page{};
gate_settings_t s_new_settings{};
bool s_new_settings_pending = false;

#if CONFIG_GATE_SIM
std::atomic<bool> s_hang_requested{false};
#endif

// The controller starts its pulses through this; ctx is the gate loop's "refused in this step" flag. relay_out
// logs every refusal itself.
bool start_relay_pulse(void *ctx)
{
    const bool started = relay_out_pulse(GATE_PULSE_MS);
    if (!started) {
        *static_cast<bool *>(ctx) = true;
    }
    return started;
}

#if CONFIG_GATE_SIM
[[noreturn]] void hang_with_relay_on()
{
    ESP_LOGW(TAG, "hang: relay pulse %s, watchdogs no longer fed",
             relay_out_pulse(GATE_PULSE_MS) ? "started" : "refused");
    while (true) {
        __asm__ __volatile__("" ::: "memory");  // a busy loop the compiler must keep
    }
}
#endif

class gate_loop {
public:
    void start(const gate_settings_t &settings)
    {
        now_ms_ = clock_ms();
        settings_ = settings;
        reed_filter_init(&closed_);
        reed_filter_init(&open_);
        reed_sample_clock_init(&sample_clock_);
        reed_glitch_init(&closed_glitches_, now_ms_);
        reed_glitch_init(&open_glitches_, now_ms_);
        door_model_init(&model_, &settings_, now_ms_);
        gate_controller_init(&controller_, now_ms_, start_relay_pulse, &pulse_refused_);
        gate_controller_set_settings(&controller_, &settings_);
        door_ = door_model_snapshot(&model_);
        const gate_status_t status = gate_status_make(&door_, &controller_);
        publish(status);
        update_page(status, reed_in_read());
    }

    // The order inside a step is fixed: reeds, model, commands, controller, then a pulse it started goes to
    // the model in the same step, so the status published below already shows OPENING or CLOSING.
    void step()
    {
        now_ms_ = clock_ms();
        take_new_settings();

        const reed_levels raw = reed_in_read();
        // xTaskDelayUntil runs the steps a late task missed back to back; the filters count only one sample per
        // loop period, or such a burst would shorten REED_STABLE_MS. Ticks, not clock_ms: steps start on a tick,
        // so on time they are exactly one period apart.
        const bool sample_due = reed_sample_due(&sample_clock_, xTaskGetTickCount(), loop_period);
        const reed_event_t closed_event =
            sample_due ? sample(&closed_, raw.closed_active, EVENT_REED_CLOSED) : REED_EVENT_NONE;
        const reed_event_t open_event = sample_due ? sample(&open_, raw.open_active, EVENT_REED_OPEN) : REED_EVENT_NONE;
        // Steadiness takes this step's readings too: on a skipped sample the filters have not seen a contact
        // that already changed.
        if (reed_filter_known(&closed_) && reed_filter_known(&open_)) {
            const bool steady =
                reed_filter_steady(&closed_, raw.closed_active) && reed_filter_steady(&open_, raw.open_active);
            door_model_on_reeds(&model_, reed_filter_active(&closed_), reed_filter_active(&open_), steady, now_ms_);
        }
        door_model_tick(&model_, now_ms_);
        door_snapshot_t door = door_model_snapshot(&model_);

        // Deviations count only while the door stands by the model: a slow magnet at the edge of its zone
        // dips during a travel, and a dip right after an arrival falls inside the settle time.
        if (door_snapshot_at_rest(&door)) {
            count_deviation(closed_event, &closed_glitches_, reed_id_closed);
            count_deviation(open_event, &open_glitches_, reed_id_open);
        }
        log_door_changes(door);

        const bool command_taken = take_commands();
#if CONFIG_GATE_SIM
        if (s_hang_requested.load()) {
            hang_with_relay_on();
        }
#endif

        // Busy here means busy before the step or a command taken in this step.
        const bool busy_before = gate_controller_busy(&controller_);
        pulse_refused_ = false;
        if (gate_controller_step(&controller_, &door, now_ms_)) {
            door_model_on_pulse(&model_, now_ms_);
            door = door_model_snapshot(&model_);
            event_store_add(EVENT_PULSE, 1);
            refusal_logged_ = false;
        } else if (pulse_refused_ && !refusal_logged_) {
            // A refused pulse is asked for again every step while the door stands: one event per run.
            event_store_add(EVENT_PULSE, 0);
            refusal_logged_ = true;
        }

        const gate_status_t status = gate_status_make(&door, &controller_);
        if (busy_before && !status.busy) {
            event_store_add(EVENT_COMMAND_END, status.error);  // a command done without a pulse too
        }
        if (gate_status_publish_due(&published_, &status, command_taken)) {
            publish(status);
        }
        door_ = door;
        update_page(status, raw);
    }

private:
    void take_new_settings()
    {
        taskENTER_CRITICAL(&s_status_lock);
        const bool pending = s_new_settings_pending;
        const gate_settings_t settings = s_new_settings;
        s_new_settings_pending = false;
        taskEXIT_CRITICAL(&s_status_lock);
        if (pending) {
            settings_ = settings;
            door_model_set_settings(&model_, &settings_);
            gate_controller_set_settings(&controller_, &settings_);
        }
    }

    reed_event_t sample(reed_filter_t *filter, bool raw_active, event_kind_t changed_kind)
    {
        const reed_event_t event = reed_filter_sample(filter, raw_active);
        if (event == REED_EVENT_CHANGED) {
            event_store_add(changed_kind, reed_filter_active(filter) ? 1 : 0);
        }
        return event;
    }

    void count_deviation(reed_event_t event, reed_glitch_window_t *window, int32_t reed_id)
    {
        if (event == REED_EVENT_DEVIATION && reed_glitch_add(window, now_ms_)) {
            ESP_LOGW(TAG, "%s reed unstable: more than %u deviations in a minute",
                     reed_id == reed_id_closed ? "closed" : "open", REED_UNSTABLE_PER_MIN);
            event_store_add(EVENT_REED_UNSTABLE, reed_id);
        }
    }

    // FAULT entry and exit, and a travel longer than its setting, against the previous step's snapshot.
    // A pulse changes neither, so the snapshot before it is enough.
    void log_door_changes(const door_snapshot_t &door)
    {
        const bool fault = door.state == GATE_STATE_FAULT;
        if (fault != (door_.state == GATE_STATE_FAULT)) {
            ESP_LOGW(TAG, "%s FAULT", fault ? "entered" : "left");
            event_store_add(fault ? EVENT_FAULT_ENTER : EVENT_FAULT_EXIT, 0);
        }
        if (door.travels != door_.travels) {
            // `travels` grows on the arrival, so the state is the end the door came to.
            const bool opening = door.state == GATE_STATE_OPEN;
            const uint32_t travel_ms = opening ? door.open_travel_ms : door.close_travel_ms;
            if (gate_settings_travel_over(&settings_, opening, travel_ms)) {
                const auto magnitude = static_cast<int32_t>(
                    std::min<uint32_t>(travel_ms, std::numeric_limits<int32_t>::max()));
                event_store_add(EVENT_TRAVEL_OVER_SETTING, opening ? magnitude : -magnitude);
            }
        }
    }

    // True when at least one command was taken.
    bool take_commands()
    {
        bool taken = false;
        gate_cmd_t cmd{};
        while (xQueueReceive(s_commands, &cmd, 0) == pdTRUE) {
            gate_controller_command(&controller_, cmd, now_ms_);
            event_store_add(EVENT_COMMAND, cmd);
            refusal_logged_ = false;
            taken = true;
        }
        return taken;
    }

    // The listener runs outside the lock.
    void publish(const gate_status_t &status)
    {
        published_ = status;
        taskENTER_CRITICAL(&s_status_lock);
        s_status = status;
        taskEXIT_CRITICAL(&s_status_lock);
        s_listener(status);
    }

    // The glitch windows are read here, on the gate task's own clock: an earlier time would clear them.
    void update_page(const gate_status_t &status, const reed_levels &raw)
    {
        web_gate_t page{};
        page.status = status;
        page.settled = door_.settled;
        page.closed = reed_view(closed_, raw.closed_active, &closed_glitches_);
        page.open = reed_view(open_, raw.open_active, &open_glitches_);
        page.open_travel_ms = door_.open_travel_ms;
        page.close_travel_ms = door_.close_travel_ms;
        page.depart_ms = door_.depart_ms;
        taskENTER_CRITICAL(&s_status_lock);
        s_page = page;
        taskEXIT_CRITICAL(&s_status_lock);
    }

    web_reed_t reed_view(const reed_filter_t &filter, bool raw_active, reed_glitch_window_t *window)
    {
        return {raw_active, reed_filter_known(&filter), reed_filter_active(&filter),
                reed_glitch_count(window, now_ms_)};
    }

    uint32_t now_ms_ = 0;  // this step's time, for every module
    gate_settings_t settings_{};
    reed_filter_t closed_{}, open_{};
    reed_sample_clock_t sample_clock_{};
    reed_glitch_window_t closed_glitches_{}, open_glitches_{};
    door_model_t model_{};
    door_snapshot_t door_{};  // the snapshot published at the end of the last step
    gate_controller_t controller_{};
    gate_status_t published_{};
    bool pulse_refused_ = false;   // set by start_relay_pulse during this step's controller step
    bool refusal_logged_ = false;  // EVENT_PULSE 0 written for the current run of refusals
};

void gate_task(void *)
{
    ESP_ERROR_CHECK(relay_out_watch_this_task());
    gate_loop loop;
    loop.start(s_start_settings);
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        relay_out_feed_watchdogs();
        loop.step();
        xTaskDelayUntil(&wake, loop_period);
    }
}

}  // namespace

esp_err_t gate_task_start(gate_state_listener on_change, const gate_settings_t &settings)
{
    ESP_RETURN_ON_FALSE(on_change != nullptr, ESP_ERR_INVALID_ARG, TAG, "listener");
    s_listener = on_change;
    s_start_settings = settings;
    s_commands = xQueueCreate(command_queue_length, sizeof(gate_cmd_t));
    ESP_RETURN_ON_FALSE(s_commands != nullptr, ESP_ERR_NO_MEM, TAG, "command queue");
    return xTaskCreate(gate_task, "gate", task_stack_bytes, nullptr, gate_task_priority, nullptr) == pdPASS
               ? ESP_OK
               : ESP_ERR_NO_MEM;
}

bool gate_task_command(gate_cmd_t cmd)
{
    if (gate_task_status().state == GATE_STATE_FAULT) {
        ESP_LOGW(TAG, "reed sensors in FAULT, command dropped");
        return false;
    }
    if (s_commands == nullptr || xQueueSend(s_commands, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "gate task not running or busy, command dropped");
        return false;
    }
    return true;
}

gate_status_t gate_task_status()
{
    taskENTER_CRITICAL(&s_status_lock);
    const gate_status_t status = s_status;
    taskEXIT_CRITICAL(&s_status_lock);
    return status;
}

void gate_task_set_settings(const gate_settings_t &settings)
{
    taskENTER_CRITICAL(&s_status_lock);
    s_new_settings = settings;
    s_new_settings_pending = true;
    taskEXIT_CRITICAL(&s_status_lock);
}

web_gate_t gate_task_page_snapshot()
{
    taskENTER_CRITICAL(&s_status_lock);
    const web_gate_t page = s_page;
    taskEXIT_CRITICAL(&s_status_lock);
    return page;
}

#if CONFIG_GATE_SIM
void gate_task_hang_with_relay_on()
{
    s_hang_requested.store(true);
}
#endif
