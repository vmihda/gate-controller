#include "demo_gate.h"

#include <cstdint>

#include <esp_log.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>

#include "clock_ms.h"
#include "gate_config.h"
#include "gate_settings.h"
#include "lg_sim.h"
#include "pulse_spacing.h"
#include "reed_in.h"
#include "relay_out.h"

namespace {

const char *const TAG = "demo_gate";

constexpr uint32_t wall_press_ms = 200;
// The longest pulse relay_out accepts: one RMT symbol half, 0x7FFF ticks of 25 us.
constexpr uint32_t max_pulse_ms = 819;

// The model is advanced by whoever calls in: the gate task every 10 ms, the button and console tasks on an
// event. Each call reads the clock inside the lock, so the model never sees time go backwards.
portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
lg_sim_t s_sim{};
pulse_spacing_t s_spacing{};
bool s_contact_closed = false;  // the SBS input, from the relay pulse or the wall button
uint32_t s_contact_since_ms = 0;
uint32_t s_contact_hold_ms = 0;

// Holds s_lock for its scope.
class critical_section {
public:
    critical_section() { taskENTER_CRITICAL(&s_lock); }
    ~critical_section() { taskEXIT_CRITICAL(&s_lock); }
    critical_section(const critical_section &) = delete;
    critical_section &operator=(const critical_section &) = delete;
};

// Under s_lock: releases the contact once its hold time is over, then moves the model to now.
uint32_t advance()
{
    const uint32_t now_ms = clock_ms();
    if (s_contact_closed && now_ms - s_contact_since_ms >= s_contact_hold_ms) {
        lg_sim_set_sbs(&s_sim, false, now_ms);
        s_contact_closed = false;
    }
    lg_sim_tick(&s_sim, now_ms);
    return now_ms;
}

// False when the contact is already closed.
bool close_contact(uint32_t hold_ms)
{
    const critical_section lock;
    const uint32_t now_ms = advance();
    if (s_contact_closed) {
        return false;
    }
    lg_sim_set_sbs(&s_sim, true, now_ms);
    s_contact_closed = true;
    s_contact_since_ms = now_ms;
    s_contact_hold_ms = hold_ms;
    return true;
}

}  // namespace

// --- relay_out.h on the model ---

// The first init in app_main, so the model starts here: closed, with the demo travel times and delay.
esp_err_t relay_out_init()
{
    gate_settings_t settings{};
    gate_settings_demo_defaults(&settings);
    lg_sim_config_t config{};
    lg_sim_default_config(&config);
    config.open_ms = uint32_t{settings.open_s} * 1000u;
    config.close_ms = uint32_t{settings.close_s} * 1000u;
    config.delay_ms = uint32_t{settings.delay_s} * 1000u;

    {
        const critical_section lock;
        lg_sim_init(&s_sim, &config, 0, clock_ms());
        pulse_spacing_init(&s_spacing);
        s_contact_closed = false;
    }
    // Logged outside the critical section: the console write blocks and must not run with interrupts masked.
    ESP_LOGW(TAG, "demo build: the gate is simulated, no relay output and no reed inputs");
    return ESP_OK;
}

// Same 1 s task watchdog subscription as relay_out (sdkconfig.defaults); there is no relay, so no RTC
// watchdog backstop is armed.
esp_err_t relay_out_watch_this_task()
{
    return esp_task_wdt_add(nullptr);
}

void relay_out_feed_watchdogs()
{
    esp_task_wdt_reset();
}

// Refusals like relay_out's: no zero-length or overlong pulse, none while the contact is closed, none
// less than GATE_PULSE_SPACING_MS after the start of the previous one.
bool relay_out_pulse(uint32_t ms)
{
    if (ms == 0 || ms > max_pulse_ms) {
        return false;
    }
    if (!pulse_spacing_allows(&s_spacing, clock_ms())) {
        return false;
    }
    if (!close_contact(ms)) {
        return false;
    }
    pulse_spacing_started(&s_spacing, clock_ms());
    return true;
}

// --- reed_in.h on the model ---

esp_err_t reed_in_init()
{
    return ESP_OK;  // no reed inputs in the demo build; the model is started by relay_out_init
}

reed_levels reed_in_read()
{
    const critical_section lock;
    advance();
    return {lg_sim_reed_closed(&s_sim), lg_sim_reed_open(&s_sim)};
}

// --- demo_gate.h ---

void demo_gate_press_wall_button()
{
    if (!close_contact(wall_press_ms)) {
        ESP_LOGW(TAG, "wall button: the contact is already closed");
    }
}

void demo_gate_obstacle()
{
    const critical_section lock;
    lg_sim_obstacle(&s_sim, advance());
}

void demo_gate_set_photocell(bool blocked)
{
    const critical_section lock;
    lg_sim_set_photocell(&s_sim, blocked, advance());
}

void demo_gate_set_stop_input(bool active)
{
    const critical_section lock;
    lg_sim_set_stop_input(&s_sim, active, advance());
}

void demo_gate_set_reed_fault(lg_reed_fault_t fault)
{
    const critical_section lock;
    lg_sim_set_reed_fault(&s_sim, fault);
}

web_demo_t demo_gate_state()
{
    const critical_section lock;
    advance();
    return {.photocell = s_sim.photocell_blocked,
            .stop_input = s_sim.stop_active,
            .reed_fault = static_cast<uint8_t>(s_sim.reed_fault)};
}
