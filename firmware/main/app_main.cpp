#include <initializer_list>

#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs_flash.h>
#include <sdkconfig.h>

#include "board_config.h"
#include "boot_button.h"
#include "flash_in.h"
#include "gate_task.h"
#include "relay_out.h"
#include "status_led.h"

#if CONFIG_GATE_SIM
#include "sim_console.h"
#endif

namespace {

const char *const TAG = "app_main";

// Lets the very fast blink be seen before the device restarts.
constexpr TickType_t reset_signal_time = pdMS_TO_TICKS(1500);

void select_builtin_antenna()
{
#if BOARD_HAS_RF_SWITCH
    for (const gpio_num_t pin : {board::rf_switch_power_pin, board::rf_switch_select_pin}) {
        gpio_reset_pin(pin);
        gpio_set_direction(pin, GPIO_MODE_OUTPUT);
        gpio_set_level(pin, 0);
    }
#endif
}

// After a fault reset the reason is logged, for the hang check (spec: reset by the task watchdog).
void log_reset_reason()
{
    switch (esp_reset_reason()) {
    case ESP_RST_TASK_WDT:
        ESP_LOGW(TAG, "restarted by the task watchdog");
        break;
    case ESP_RST_INT_WDT:
        ESP_LOGW(TAG, "restarted by the interrupt watchdog");
        break;
    case ESP_RST_WDT:
        ESP_LOGW(TAG, "restarted by the RTC or another hardware watchdog");
        break;
    case ESP_RST_PANIC:
        ESP_LOGW(TAG, "restarted after a panic");
        break;
    default:
        break;
    }
}

// Long BOOT press. Task 10 replaces the restart with the Matter factory reset.
void factory_reset_with_signal()
{
    ESP_LOGW(TAG, "Factory reset");
    status_led_set_resetting();
    vTaskDelay(reset_signal_time);
    esp_restart();
}

}  // namespace

extern "C" void app_main()
{
    // First of all: D1 low and owned by relay_out.
    ESP_ERROR_CHECK(relay_out_init());
    log_reset_reason();
    ESP_ERROR_CHECK(nvs_flash_init());
    select_builtin_antenna();

    ESP_ERROR_CHECK(flash_in_init());
#if CONFIG_GATE_SIM
    ESP_ERROR_CHECK(gate_task_start(sim_console_report));
    status_led_set_network(true, true);
#else
#error "Only the GATE_SIM build exists so far; Matter comes with Task 8"
#endif
    ESP_ERROR_CHECK(status_led_start());
    ESP_ERROR_CHECK(boot_button_start(status_led_show_for_a_moment, factory_reset_with_signal));
#if CONFIG_GATE_SIM
    ESP_ERROR_CHECK(sim_console_start());
#endif
}
