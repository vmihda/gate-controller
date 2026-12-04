// Matter node with one gate endpoint of the device type picked by GATE_ENDPOINT_KIND (Closure, Window
// Covering or Door Lock). Home shows only the gate: its position and motion, open and close, a command error
// and a sensor fault, as the gate_view functions decide (spec, "Состояние в Home").
#pragma once

#include <esp_err.h>

#include "gate_controller.h"
#include "gate_status.h"

// Called on the Matter task for every open or close command from Home. False when the command was not
// taken (for gate_task_command: dropped, also in FAULT); Home is then told the command failed.
using matter_command_handler = bool (*)(gate_cmd_t cmd);

// After nvs_flash_init(). Starts the Matter stack; the setup code is printed once the server is ready.
// Also writes the Wi-Fi events to event_store, only for a change after the first connection:
// EVENT_WIFI_LOST with data 0, EVENT_WIFI_BACK with the signal level in dBm (0 if it could not be read).
[[nodiscard]] esp_err_t matter_app_start(matter_command_handler on_command);

// Matches gate_state_listener: called on the gate task, returns at once. The newest status is applied to
// the gate endpoint on the Matter task; statuses that arrive before that are superseded, but a new command
// error among them is still shown as new.
void matter_app_publish(const gate_status_t &status);

// Any task. Whether the Wi-Fi station is connected, for the page.
[[nodiscard]] bool matter_app_is_wifi_connected();

// Erases the Matter fabrics and Wi-Fi credentials, then restarts. Does not return.
[[noreturn]] void matter_app_factory_reset();
