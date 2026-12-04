// The 10 ms gate loop: both reed inputs through their filters into the door model, commands into the
// controller, relay pulses out, every change of the published status to the listener, events into
// event_store and a snapshot for the page.
#pragma once

#include <esp_err.h>
#include <sdkconfig.h>

#include "gate_controller.h"
#include "gate_settings.h"
#include "gate_status.h"
#include "web_json.h"

// Above the console, LED, button and page tasks; the relay timing itself is in RMT hardware.
inline constexpr unsigned gate_task_priority = 10;

// Runs on the gate task, so it must return quickly.
using gate_state_listener = void (*)(const gate_status_t &status);

// Needs relay_out_init() and reed_in_init() done. The listener is called once at start, then on every
// change and after every command taken (gate_status_publish_due). `settings` apply from the start.
[[nodiscard]] esp_err_t gate_task_start(gate_state_listener on_change, const gate_settings_t &settings);

// Thread-safe, from Matter or the console. A new command replaces the active one. False when the command was
// dropped: the last published state is FAULT, or the gate task is not running or its queue is full; the drop
// is logged.
[[nodiscard]] bool gate_task_command(gate_cmd_t cmd);

// Thread-safe snapshot of what the listener was last given.
[[nodiscard]] gate_status_t gate_task_status();

// Thread-safe. The gate task hands them to the door model and the controller on its next step; they apply
// from the next motion and the next command (door_model_set_settings, gate_controller_set_settings).
void gate_task_set_settings(const gate_settings_t &settings);

// Thread-safe snapshot for the page and the console, taken by the gate task at the end of its last step under
// the status lock: the status, the settled flag, both reeds (raw, filtered, deviations in the last minute on
// the gate task's clock) and the measured times.
[[nodiscard]] web_gate_t gate_task_page_snapshot();

#if CONFIG_GATE_SIM
// Bench check of the reset path: the gate task starts a relay pulse and then spins without feeding
// its watchdogs. The chip must reset within 1.5 s of the pulse start.
void gate_task_hang_with_relay_on();
#endif
