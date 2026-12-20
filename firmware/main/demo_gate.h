// GATE_DEMO: the gate is simulated inside the firmware by the LG-800 model (lg_sim), for the Apple Home check
// without a bench. demo_gate.cpp implements the reed_in.h and relay_out.h interfaces on that model and is built
// instead of reed_in.cpp and relay_out.cpp, so gate_task runs the same reed filters, door model and command
// controller as on the real gate. No GPIO is configured for the relay (D1) or the reeds (D3, D4).
//
// The model starts closed, with the travel times and the delay of gate_settings_demo_defaults, in
// relay_out_init(), which app_main calls first. The relay pulse and the wall button are the same SBS contact.
#pragma once

#include <lg_sim.h>

#include "web_json.h"

// The wall button: one SBS contact closure of the model. The short BOOT press in the demo build. A closure
// that is still held (a relay pulse) absorbs the press, as a button wired in parallel would.
void demo_gate_press_wall_button();

// The leaf meets an obstacle. Acts only while the motor runs.
void demo_gate_obstacle();

// The photocell beam is blocked or clear.
void demo_gate_set_photocell(bool blocked);

// The STOP input S is active (its contact open) or released.
void demo_gate_set_stop_input(bool active);

// A fault on the reed lines as the device inputs see them.
void demo_gate_set_reed_fault(lg_reed_fault_t fault);

// The model controls as the page shows them; reed_fault holds the lg_reed_fault_t value.
[[nodiscard]] web_demo_t demo_gate_state();
