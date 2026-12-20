// USB console of the GATE_SIM build (bench checks): open, close, status, reeds, hang, restart.
#pragma once

#include <esp_err.h>

#include "gate_status.h"

[[nodiscard]] esp_err_t sim_console_start();

// Prints "gate: state=<STATE> busy=<0|1> error=<ERROR> target=<TARGET>". Matches gate_state_listener, so the
// GATE_SIM build reports every change with it; the status command prints the same line.
void sim_console_report(const gate_status_t &status);
