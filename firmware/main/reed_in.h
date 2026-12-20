// The two reed switch inputs, D3 ("closed") and D4 ("open"). Each input has R1 10 kOhm to 3V3 and R2 22 kOhm
// with C1 1 uF on the board (spec, "Вхід геркона"); a closed reed pulls the line to ground. The gate task
// samples them every GATE_STEP_MS and filters them itself (reed_filter), so there are no interrupts here.
#pragma once

#include <esp_err.h>

// Raw levels: true while the magnet is near (the reed is closed and the input reads low).
struct reed_levels {
    bool closed_active;
    bool open_active;
};

// Both pins become inputs with the internal pulls off and no interrupts. The internal pull-up of about
// 45 kOhm would hold a closed reed above the low threshold through R2.
[[nodiscard]] esp_err_t reed_in_init();

// Reads both inputs now. Needs reed_in_init() done.
[[nodiscard]] reed_levels reed_in_read();
