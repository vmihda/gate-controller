// The millisecond clock shared by all gate times. uint32_t wraps after about 49.7 days; gate_core
// compares these times only by subtraction.
#pragma once

#include <cstdint>

#include <esp_timer.h>

inline uint32_t clock_ms()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}
