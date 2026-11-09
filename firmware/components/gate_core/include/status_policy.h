// Picks the status LED pattern from device state. Pure function, no hardware access.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Declared in priority order: the first pattern that applies wins.
typedef enum {
    LED_RESETTING,
    LED_COMMAND_ERROR,
    LED_NO_WIFI,
    LED_AWAITING_COMMISSIONING,
    LED_STARTING,
    LED_OK
} led_pattern_t;

typedef struct {
    bool resetting;
    bool command_error;
    bool commissioned;
    bool wifi_connected;
    bool started;
} status_inputs_t;

// Returns the highest-priority pattern that applies. The "starting" pattern ranks below
// "awaiting commissioning", so an uncommissioned device shows the latter even before `started`.
led_pattern_t status_policy_select(const status_inputs_t *in);

// Whether the LED is lit for `pattern` at `now_ms`. Periodic in time, so the uint32_t wrap only shifts the phase.
bool status_policy_led_on(led_pattern_t pattern, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
