#include "status_policy.h"

led_pattern_t status_policy_select(const status_inputs_t *in) {
    if (in->resetting) {
        return LED_RESETTING;
    }
    if (in->command_error) {
        return LED_COMMAND_ERROR;
    }
    if (!in->commissioned) {
        return LED_AWAITING_COMMISSIONING;
    }
    if (!in->wifi_connected) {
        return LED_NO_WIFI;
    }
    if (!in->started) {
        return LED_STARTING;
    }
    return LED_OK;
}
