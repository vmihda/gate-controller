#include "reed_in.h"

#include <driver/gpio.h>
#include <esp_check.h>

#include "board_config.h"

namespace {

const char *const TAG = "reed_in";

// The reed closes the line to ground.
bool magnet_near(gpio_num_t pin)
{
    return gpio_get_level(pin) == 0;
}

}  // namespace

esp_err_t reed_in_init()
{
    const gpio_config_t config = {
        .pin_bit_mask = (1ULL << board::reed_closed_pin) | (1ULL << board::reed_open_pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&config), TAG, "reed inputs");
    return ESP_OK;
}

reed_levels reed_in_read()
{
    return {magnet_near(board::reed_closed_pin), magnet_near(board::reed_open_pin)};
}
