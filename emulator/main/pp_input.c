#include "driver/gpio.h"
#include "esp_check.h"

#include "emu_board.h"

void pp_input_init(void)
{
    /* PP has its own external pull-up; the internal one is not needed. */
    const gpio_config_t pp = {
        .pin_bit_mask = 1ULL << EMU_PIN_PP,
        .mode = GPIO_MODE_INPUT,
    };
    const gpio_config_t obstacle = {
        .pin_bit_mask = 1ULL << EMU_PIN_OBSTACLE,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&pp));
    ESP_ERROR_CHECK(gpio_config(&obstacle));
}

bool pp_input_contact_closed(void)
{
    return gpio_get_level(EMU_PIN_PP) == 0;
}

bool pp_input_obstacle_pressed(void)
{
    return gpio_get_level(EMU_PIN_OBSTACLE) == 0;
}
