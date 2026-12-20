#include "driver/gpio.h"
#include "esp_check.h"

#include "emu_board.h"

/* Each output drives the LED of one PC817 through 470 Ohm, with 100 kOhm to ground (docs/wiring.md, section 3.3):
 * high lights the LED, and the device then reads "magnet near". Low, and the floating pin of a reset ESP32, read
 * "magnet away". */
static void reed_pin_init(gpio_num_t pin)
{
    gpio_set_level(pin, 0);  /* the output register is low before the pin becomes an output */
    const gpio_config_t out = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
}

void reed_out_init(void)
{
    reed_pin_init(EMU_PIN_REED_CLOSED);
    reed_pin_init(EMU_PIN_REED_OPEN);
}

void reed_out_set(bool closed_contact, bool open_contact)
{
    gpio_set_level(EMU_PIN_REED_CLOSED, closed_contact ? 1 : 0);
    gpio_set_level(EMU_PIN_REED_OPEN, open_contact ? 1 : 0);
}
