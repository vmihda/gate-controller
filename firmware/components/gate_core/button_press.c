#include "button_press.h"

#include "gate_config.h"

void button_press_init(button_press_t *b)
{
    *b = (button_press_t){.down = false};
}

button_event_t button_press_sample(button_press_t *b, bool pressed, uint32_t now_ms)
{
    if (!pressed) {
        const bool was_short = b->down && !b->long_reported && b->held_ms >= GATE_BUTTON_DEBOUNCE_MS;
        b->down = false;
        return was_short ? BUTTON_EVENT_SHORT : BUTTON_EVENT_NONE;
    }
    if (!b->down) {
        *b = (button_press_t){.down = true, .down_since_ms = now_ms};
        return BUTTON_EVENT_NONE;
    }
    b->held_ms = (uint32_t)(now_ms - b->down_since_ms);
    if (!b->long_reported && b->held_ms >= GATE_BUTTON_LONG_PRESS_MS) {
        b->long_reported = true;
        return BUTTON_EVENT_LONG;
    }
    return BUTTON_EVENT_NONE;
}
