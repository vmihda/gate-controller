/* Gate settings: the travel times and the pre-motion delay, their ranges, form parsing, and the time
 * windows derived from them. This is the only place the windows are computed (spec, "Тайминги").
 * Pure C, no heap, no ESP-IDF. */
#ifndef GATE_SETTINGS_H
#define GATE_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GATE_TRAVEL_MIN_S 5u
#define GATE_TRAVEL_MAX_S 90u
#define GATE_DELAY_MAX_S 10u

typedef struct gate_settings {
    uint16_t open_s;   /* full opening travel time, GATE_TRAVEL_MIN_S..GATE_TRAVEL_MAX_S */
    uint16_t close_s;  /* full closing travel time, GATE_TRAVEL_MIN_S..GATE_TRAVEL_MAX_S */
    uint16_t delay_s;  /* pause between the pulse and the start of motion, 0..GATE_DELAY_MAX_S */
} gate_settings_t;

/* 30, 30, 10. */
void gate_settings_defaults(gate_settings_t *s);
/* 15, 15, 2: the demo build. */
void gate_settings_demo_defaults(gate_settings_t *s);
/* True when every field is inside its range. */
bool gate_settings_validate(const gate_settings_t *s);
/* Parses "open_s=..&close_s=..&delay_s=.." (application/x-www-form-urlencoded). Every field must appear
 * exactly once, with plain decimal digits and no leading zero on a multi-digit number; no other field is
 * accepted; the result must pass gate_settings_validate. *out is untouched on failure. */
bool gate_settings_from_form(const char *body, gate_settings_t *out);

/* Window W for a door to complete a travel: 2 x D + 1.2 x (To + Tc) + 5 s. */
uint32_t gate_settings_window_ms(const gate_settings_t *s);
/* Time to confirm that the door left its end position: GATE_PULSE_MS + D + DOOR_DEPART_MARGIN_MS. */
uint32_t gate_settings_confirm_ms(const gate_settings_t *s);
/* Settle time on an end reed: DOOR_END_SETTLE_MS + D + DOOR_REVERSE_MARGIN_MS. */
uint32_t gate_settings_end_settle_ms(const gate_settings_t *s);
/* Longest wait before a pulse: confirm + W + the end settle. */
uint32_t gate_settings_max_wait_ms(const gate_settings_t *s);
/* Longest command: max wait + 2 x confirm + W + the end settle. */
uint32_t gate_settings_max_command_ms(const gate_settings_t *s);
/* True when a measured travel time exceeds the setting for that direction. */
bool gate_settings_travel_over(const gate_settings_t *s, bool opening, uint32_t measured_ms);

#ifdef __cplusplus
}
#endif

#endif /* GATE_SETTINGS_H */
