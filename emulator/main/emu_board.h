/* Bench emulator: pins (docs/wiring.md, section 3.2) and the interfaces between the small modules. */
#ifndef EMU_BOARD_H
#define EMU_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "emu_logic.h"

#define EMU_PIN_PP 27        /* Step-by-step input, external 10 kOhm pull-up, contact to GND = closed */
#define EMU_PIN_OBSTACLE 25  /* obstacle button to GND, internal pull-up */

typedef struct {
    uint32_t last_closure_ms;  /* history: debounced PP closure length */
    uint32_t closures;         /* history: debounced PP closures, relay and wall button alike */
    uint32_t pp_edges;         /* raw PP edges counted by the GPIO ISR, independent of the debounce */
    uint32_t glitch_count;     /* raw PP closed episodes the debounce did not turn into a closure */
    uint32_t dropped_prints;   /* lines lost because the print queue was full */
} emu_status_t;

/* pp_input.c: raw levels, debounced by the model task. */
void pp_input_init(void);
bool pp_input_contact_closed(void);
bool pp_input_obstacle_pressed(void);
/* Number of PP edges seen by a GPIO any-edge ISR (wraps at 2^32). Counts sub-millisecond pulses the 1 ms polling
 * cannot see. */
uint32_t pp_input_edge_count(void);

/* app_main.c: the measurement state, shared with the console under a mutex. */
void emu_model_status(emu_status_t *out);

/* emu_console.c */
void emu_console_start(void);

#endif /* EMU_BOARD_H */
