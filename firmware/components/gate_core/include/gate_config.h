/* Timing constants of the gate core. */
#ifndef GATE_CONFIG_H
#define GATE_CONFIG_H

#include "door_timing.h"

/* Period of the controller step (the gate task loop). */
#define GATE_STEP_MS 10u

/* Command handling, see the commands section of the spec. */
#define GATE_PULSE_MS 500u            /* relay pulse length */
#define GATE_PULSE_GAP_MS 1000u       /* minimum pause from the end of one pulse to the start of the next */
#define GATE_PULSE_SPACING_MS (GATE_PULSE_MS + GATE_PULSE_GAP_MS)  /* shortest start to start, held by relay_out */
/* relay_out stamps a pulse with its own clock, read after the controller's step. The controller asks for
 * the next pulse this much later than GATE_PULSE_SPACING_MS, so relay_out does not refuse it over that
 * delay; only a task stalled longer than this gets a pulse refused (the command then fails). */
#define GATE_PULSE_SPACING_MARGIN_MS 20u
#define GATE_MAX_PULSES 1u            /* per command */

/* Device LED and BOOT button, see the device LED and button section of the spec. */
#define GATE_BUTTON_DEBOUNCE_MS 40u      /* shorter presses are contact bounce */
#define GATE_BUTTON_LONG_PRESS_MS 5000u  /* Matter factory reset */
#define GATE_LED_SHOW_MS 3000u           /* a short press shows the state this long */

#endif /* GATE_CONFIG_H */
