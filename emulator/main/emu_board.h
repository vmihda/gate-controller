/* Bench emulator: pins (docs/wiring.md, section 3.2) and the interfaces between the small modules. */
#ifndef EMU_BOARD_H
#define EMU_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "emu_logic.h"

#define EMU_PIN_SBS 27          /* SBS input, external 10 kOhm pull-up, contact to GND = closed */
#define EMU_PIN_REED_CLOSED 26  /* output to the "closed" reed PC817, high = contact closed */
#define EMU_PIN_REED_OPEN 32    /* output to the "open" reed PC817, high = contact closed */
#define EMU_PIN_OBSTACLE 25     /* obstacle button to GND, internal pull-up */
#define EMU_PIN_PHOTOCELL 33    /* photocell button to GND, internal pull-up, held = beam blocked */

typedef struct {
    bool powered;                /* mains power of the drive */
    bool stop_active;            /* STOP input S */
    bool photocell_blocked;
    bool moving;                 /* pre-move delay, motor or the pause before a reversal */
    lg_reed_fault_t reed_fault;
    int32_t position_permille;   /* 0 closed, 1000 open */
    bool reed_closed;            /* contact levels on the outputs: true = "magnet near" */
    bool reed_open;
    uint32_t closures;           /* debounced SBS closures, relay and wall button alike */
    uint32_t last_closure_ms;
    uint32_t longest_closure_ms;
    bool closure_over_1500;      /* a closure longer than 1500 ms was seen, one still held included */
    uint32_t pulses_while_moving;
    uint32_t sbs_edges;          /* raw SBS edges counted by the GPIO ISR, independent of the debounce */
    uint32_t glitch_count;       /* raw SBS closed episodes the debounce did not turn into a closure */
    uint32_t dropped_prints;     /* lines lost because the print queue was full */
} emu_status_t;

/* sbs_input.c: raw levels, debounced by the model task. */
void sbs_input_init(void);
bool sbs_input_contact_closed(void);
bool obstacle_button_pressed(void);
bool photocell_button_pressed(void);
/* Number of SBS edges seen by a GPIO any-edge ISR (wraps at 2^32). Counts sub-millisecond pulses the 1 ms polling
 * cannot see. */
uint32_t sbs_input_edge_count(void);

/* reed_out.c: the two reed contact outputs. */
void reed_out_init(void);
void reed_out_set(bool closed_contact, bool open_contact);

/* app_main.c: the drive model and the measurement state, shared with the console under a mutex. */
void emu_model_status(emu_status_t *out);
void emu_model_get_config(lg_sim_config_t *out);
/* Replaces the settings; refused (false) while the drive is moving. */
bool emu_model_apply_config(const lg_sim_config_t *cfg);
void emu_model_set_stop(bool active);
void emu_model_set_power(bool on);
void emu_model_set_reed_fault(lg_reed_fault_t fault);

/* emu_console.c */
void emu_console_start(void);

#endif /* EMU_BOARD_H */
