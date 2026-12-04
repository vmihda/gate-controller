/* Pure logic of the bench emulator: input debounce, the raw glitch observer and the parsing of console arguments
 * into the LG-800 model settings. No ESP-IDF dependency, so it is covered by the host tests
 * (firmware/test_host/test_emu_logic.c). */
#ifndef EMU_LOGIC_H
#define EMU_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#include "lg_sim.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of consecutive 1 ms samples that must agree before an input change is accepted. */
#define EMU_DEBOUNCE_SAMPLES 5u

typedef struct {
    bool stable;
    uint8_t disagree_count;
} emu_debounce_t;

void emu_debounce_init(emu_debounce_t *d, bool initial);
/* Feeds one raw sample. Returns true on the sample that makes a new level stable. Both edges are delayed by the
 * same number of samples, so the length of a pulse is preserved up to the bounce time. */
bool emu_debounce_update(emu_debounce_t *d, bool raw);
bool emu_debounce_stable(const emu_debounce_t *d);

/* Raw SBS observer next to the debounce. The debounce hides closed periods shorter than EMU_DEBOUNCE_SAMPLES and
 * chatter; this reports them so that "no closure" on the bench also proves "no short closure".
 * An episode is the raw closed time collected while the debounced level is open, from the first closed sample until
 * the raw input has been open for EMU_DEBOUNCE_SAMPLES samples. If the debounce accepts a closure meanwhile, the
 * episode belongs to that closure (leading bounce) and is dropped. Bounce on release comes before the debounced
 * level falls, so it is not counted either. */
typedef struct {
    uint32_t pending_ms;
    uint32_t open_run;
    uint32_t count;
} emu_glitch_t;

void emu_glitch_init(emu_glitch_t *g);
/* Call once per 1 ms sample, after emu_debounce_update. Returns the closed milliseconds of a finished glitch
 * episode (and counts it), otherwise 0. */
uint32_t emu_glitch_update(emu_glitch_t *g, bool raw_closed, bool debounced_closed);
uint32_t emu_glitch_count(const emu_glitch_t *g);

/* Console limits, in seconds. */
#define EMU_TRAVEL_MIN_S 5u
#define EMU_TRAVEL_MAX_S 90u
#define EMU_DELAY_MAX_S 10u
#define EMU_AUTOCLOSE_MAX_S 99u

/* Console arguments for the model. Every function is all-or-nothing: on false the output is unchanged. Numbers are
 * whole decimal seconds, digits only. */

/* Travel times and the pre-move delay: open and close 5..90 s, delay 0..10 s. */
bool emu_parse_times(const char *open_s, const char *close_s, const char *delay_s, lg_sim_config_t *cfg);
/* Auto-close pause at the open end, 0..99 s; 0 switches it off. */
bool emu_parse_autoclose(const char *seconds, lg_sim_config_t *cfg);
/* One variant of the drive behaviour the manual does not describe, by the name of its lg_sim_config_t field
 * (delay_pulse, pause_pulse, power_up, homing, after_open_stop, photocell_start, delay_before_reverse) and the
 * lower-case name of the enumerator without its prefix (delay_before_reverse: on or off). */
bool emu_parse_variant(const char *name, const char *value, lg_sim_config_t *cfg);
/* Reed switch line fault: none, both, closed-stuck, closed-cut, open-cut. */
bool emu_parse_reed_fault(const char *name, lg_reed_fault_t *out);

#ifdef __cplusplus
}
#endif

#endif /* EMU_LOGIC_H */
