/* Pure logic of the bench emulator: input debounce, the raw glitch observer and the reconfiguration check.
 * No ESP-IDF dependency, so it is covered by the host tests (firmware/test_host/test_emu_logic.c). */
#ifndef EMU_LOGIC_H
#define EMU_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Number of consecutive 1 ms samples that must agree before an input change is accepted. */
#define EMU_DEBOUNCE_SAMPLES 5u

/* Whether a console command may re-initialise the model. Re-init forgets the contact state, so it is refused
 * while PP is held (raw or debounced), even if the model is CLOSED (the gate can close while the contact is
 * still held). */
typedef enum { EMU_RECONFIG_OK, EMU_RECONFIG_NOT_CLOSED, EMU_RECONFIG_CONTACT_HELD } emu_reconfig_t;
emu_reconfig_t emu_reconfigure_check(bool model_closed, bool raw_contact_closed, bool debounced_contact_closed);

/* Measurement history of the bench. It lives outside the model, so a re-init never resets it. */
typedef struct {
    uint32_t closures;  /* debounced PP closures, from the relay and from the wall button alike */
    uint32_t last_closure_ms;
} emu_history_t;

void emu_history_init(emu_history_t *h);
void emu_history_record_closure(emu_history_t *h, uint32_t length_ms);

typedef struct {
    bool stable;
    uint8_t disagree_count;
} emu_debounce_t;

void emu_debounce_init(emu_debounce_t *d, bool initial);
/* Feeds one raw sample. Returns true on the sample that makes a new level stable. Both edges are delayed by the
 * same number of samples, so the length of a pulse is preserved up to the bounce time. */
bool emu_debounce_update(emu_debounce_t *d, bool raw);
bool emu_debounce_stable(const emu_debounce_t *d);

/* Raw PP observer next to the debounce. The debounce hides closed periods shorter than EMU_DEBOUNCE_SAMPLES and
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

#ifdef __cplusplus
}
#endif

#endif /* EMU_LOGIC_H */
