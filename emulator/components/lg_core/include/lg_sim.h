/* Model of the Alutech Levigato LG-800 garage door drive, seen from its SBS input and two reed switches.
 * Shared by the host tests, the bench emulator and the demo build. Pure C11, no heap, no ESP-IDF.
 *
 * Manual facts (spec, section "Привод Alutech Levigato LG-800"): SBS steps OPEN, STOP, CLOSE, STOP, OPEN...;
 * an obstacle while opening stops at once; an obstacle or the photocell (PH1) while closing stops, then
 * opens fully; PH1 acts only while closing; closing is about 20 % slower than opening; P8-f2 delays every
 * start by 0..10 s; the STOP input S stops the movement or prevents it from starting; P4 auto-closes after
 * a pause, off by default; no limit switches, the end positions come from counting motor revolutions.
 * What the manual does not describe is a variant in lg_sim_config_t.
 *
 * Position: permille of the travel, 0 closed, 1000 open. Time: uint32_t ms, compared by subtraction only.
 * Every event function first brings the model up to its now_ms, as lg_sim_tick() does. */
#ifndef LG_SIM_H
#define LG_SIM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* What an SBS pulse does during the pre-move delay (and the pause before a reversal). */
typedef enum {
    LG_DELAY_PULSE_IGNORED,    /* the pending start goes on */
    LG_DELAY_PULSE_STOPS,      /* the pending start is cancelled; it was the STOP step, the next step goes the other way */
    LG_DELAY_PULSE_NEXT_STEP,  /* the pulse skips the stop: the other direction starts, with a new delay */
} lg_delay_pulse_t;

/* What an SBS pulse does during the auto-close pause at the open end. */
typedef enum {
    LG_PAUSE_PULSE_CLOSES,          /* closing starts (after the pre-move delay) */
    LG_PAUSE_PULSE_RESTARTS_PAUSE,  /* the pause starts again from the pulse */
    LG_PAUSE_PULSE_STOPS,           /* auto-close is cancelled, the next pulse closes */
} lg_pause_pulse_t;

/* Direction of the first SBS step after the drive's power comes back. */
typedef enum {
    LG_POWER_UP_OPENS,
    LG_POWER_UP_CLOSES,
} lg_power_up_t;

/* How the first travel after the drive's power comes back looks; later travels are normal. */
typedef enum {
    LG_HOMING_SAME,     /* a normal travel to the end */
    LG_HOMING_SLOW,     /* the whole travel at LG_HOMING_SLOW_FACTOR times the travel time */
    LG_HOMING_SHIFTED,  /* stops short of the end by twice that end's reed zone, so that reed stays open;
                           a leaf already past that point stands where it is */
} lg_homing_t;

/* What the next SBS pulse does after an obstacle stopped the opening. */
typedef enum {
    LG_AFTER_OPEN_STOP_CLOSES,  /* the manual's sequence: the stop was the STOP step */
    LG_AFTER_OPEN_STOP_OPENS,
} lg_after_open_stop_t;

/* What the drive does when closing should start with the photocell already blocked. */
typedef enum {
    LG_PHOTOCELL_START_REFUSED,       /* the leaf does not move; the next step is still CLOSE */
    LG_PHOTOCELL_START_THEN_REVERSE,  /* closes for LG_BLIND_START_MS; if the beam is still blocked then, stops and
                                         opens fully, otherwise goes on closing */
} lg_photocell_start_t;

/* Reed switch line faults, as the device's inputs see them. */
typedef enum {
    LG_REED_OK,
    LG_REED_BOTH_CLOSED,   /* both lines read "magnet near" */
    LG_REED_CLOSED_STUCK,  /* the "closed" reed reads "magnet near" everywhere */
    LG_REED_CLOSED_CUT,    /* the "closed" line is cut: reads "magnet away" everywhere */
    LG_REED_OPEN_CUT,      /* the "open" line is cut: reads "magnet away" everywhere */
} lg_reed_fault_t;

/* Internal position unit: millionths of the travel, so the leaf moves without rounding drift. */
#define LG_SIM_TRAVEL_UM 1000000

/* LG_HOMING_SLOW: the first travel after power-up takes this many times the travel time (assumption,
 * until the site check measures it). */
#define LG_HOMING_SLOW_FACTOR 2u
/* LG_PHOTOCELL_START_THEN_REVERSE: how long the leaf closes before the drive reacts to a photocell that was
 * blocked at the start (assumption; long enough to leave the open reed zone at the default speeds). */
#define LG_BLIND_START_MS 2000u

typedef struct lg_sim_config {
    uint32_t open_ms;           /* full opening, end to end, soft stop included */
    uint32_t close_ms;          /* full closing, end to end, soft stop included */
    uint32_t delay_ms;          /* P8-f2 pre-move delay before every start */
    uint32_t autoclose_ms;      /* P4 pause at the open end before closing; 0: off */
    uint32_t reverse_pause_ms;  /* stand still after an obstacle or the photocell while closing, before opening */
    uint16_t closed_zone_permille;  /* the "closed" reed reads "magnet near" at position <= this */
    uint16_t open_zone_permille;    /* the "open" reed reads "magnet near" at position >= 1000 - this */
    uint16_t soft_stop_permille;    /* the last part of each travel runs at half speed */
    lg_delay_pulse_t delay_pulse;
    lg_pause_pulse_t pause_pulse;
    lg_power_up_t power_up;
    lg_homing_t homing;
    lg_after_open_stop_t after_open_stop;
    lg_photocell_start_t photocell_start;
    bool delay_before_reverse;  /* the pre-move delay repeats after the pause before a reversal */
} lg_sim_config_t;

/* Oracles for the closed-loop test and the bench: every SBS closure, from any source. */
typedef struct lg_sim_oracle {
    uint32_t closures;             /* SBS closing edges */
    uint32_t last_closure_ms;      /* length of the last finished closure */
    uint32_t longest_closure_ms;   /* longest closure, including one still held */
    uint32_t pulses_while_moving;  /* closing edges that came while lg_sim_moving() was true */
    bool closure_over_1500_seen;   /* a closure longer than 1500 ms, including one still held */
} lg_sim_oracle_t;

/* Internal phase of the drive; read it only through the functions below. */
typedef enum {
    LG_PHASE_OFF,              /* no mains power */
    LG_PHASE_IDLE,             /* standing */
    LG_PHASE_DELAY,            /* pre-move delay before a start */
    LG_PHASE_MOVING,           /* motor running */
    LG_PHASE_REVERSE_PAUSE,    /* standing after an obstacle or the photocell while closing, opening follows */
    LG_PHASE_AUTOCLOSE_PAUSE,  /* standing open, closing follows */
} lg_phase_t;

typedef struct lg_sim {
    lg_sim_config_t cfg;
    lg_phase_t phase;
    uint32_t now_ms;          /* time the model has been brought up to */
    uint32_t phase_start_ms;  /* start of the current phase */
    bool opening;             /* direction of the pending or running travel */
    bool next_opens;          /* direction of the next SBS step from standing */
    bool homing_pending;      /* the next travel is the first since power-up */
    bool homing_travel;       /* the running travel is that first travel */
    bool blind_start;         /* closing started with the photocell blocked (LG_PHOTOCELL_START_THEN_REVERSE) */
    int32_t pos_um;           /* position in millionths of the travel, 0..LG_SIM_TRAVEL_UM */
    int32_t target_um;        /* where the running travel stops */
    uint32_t travel_ms;       /* end-to-end time of the running travel */
    uint64_t budget;          /* motor progress not yet turned into whole millionths */
    bool photocell_blocked;
    bool stop_active;
    bool sbs_closed;
    uint32_t sbs_since_ms;
    lg_reed_fault_t reed_fault;
    lg_sim_oracle_t oracle;
} lg_sim_t;

/* 30 s opening, 36 s closing (20 % slower), 10 s delay, auto-close off; zones and variants are
 * assumptions until the site check (spec, "Неизвестные"). */
void lg_sim_default_config(lg_sim_config_t *cfg);

/* Powered, standing at position_permille (clamped to 0..1000), 0 closed. The next step leaves an end;
 * between the ends it follows cfg->power_up. SBS open, photocell clear, S inactive, reeds OK. */
void lg_sim_init(lg_sim_t *s, const lg_sim_config_t *cfg, int32_t position_permille, uint32_t now_ms);

/* SBS contact level: the relay, a remote or the wall button. The drive steps on the closing edge. */
void lg_sim_set_sbs(lg_sim_t *s, bool closed, uint32_t now_ms);
/* The leaf meets an obstacle (force limit). Acts only while the motor runs. */
void lg_sim_obstacle(lg_sim_t *s, uint32_t now_ms);
void lg_sim_set_photocell(lg_sim_t *s, bool blocked, uint32_t now_ms);
/* STOP input S triggered (its NC contact open): stops a travel under way or pending (the STOP step) and
 * cancels auto-close; SBS pulses are ignored while it is active. Release starts nothing. */
void lg_sim_set_stop_input(lg_sim_t *s, bool active, uint32_t now_ms);
/* Mains power of the drive. Off stops everything and ignores SBS; the leaf stays where it is. On starts
 * nothing: the next step follows cfg.power_up and the next travel cfg.homing. */
void lg_sim_set_power(lg_sim_t *s, bool on, uint32_t now_ms);
void lg_sim_set_reed_fault(lg_sim_t *s, lg_reed_fault_t fault);
void lg_sim_tick(lg_sim_t *s, uint32_t now_ms);

/* Reed contact levels as the device reads them: true when the contact is closed ("magnet near"). */
bool lg_sim_reed_closed(const lg_sim_t *s);
bool lg_sim_reed_open(const lg_sim_t *s);
/* Position rounded to whole permille, 0 closed, 1000 open. */
int32_t lg_sim_position_permille(const lg_sim_t *s);
/* The drive is busy with a travel: the pre-move delay, the motor, the pause before a reversal.
 * Not the auto-close pause, where the leaf stands open. */
bool lg_sim_moving(const lg_sim_t *s);
lg_sim_oracle_t lg_sim_oracle(const lg_sim_t *s);

#ifdef __cplusplus
}
#endif

#endif /* LG_SIM_H */
