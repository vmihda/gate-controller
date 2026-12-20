/* Door timing constants shared by the gate core and the firmware. The values hold until the site
 * measurement (spec, "Таймінги"). */
#ifndef DOOR_TIMING_H
#define DOOR_TIMING_H

/* A reed switch level changes after this long of a steady reading (the filter integrates samples). */
#define REED_STABLE_MS 300u
/* Both reed switches closed longer than this is a fault. */
#define DOOR_FAULT_MS 1000u
/* From a reed switching to the motor stop, plus 1 s: the first part of the end settle time
 * (gate_settings_end_settle_ms), which must pass before a pulse is allowed from an end position. */
#define DOOR_END_SETTLE_MS 3000u
/* An end position settles after DOOR_END_SETTLE_MS + D + this: an obstacle or the photocell can stop the door
 * inside a reed zone (the last centimetres of closing, the first ones of a closing from "open"), where the drive
 * stands for its reversal pause (and maybe D again) before it reverses. Assumption: the drive model's 1 s pause
 * plus 1 s, until the site check measures the pause. */
#define DOOR_REVERSE_MARGIN_MS 2000u
/* Margin added to the departure confirmation time of a pulse. */
#define DOOR_DEPART_MARGIN_MS 3000u

#endif /* DOOR_TIMING_H */
