/* Door timing constants shared by the gate core and the firmware. The values hold until the site
 * measurement (spec, "Тайминги"). */
#ifndef DOOR_TIMING_H
#define DOOR_TIMING_H

/* A reed switch level changes after this long of a steady reading (the filter integrates samples). */
#define REED_STABLE_MS 300u
/* Both reed switches closed longer than this is a fault. */
#define DOOR_FAULT_MS 1000u
/* A reed switch must stay closed this long before a pulse is allowed from an end position. */
#define DOOR_END_SETTLE_MS 3000u
/* Margin added to the departure confirmation time of a pulse. */
#define DOOR_DEPART_MARGIN_MS 3000u

#endif /* DOOR_TIMING_H */
