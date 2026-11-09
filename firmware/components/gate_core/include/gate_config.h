/* Timing constants derived from flash_timing.h. Change the numbers there, not here. */
#ifndef GATE_CONFIG_H
#define GATE_CONFIG_H

#include "flash_timing.h"

/* Accepted blink period bands, bounds inclusive. */
#define GATE_PERIOD_MIN_MS(nominal_ms) (((nominal_ms) * (100u - FLASH_PERIOD_TOLERANCE_PCT)) / 100u)
#define GATE_PERIOD_MAX_MS(nominal_ms) (((nominal_ms) * (100u + FLASH_PERIOD_TOLERANCE_PCT)) / 100u)

/*
 * Signal that stays unchanged longer than this is steady (open or closed):
 * 1.5 x the longest half-period including tolerance, rounded up.
 *   GATE_STEADY_AFTER_MS = ceil(3 * SLOW_PERIOD * DUTY% * (100 + TOL%) / (2 * 100 * 100))
 * Bench values: ceil(3 * 1000 * 50 * 125 / 20000) = ceil(937.5) = 938 ms.
 * The slow period is the longest, so its longer phase (the duty or its complement) bounds it.
 */
#define GATE_LONGEST_PHASE_PCT (FLASH_BLINK_DUTY_PCT > (100u - FLASH_BLINK_DUTY_PCT) \
                                    ? FLASH_BLINK_DUTY_PCT : (100u - FLASH_BLINK_DUTY_PCT))
#define GATE_STEADY_AFTER_MS                                                          \
    ((3u * FLASH_SLOW_PERIOD_MS * GATE_LONGEST_PHASE_PCT * (100u + FLASH_PERIOD_TOLERANCE_PCT) + 19999u) / 20000u)

#endif /* GATE_CONFIG_H */
