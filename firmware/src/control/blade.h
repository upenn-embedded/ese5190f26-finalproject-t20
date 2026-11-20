/*
 * blade.h - the blade force sensor (FSR): the force from the calibration
 * table, and the debounced contact and overload flags.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 * The main loop calls blade_update() once per 10 ms control tick with the
 * FSR average from adc_take_analog().
 *
 * Readings are 12-bit ADC counts and rise with force. Contact means 0.5 N
 * or more (SRS-06) and overload 2.0 N or more (SRS-11). Each flag has an
 * upper and a lower level in counts. It sets after a few ticks in a row at
 * or above the upper level and clears after BLADE_RELEASE_TICKS ticks in a
 * row at or below the lower one. A reading in between keeps the flag as it
 * is and starts that count over, so noise near a level cannot make the
 * flag flicker.
 *
 * Worst case delay from a step in force to the flag: the step can land
 * just after a tick's averaging window started, so that average is still
 * below the level, and then the flag needs its full count of ticks. That is
 * under (BLADE_CONTACT_TICKS + 1) * 10 ms = 30 ms for contact, far under
 * the 100 ms of SRS-06, and under 40 ms for overload, a small part of the
 * 600 ms SRS-11 allows until the motors are stopped. test_analog.c
 * measures both (29 ms and 39 ms).
 */
#ifndef BLADE_H
#define BLADE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t raw;                                                /* the latest per-tick FSR average */
    int32_t force_mn;                                            /* from the calibration table */
    bool contact;                                                /* at or above 0.5 N, debounced, with hysteresis */
    bool overload;                                               /* at or above 2.0 N, debounced, with hysteresis */
    uint16_t contact_on, contact_off, overload_on, overload_off; /* thresholds in raw counts */
    uint8_t contact_count;                                       /* ticks in a row that argue for flipping contact */
    uint8_t overload_count;                                      /* the same for overload */
} blade_t;

/* No contact, no overload, the thresholds from config.h. */
void blade_init(blade_t *b);

/* Once per 10 ms control tick, with the FSR average of that tick. */
void blade_update(blade_t *b, uint16_t fsr_avg);

/*
 * New levels in raw counts. Returns false and changes nothing unless
 * off < on <= 4095. The flag keeps its state; a count in progress starts
 * over, because it was counted against the old levels.
 */
bool blade_set_contact(blade_t *b, uint16_t on_raw, uint16_t off_raw);
bool blade_set_overload(blade_t *b, uint16_t on_raw, uint16_t off_raw);

/*
 * Force in mN, piecewise linear through FSR_CAL_RAW / FSR_CAL_MN and
 * rounded to the nearest mN. Exact at the table points, never decreasing,
 * 0 below the first point, and the last segment's slope continues past the
 * last point. A reading above 4095 counts as 4095.
 */
int32_t blade_force_mn(uint16_t raw);

#endif
