/*
 * range.h - distance ahead from the Sharp GP2Y0A41SK0F IR range sensor.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 * The main loop calls range_update() once per 10 ms control tick with the
 * IR average from adc_take_analog().
 *
 * The sensor's voltage falls as the target moves away, roughly in
 * proportion to 1 / distance, and it has short spikes. So each tick's
 * reading goes through a median of the last three ticks, which removes a
 * spike of one tick completely and lets a real change through one tick
 * later. The calibration table (IR_CAL_RAW / IR_CAL_MM in config.h, near
 * to far) is interpolated linearly in 1 / distance, not in distance, which
 * follows the curve between the points much more closely.
 *
 * Distances are mm from the sensor face to the target; IR_TO_BLADE_MM in
 * config.h is the step to the blade face. A reading below the farthest
 * table point means nothing is in range (RANGE_NONE). Closer than the
 * first point (4 cm) the output folds back and falls again, so a reading
 * cannot tell nearer from farther there: a reading at or above the first
 * point reports the nearest table distance.
 */
#ifndef RANGE_H
#define RANGE_H

#include <stdint.h>

#define RANGE_NONE (-1)

#define RANGE_MEDIAN_TICKS 3u

typedef struct {
    uint16_t raw;                      /* filtered ADC counts: the median of the last three per-tick averages */
    int16_t mm;                        /* sensor face to the target, RANGE_NONE when nothing is in range */
    uint16_t last[RANGE_MEDIAN_TICKS]; /* the last three per-tick averages; 0 (nothing in range) before the first ones */
    uint8_t next;                      /* the slot of last[] the next average replaces, the oldest */
} range_t;

void range_init(range_t *r);

/* Once per control tick, with the IR average of that tick. */
void range_update(range_t *r, uint16_t ir_avg);

/* Sensor face to the target in mm, rounded, through IR_CAL_RAW / IR_CAL_MM. Exact at the table points and never increasing with raw. */
int16_t range_raw_to_mm(uint16_t raw);

#endif
