/*
 * trig.h - fixed point sine, cosine, atan2 and integer square root.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * The AVR has no floating point unit, and the soft float routines take tens
 * of microseconds per call, so the odometry, the follower and the planners
 * use these instead.
 *
 * Angles are int32 microdegrees (1000000 = 1 degree). Headings follow the
 * board frame of README 5.1: counterclockwise from +x seen from above, so
 * 90000000 points along +y. sin and cos return Q14 values, which means
 * TRIG_ONE (16384) stands for 1.0.
 */
#ifndef TRIG_H
#define TRIG_H

#include <stdint.h>

#define TRIG_ONE       16384
#define TRIG_UDEG      1000000L   /* microdegrees per degree */
#define TRIG_HALF_TURN 180000000L /* 180 degrees */
#define TRIG_FULL_TURN 360000000L /* 360 degrees */

/* The same angle in (-180, +180] degrees. Works for every int32. */
int32_t trig_wrap(int32_t udeg);

/* Q14, within 2 counts of the true value for every angle. */
int16_t trig_sin(int32_t udeg);
int16_t trig_cos(int32_t udeg);

/*
 * Angle of the vector (x, y) in (-180, +180] degrees, within 0.005 degrees.
 * Any int32 inputs are fine. trig_atan2(0, 0) is 0.
 */
int32_t trig_atan2(int32_t y, int32_t x);

/* The largest r with r * r <= v. */
uint16_t trig_isqrt(uint32_t v);

#endif
