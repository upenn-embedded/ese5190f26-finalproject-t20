/*
 * pi.h - fixed-point PI speed controller with feedforward and anti-windup.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * Units:
 *   speed  int16, 0.1 mm/s  (1000 = 100 mm/s)
 *   output int16, PWM duty counts, -out_max .. +out_max
 *
 * output = feedforward(setpoint) + kp * error + ki * integral(error)
 *
 * The feedforward term is the duty the motor is expected to need at the
 * setpoint: a fixed offset to get past the deadband plus a part that grows
 * with speed. It does most of the work in a step, so the PI part only has
 * to correct what the feedforward gets wrong.
 */
#ifndef PI_H
#define PI_H

#include <stdint.h>

typedef struct {
    int16_t kp_q8;     /* duty counts per 0.1 mm/s of error, Q8 (256 = 1.0) */
    int16_t ki_q8;     /* duty counts per second per 0.1 mm/s of error, Q8 */
    int16_t kff_q8;    /* duty counts per 0.1 mm/s of setpoint, Q8 */
    int16_t ff_offset; /* duty counts added in the direction of travel */
    int16_t out_max;   /* output limit, duty counts (> 0) */
    uint16_t rate_hz;  /* how often pi_update() is called (> 0) */
} pi_gains_t;

typedef struct {
    int32_t integ_q8;  /* integral term, duty counts in Q8 */
    uint8_t saturated; /* 1 if the last output was clamped */
} pi_state_t;

void pi_reset(pi_state_t *s);

/*
 * One control step. Returns the signed duty.
 *
 * A setpoint of exactly 0 returns 0 and clears the integrator, so the
 * caller can brake without the integral term fighting it.
 */
int16_t pi_update(pi_state_t *s, const pi_gains_t *g, int16_t setpoint_x10, int16_t measured_x10);

#endif
