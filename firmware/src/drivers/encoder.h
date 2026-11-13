/*
 * encoder.h - two quadrature wheel encoders, 4x decoded in a pin interrupt.
 *
 * This header has no hardware includes, so drive.c can be built on the host
 * against a motor model.
 *
 * Counts are int32 and positive when the robot drives forward, for both
 * wheels. ENC_LEFT_SIGN and ENC_RIGHT_SIGN in config.h fix the wiring.
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

void encoder_init(void);

/*
 * The counts captured by the timer interrupt at the last 10 ms tick. The
 * control task uses these instead of reading the live counts, so the
 * sampling interval is exactly 10 ms even when the task itself starts a
 * little late.
 */
void encoder_get_latched(int32_t *left, int32_t *right);

/* The live counts, for printing. */
void encoder_get_now(int32_t *left, int32_t *right);

/* Transitions where both channels changed at once (a missed edge or noise). */
uint16_t encoder_error_count(void);

#endif
