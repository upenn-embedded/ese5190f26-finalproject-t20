/*
 * motor.h - TB6612FNG dual H-bridge on TCA0 PWM.
 *
 * This header has no hardware includes, so drive.c can be built on the host
 * against a motor model. The register-level code is in motor.c, and the
 * inline brake for interrupt handlers is in motor_isr.h.
 *
 * Duty is a signed count: +MOTOR_DUTY_MAX is full forward, -MOTOR_DUTY_MAX
 * is full reverse, and 0 is a short brake (both motor terminals tied low).
 *
 * The interlock: motor_lock() (or motor_lock_isr() from an interrupt) brakes
 * both motors and makes motor_set() do nothing until motor_unlock(). The
 * cliff ISR and the STOP button use it, so the control loop cannot switch
 * the motors back on behind them.
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"

#define MOTOR_DUTY_MAX ((int16_t) PWM_PERIOD_COUNTS)

/* Sets up the pins and the PWM timer. Leaves the driver in standby. */
void motor_init(void);

/* Take the driver out of standby (STBY high) or put it back (outputs off). */
void motor_enable(void);
void motor_disable(void);

/* Drive both motors. Values past the limits are clamped. Ignored while locked. */
void motor_set(int16_t left, int16_t right);

/* Short brake on both motors. */
void motor_brake(void);

void motor_lock(void);
void motor_unlock(void);
bool motor_locked(void);

#endif
