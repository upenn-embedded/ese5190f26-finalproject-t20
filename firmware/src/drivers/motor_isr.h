/*
 * motor_isr.h - brake both motors from an interrupt handler.
 *
 * AVR only. This is the hook for the cliff sensors (SRS-07) and the STOP
 * button (SRS-12):
 *
 *     #include "motor_isr.h"
 *     ...
 *     if (cliff_reading_past_threshold) {
 *         motor_lock_isr();
 *     }
 *
 * It costs two register writes and does not depend on the main loop or the
 * PWM timer. Driving IN1 and IN2 high together is the TB6612's short brake
 * whatever the PWM pin is doing. The lock flag then keeps motor_set() from
 * switching the motors back on until motor_unlock() is called.
 *
 * STBY stays high: pulling it low would let the motors coast instead.
 */
#ifndef MOTOR_ISR_H
#define MOTOR_ISR_H

#include <stdint.h>

#include "pins.h"

extern volatile uint8_t motor_lock_flag;

/* Safe from any interrupt handler, and from the main loop too (both writes are atomic). */
static inline void
motor_lock_isr(void) {
    MOTOR_PORT.OUTSET = MOTOR_IN_ALL_bm;
    motor_lock_flag = 1;
}

#endif
