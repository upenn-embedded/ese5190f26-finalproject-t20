#include "motor.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "motor_isr.h"
#include "pins.h"

/*
 * TB6612FNG control table (Toshiba datasheet), with STBY high:
 *
 *   IN1 IN2 PWM   output
 *    H   H   x    short brake
 *    H   L   H    forward          H   L   L    short brake
 *    L   H   H    reverse          L   H   L    short brake
 *    L   L   H    off (coast)
 *
 * So with the direction pins held and the PWM pin switching, the motor
 * alternates between driving and braking. That is the mode that makes speed
 * most nearly proportional to duty.
 *
 * Only OUTSET and OUTCLR are used on the motor port, never a read-modify-
 * write of OUT. A single write cannot be torn by an interrupt that brakes.
 */

#if PWM_PERIOD_COUNTS > 65535ul || PWM_PERIOD_COUNTS < 100ul
#error "PWM period does not fit TCA0 at this clock and frequency"
#endif

volatile uint8_t motor_lock_flag;

void
motor_init(void) {
    /* Standby first, and held there until motor_enable(). */
    MOTOR_STBY_PORT.OUTCLR = MOTOR_STBY_bm;
    MOTOR_STBY_PORT.DIRSET = MOTOR_STBY_bm;

    /* PWM pins low, direction pins high: short brake once standby is released. */
    MOTOR_PORT.OUTCLR = MOTOR_PWMA_bm | MOTOR_PWMB_bm;
    MOTOR_PORT.OUTSET = MOTOR_IN_ALL_bm;
    MOTOR_PORT.DIRSET = MOTOR_PWMA_bm | MOTOR_PWMB_bm | MOTOR_IN_ALL_bm;

    /* Route TCA0's outputs to the motor port. The TCA1 field of the register is kept. */
    PORTMUX.TCAROUTEA = (uint8_t) ((PORTMUX.TCAROUTEA & (uint8_t) ~PORTMUX_TCA0_gm) | MOTOR_TCA_ROUTE);

    /*
     * Single-slope PWM in normal 16-bit mode, clocked at 24 MHz:
     * period = PER + 1 = 1200 counts = 20 kHz, duty = CMPn / 1200.
     * CMPn = 0 is always low and CMPn = 1200 is always high.
     * Only WO0 and WO1 are enabled. WO2 would take over PC2 (AIN1).
     */
    TCA0.SINGLE.CTRLA = 0;
    TCA0.SINGLE.CTRLD = 0; /* not split mode */
    TCA0.SINGLE.CNT = 0;
    TCA0.SINGLE.PER = (uint16_t) (PWM_PERIOD_COUNTS - 1ul);
    TCA0.SINGLE.CMP0 = 0;
    TCA0.SINGLE.CMP1 = 0;
    TCA0.SINGLE.CTRLB = TCA_SINGLE_CMP0EN_bm | TCA_SINGLE_CMP1EN_bm | TCA_SINGLE_WGMODE_SINGLESLOPE_gc;
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1_gc | TCA_SINGLE_ENABLE_bm;

    motor_lock_flag = 0;
}

void
motor_enable(void) {
    MOTOR_STBY_PORT.OUTSET = MOTOR_STBY_bm;
}

void
motor_disable(void) {
    MOTOR_STBY_PORT.OUTCLR = MOTOR_STBY_bm;
}

static int16_t
clamp_duty(int16_t duty) {
    if (duty > MOTOR_DUTY_MAX) {
        return MOTOR_DUTY_MAX;
    }
    if (duty < -MOTOR_DUTY_MAX) {
        return -MOTOR_DUTY_MAX;
    }
    return duty;
}

void
motor_set(int16_t left, int16_t right) {
    /* Clamp before reversing: -INT16_MIN overflows a 16-bit AVR int. */
    left = clamp_duty(left);
    right = clamp_duty(right);
    left = (MOTOR_LEFT_SIGN > 0) ? left : (int16_t) -left;
    right = (MOTOR_RIGHT_SIGN > 0) ? right : (int16_t) -right;

    /* Work out every register value first, so interrupts are off only for the writes. */
    uint8_t set = 0;
    uint8_t clr = 0;
    if (left > 0) {
        set |= MOTOR_AIN1_bm;
        clr |= MOTOR_AIN2_bm;
    } else if (left < 0) {
        set |= MOTOR_AIN2_bm;
        clr |= MOTOR_AIN1_bm;
    }
    if (right > 0) {
        set |= MOTOR_BIN1_bm;
        clr |= MOTOR_BIN2_bm;
    } else if (right < 0) {
        set |= MOTOR_BIN2_bm;
        clr |= MOTOR_BIN1_bm;
    }
    uint16_t mag_left = (uint16_t) ((left < 0) ? -left : left);
    uint16_t mag_right = (uint16_t) ((right < 0) ? -right : right);

    /*
     * The lock check and the writes are one critical section. Otherwise an
     * interrupt could brake between the check and the writes, and the
     * writes would then undo its brake.
     *
     * A duty of zero leaves that motor's direction pins alone: with the PWM
     * pin low the driver brakes either way.
     */
    uint8_t sreg = SREG;
    cli();
    if (!motor_lock_flag) {
        /* Reversals pass through IN1=IN2=1 (brake), never 0/0 (coast). */
        MOTOR_PORT.OUTSET = set;
        MOTOR_PORT.OUTCLR = clr;
        /* The buffered registers take effect at the next PWM period, so no glitch. */
        TCA0.SINGLE.CMP0BUF = mag_left;
        TCA0.SINGLE.CMP1BUF = mag_right;
    }
    SREG = sreg;
}

void
motor_brake(void) {
    uint8_t sreg = SREG;
    cli();
    MOTOR_PORT.OUTSET = MOTOR_IN_ALL_bm;
    TCA0.SINGLE.CMP0BUF = 0;
    TCA0.SINGLE.CMP1BUF = 0;
    SREG = sreg;
}

void
motor_lock(void) {
    motor_lock_isr();
    motor_brake();
}

void
motor_unlock(void) {
    /*
     * The motors stay braked. They move again only when a new command
     * arrives. One critical section, so a brake from an interrupt cannot
     * land between the two steps and be half undone.
     */
    uint8_t sreg = SREG;
    cli();
    MOTOR_PORT.OUTSET = MOTOR_IN_ALL_bm;
    TCA0.SINGLE.CMP0BUF = 0;
    TCA0.SINGLE.CMP1BUF = 0;
    motor_lock_flag = 0;
    SREG = sreg;
}

bool
motor_locked(void) {
    return motor_lock_flag != 0u;
}
