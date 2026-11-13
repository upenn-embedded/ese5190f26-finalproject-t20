/*
 * main.c - startup and the main loop of the DeskDozer firmware.
 *
 * How the firmware runs:
 *
 *   - TCB0 interrupts every 1 ms. It starts an ADC scan of the cliff
 *     sensors, and on every tenth interrupt it latches the encoder counts
 *     and flags a control tick.
 *   - The main loop is a simple cooperative scheduler. When a control tick
 *     is flagged it runs control_tick(), which toggles the timing pin,
 *     runs the motion task and prints telemetry. Between ticks it handles
 *     one byte of serial input and one step of the IMU driver per pass.
 *   - The interrupt handlers (timer, ADC, encoders, button, UARTs) each do
 *     one small job and return. The cliff brake and the STOP button act
 *     inside their interrupts, so they do not depend on this loop.
 *
 * Nothing in the main loop waits for anything.
 *
 * Where to look next:
 *   commands.c           the serial commands and everything that is printed
 *   control/drive.c      the motion modes and the wheel speed loops
 *   drivers/             one file per peripheral
 *   config.h, pins.h     every tunable number, and the pin map
 */
#include <avr/interrupt.h>
#include <avr/io.h>

#include "adc.h"
#include "bridge_uart.h"
#include "button.h"
#include "commands.h"
#include "config.h"
#include "drive.h"
#include "encoder.h"
#include "imu.h"
#include "looptime.h"
#include "motor.h"
#include "motor_isr.h"
#include "pins.h"
#include "tick.h"
#include "uart.h"

#define HEARTBEAT_TICKS 50u /* LED0 toggles every 0.5 s */

static looptime_t timing;      /* how regularly the control task starts (SRS-01) */
static uint32_t last_start_us; /* when the previous control tick started */
static bool have_last_start;
static uint8_t heartbeat;

/*
 * An interrupt fired that has no handler. That should never happen. The
 * C library's default is to jump to the reset vector, which on this chip
 * restarts main() with the timers still running and the CPU still marked
 * as inside an interrupt, so no interrupt is ever served again. Brake and
 * do a real reset instead. A reset tri-states every pin, and the pull-down
 * on STBY then keeps the motors off.
 *
 * SIM_BUILD is only for running the firmware in the MPLAB X simulator,
 * whose USART model raises an interrupt that the real chip does not.
 */
#ifdef SIM_BUILD
EMPTY_INTERRUPT(BADISR_vect);
#else
ISR(BADISR_vect) {
    motor_lock_isr();
    _PROTECTED_WRITE(RSTCTRL.SWRR, RSTCTRL_SWRST_bm);
    for (;;) {
    }
}
#endif

/* Everything that happens once per 10 ms. pending is how many ticks have fired since the last call. */
static void
control_tick(uint8_t pending) {
    TIMING_PORT.OUTTGL = TIMING_bm; /* SRS-01: one edge per task start, for the logic analyzer */

    uint32_t start_us = tick_us();
    uint32_t start_ms = tick_ms();
    uint16_t period_us = 0;

    if (have_last_start) {
        period_us = looptime_period(&timing, start_us - last_start_us);
    }
    last_start_us = start_us;
    have_last_start = true;

    if (pending > 1u) {
        looptime_overrun(&timing);
        /* The speed estimate assumes one sample every 10 ms. After a missed tick it is wrong, so stop. */
        if (drive_status()->mode != DRIVE_IDLE) {
            motor_lock();
        }
    }

    drive_task();

#ifdef CLIFF_BLOCK_TEST
    /*
     * SRS-07 test build only: freeze the main loop as soon as the motors are
     * driven. Interrupts stay on, so a cliff must still brake both motors.
     */
    if (drive_status()->duty_l != 0 || drive_status()->duty_r != 0) {
        for (;;) {
        }
    }
#endif

    if (button_task() == BUTTON_STOPPED) {
        commands_say("# STOP button");
    }

    commands_after_tick(start_ms, period_us);

    if (++heartbeat >= HEARTBEAT_TICKS) {
        heartbeat = 0;
        LED0_PORT.OUTTGL = LED0_bm;
    }

    looptime_exec(&timing, tick_us() - start_us);
}

int
main(void) {
    clock_init(); /* first, because the baud rates and timers depend on the clock */

    LED0_PORT.OUTSET = LED0_bm; /* off (the LED is active low) */
    LED0_PORT.DIRSET = LED0_bm;
    TIMING_PORT.OUTCLR = TIMING_bm;
    TIMING_PORT.DIRSET = TIMING_bm;

    motor_init(); /* driver in standby, inputs in the brake state */
    encoder_init();
    button_init();
    uart_init();
    bridge_uart_init();
    adc_init(); /* also locks the motors until the cliff sensors have been checked */
    imu_init();
    tick_init();
    looptime_reset(&timing);
    commands_init(&timing);

    uint8_t reset_flags = RSTCTRL.RSTFR;
    RSTCTRL.RSTFR = reset_flags; /* writing ones clears them, so the next boot shows only its own cause */

    sei();

    drive_init();
    motor_enable(); /* STBY high. The motors stay braked and locked. */
    commands_banner(reset_flags);

    for (;;) {
        uint8_t pending = tick_take();
        if (pending != 0u) {
            control_tick(pending);
        }
        commands_poll();
        commands_poll_bridge();

        /* The gyro bias may only be calibrated while the robot is standing still. */
        const drive_status_t *st = drive_status();
        imu_task(tick_ms(), st->mode == DRIVE_IDLE && st->spd_l_x10 == 0 && st->spd_r_x10 == 0);
    }
}
