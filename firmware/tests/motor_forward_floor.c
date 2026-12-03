/* Measure the lowest reliable commanded forward speed under normal load. */
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>
#include <debug_uart/debug_uart.h>
#include <sensors/motor/motor.h>

static void stop_motors(void) {
    set_left_motor_duty(0, 0);
    set_right_motor_duty(0, 0);
}

static void run_trial(uint8_t quarter_cm_s) {
    const double speed_cm_s = (double)quarter_cm_s / 4.0;
    const uint8_t pwm = (uint8_t)(speed_cm_s * 255.0 / 20.0);
    int32_t left, right;
    uint8_t completed = 1;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        interrupts_since_last_rotation[0] = 0;
        interrupts_since_last_rotation[1] = 0;
    }
    printf("Forward %u.%02u cm/s, PWM about %u, 750 ms\n",
           quarter_cm_s / 4, (quarter_cm_s % 4) * 25, pwm);
    set_left_motor_speed(speed_cm_s);
    set_right_motor_speed(speed_cm_s);

    for (uint8_t tick = 0; tick < 75; ++tick) {
        _delay_ms(10);
        if (USART3.STATUS & USART_RXCIF_bm && USART3.RXDATAL == 's') {
            completed = 0;
            break;
        }
    }
    stop_motors();
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        left = interrupts_since_last_rotation[0];
        right = interrupts_since_last_rotation[1];
    }
    printf("%s: left=%ld ticks, right=%ld ticks\n",
           completed ? "Complete" : "Stopped early", (long)left, (long)right);
}

int main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    debug_uart_init();
    init_motor_encoder();
    init_motor_driver();
    stop_motors();
    sei();

    printf("Forward floor test. Motors stay off until a command arrives.\n");
    printf("a-i: 1.0-5.0 cm/s in 0.5 steps; j: 1.25; k: 1.75; s: stop.\n");
    for (;;) {
        if (!(USART3.STATUS & USART_RXCIF_bm)) continue;
        const char command = (char)USART3.RXDATAL;
        if (command == 's') {
            stop_motors();
            printf("Stopped\n");
        } else if (command >= 'a' && command <= 'i') {
            run_trial((uint8_t)(4 + 2 * (command - 'a')));
        } else if (command == 'j') {
            run_trial(5);
        } else if (command == 'k') {
            run_trial(7);
        }
    }
}
