/* Measure unloaded wheel speed or straight-line speed at full PWM. */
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

static int32_t read_count(uint8_t motor) {
    int32_t count;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = interrupts_since_last_rotation[motor];
    }
    return count;
}

static void run_wheel(char wheel) {
    uint8_t motor = wheel == 'l' ? 0 : 1;
    int32_t counts[3];

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        interrupts_since_last_rotation[0] = 0;
        interrupts_since_last_rotation[1] = 0;
    }

    printf("Running %c at full PWM for 3 s\n", wheel);
    if (motor == 0) set_left_motor_duty(255, 0);
    else set_right_motor_duty(255, 0);

    for (uint8_t second = 1; second <= 3; ++second) {
        for (uint8_t tick = 0; tick < 100; ++tick) {
            _delay_ms(10);
            if (USART3.STATUS & USART_RXCIF_bm) {
                if (USART3.RXDATAL == 's') {
                    stop_motors();
                    printf("Stopped early\n");
                    return;
                }
            }
        }

        counts[second - 1] = read_count(motor);
    }

    stop_motors();
    int32_t previous_count = 0;
    for (uint8_t second = 1; second <= 3; ++second) {
        int32_t count = counts[second - 1];
        printf("second %u: %ld ticks (total %ld)\n",
               second, (long)(count - previous_count), (long)count);
        previous_count = count;
    }
    printf("Stopped automatically\n");
}

static void run_both(void) {
    int32_t counts[2][2];

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        interrupts_since_last_rotation[0] = 0;
        interrupts_since_last_rotation[1] = 0;
    }

    printf("Running both wheels forward at full PWM for 2 s\n");
    set_left_motor_duty(255, 0);
    set_right_motor_duty(255, 0);

    for (uint8_t second = 0; second < 2; ++second) {
        for (uint8_t tick = 0; tick < 100; ++tick) {
            _delay_ms(10);
            if (USART3.STATUS & USART_RXCIF_bm) {
                if (USART3.RXDATAL == 's') {
                    stop_motors();
                    printf("Stopped early\n");
                    return;
                }
            }
        }

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            counts[second][0] = interrupts_since_last_rotation[0];
            counts[second][1] = interrupts_since_last_rotation[1];
        }
    }

    stop_motors();
    printf("second 1: left=%ld right=%ld ticks\n",
           (long)counts[0][0], (long)counts[0][1]);
    printf("second 2: left=%ld right=%ld ticks\n",
           (long)(counts[1][0] - counts[0][0]),
           (long)(counts[1][1] - counts[0][1]));
    printf("Stopped automatically\n");
}

int main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    debug_uart_init();
    init_motor_encoder();
    init_motor_driver();
    stop_motors();
    sei();

    printf("Top speed test: l/r=one lifted wheel, b=both wheels on floor, s=stop.\n");
    for (;;) {
        if (!(USART3.STATUS & USART_RXCIF_bm)) continue;
        char command = (char)USART3.RXDATAL;
        if (command == 's') {
            stop_motors();
            printf("Stopped\n");
        } else if (command == 'l' || command == 'r') {
            run_wheel(command);
        } else if (command == 'b') {
            run_both();
        }
    }
}
