/* Short, command-triggered motor run with encoder counts on Nano USB CDC. */
#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdint.h>
#include <stdio.h>
#include <util/atomic.h>
#include <util/delay.h>

#include <debug_uart/debug_uart.h>
#include <motor/motor.h>

static void
stop_motors(void) {
    set_left_motor_duty(0, 0);
    set_right_motor_duty(0, 0);
}

static void
print_counts(void) {
    int32_t left, right;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        left = interrupts_since_last_rotation[0];
        right = interrupts_since_last_rotation[1];
    }
    printf("left=%ld right=%ld\n", (long) left, (long) right);
}

int
main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    debug_uart_init();
    init_motor_encoder();
    init_motor_driver();
    stop_motors();
    sei();
    printf("Encoder test: z=zero, p=print counts, l/r/b=forward, L/R=reverse, s=stop. Motor runs are 1 s at 50%% PWM.\n");
    for (;;) {
        if (!(USART3.STATUS & USART_RXCIF_bm))
            continue;
        char cmd = (char) USART3.RXDATAL;
        if (cmd == 's') {
            stop_motors();
            printf("Stopped\n");
            continue;
        }
        if (cmd == 'z') {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                interrupts_since_last_rotation[0] = 0;
                interrupts_since_last_rotation[1] = 0;
            }
            printf("Counts zeroed\n");
            continue;
        }
        if (cmd == 'p') {
            print_counts();
            continue;
        }
        if (cmd != 'l' && cmd != 'r' && cmd != 'b' && cmd != 'L' && cmd != 'R')
            continue;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            interrupts_since_last_rotation[0] = 0;
            interrupts_since_last_rotation[1] = 0;
        }
        set_left_motor_duty(cmd == 'l' || cmd == 'b' || cmd == 'L' ? 128 : 0, cmd == 'L');
        set_right_motor_duty(cmd == 'r' || cmd == 'b' || cmd == 'R' ? 128 : 0, cmd == 'R');
        printf("Running %c\n", cmd);
        for (uint8_t step = 0; step < 10; ++step) {
            _delay_ms(100);
            printf("%u00 ms: ", step + 1);
            print_counts();
        }
        stop_motors();
        printf("Stopped automatically\n");
    }
}
