/* LED0 stays on until the expected UART path is received, then blinks. */
#include <processor/processor.h>
#include <avr/io.h>
#include <util/delay.h>
#include <uart/uart.h>
#include <debug_uart/debug_uart.h>
#include <stdio.h>
#include <robot/state.h>
#include <uart/protocol.h>
#include <robot/path.h>
#include <sensors/motor/motor.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#define M_PI 3.14159265358979323846

void setup(void) {
    debug_uart_init();
    init_motor_encoder();

    sei(); // for motor readings
}

int main(void) {
    /* Run directly from the default 4 MHz oscillator (no /6 prescaler). */
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();
    
    int32_t interrupt_count;

    while (1) {
        // if (currentState.currentOp == WAITING) {
        //     receivePath();
        //     currentState.currentOp = SEEKING;
        // } else if(currentState.currentOp == SEEKING) {
            //make it GO


            //take feedback
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                    interrupt_count = interrupts_since_last_rotation;
                    interrupts_since_last_rotation = 0; //consume interrupts
            }

            double revs = 
                ((double)interrupt_count / (double)INTERRUPTS_PER_WHEEL_ROTATION);            
            
            double distance_travelled = revs * (2 * M_PI * WHEEL_RADIUS);
            
            
            printf("Distance Travelled %f cm\n", distance_travelled);
        }

    // }
}
