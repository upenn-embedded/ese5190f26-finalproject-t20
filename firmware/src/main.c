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
    initialise_UART();
    init_motor_encoder();
    init_motor_driver();
    set_left_motor_speed(255, 1);
    set_right_motor_speed(255, 0);
    sei(); // for motor readings
}

void interrupt_to_distance(int8_t motor, int32_t count){
    double revs = 
        ((double)count / (double)INTERRUPTS_PER_WHEEL_ROTATION);                    
    double distance_travelled = revs * (2 * M_PI * WHEEL_RADIUS);        
    printf("[%d] Distance Travelled %f cm\n", motor, distance_travelled);
}

int main(void) {
    /* Run directly from the default 4 MHz oscillator (no /6 prescaler). */
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();
    
    int32_t left_interrupt_count;
    int32_t right_interrupt_count;

    while (1) {
        // if (currentState.currentOp == WAITING) {
        //     receivePath();
        //     currentState.currentOp = SEEKING;
        // } else if(currentState.currentOp == SEEKING) {
            //make it GO


            //take feedback
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                    left_interrupt_count = interrupts_since_last_rotation[0];
                    right_interrupt_count = interrupts_since_last_rotation[1];

                    //consume interrupts
                    interrupts_since_last_rotation[0] = 0; 
                    interrupts_since_last_rotation[1] = 0;

            }

            interrupt_to_distance(0, left_interrupt_count);
            interrupt_to_distance(1, right_interrupt_count);
            
        }

    // }
}
