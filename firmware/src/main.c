/*
 * Minimal bare-metal blink for the AVR128DB48 Curiosity Nano.
 *
 * LED0 is connected to PB3 and is active low. The program uses the
 * processor's default 4 MHz high-frequency oscillator, disables the reset
 * clock divider, and toggles the LED every 500 ms.
 */
#include <processor/processor.h>
#include <avr/io.h>
#include <util/delay.h>
#include <uart/uart.h>
#include <robot/state.h>
#include <uart/protocol.h>

void setup() {
    initialise_UART();
}

int main(void) {
    /* Run directly from the default 4 MHz oscillator (no /6 prescaler). */
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();
    
    // /* Set the output latch high before enabling PB3, so LED0 starts off. */
    // PORTB.OUTSET = PIN3_bm;
    // PORTB.DIRSET = PIN3_bm;

    // for (;;) {
    //     PORTB.OUTTGL = PIN3_bm;
    //     _delay_ms(500);
    // }


    while(1){
        if(currentState.currentOp == WAITING){
            //listen on UART
            receivePath();
        }


    }
}
