/* LED0 stays on until the expected UART path is received, then blinks. */
#include <processor/processor.h>
#include <avr/io.h>
#include <util/delay.h>
#include <uart/uart.h>
#include <robot/state.h>
#include <uart/protocol.h>
#include <robot/path.h>

void setup(void) {
    PORTB.OUTCLR = PIN3_bm;  // LED0 is active low.
    PORTB.DIRSET = PIN3_bm;
    initialise_UART();
}

int main(void) {
    /* Run directly from the default 4 MHz oscillator (no /6 prescaler). */
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();


    bool pathVerified = false;
    while (1) {
        if (pathVerified) {
            _delay_ms(500);
            PORTB.OUTTGL = PIN3_bm;
        } else if (currentState.currentOp == WAITING) {
            receivePath();
            PathPoint first, second;
            if (getPathLength() == 2 &&
                getPathPoint(0, &first) &&
                getPathPoint(1, &second) &&
                first.x == 1 && first.y == 2 && first.coordType == PATH &&
                second.x == 3 && second.y == 4 && second.coordType == PATH) {
                pathVerified = true;
            }
        }
    }
}
