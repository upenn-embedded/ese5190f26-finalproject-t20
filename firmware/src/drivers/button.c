#include "button.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "motor.h"
#include "motor_isr.h"
#include "pins.h"

#define DEBOUNCE_TICKS 3u /* 30 ms of a steady level */

static uint8_t stable_pressed;
static uint8_t same_count;

void
button_init(void) {
    /* SW0 pulls the pin to ground. The board has no pull-up for it. */
    SW0_PORT.DIRCLR = SW0_bm;
    SW0_PINCTRL = PORT_PULLUPEN_bm | PORT_ISC_FALLING_gc;
    SW0_PORT.INTFLAGS = SW0_bm;
}

ISR(SW0_PORT_vect) {
    uint8_t flags = SW0_PORT.INTFLAGS;
    SW0_PORT.INTFLAGS = flags;

    if (flags & SW0_bm) {
        motor_lock_isr();
    }
}

button_event_t
button_task(void) {
    uint8_t pressed = (SW0_PORT.IN & SW0_bm) ? 0u : 1u;

    if (pressed == stable_pressed) {
        same_count = 0;
        return BUTTON_NONE;
    }
    if (++same_count < DEBOUNCE_TICKS) {
        return BUTTON_NONE;
    }
    stable_pressed = pressed;
    same_count = 0;
    if (!pressed) {
        return BUTTON_NONE; /* released */
    }

    /* Also cover a button held at boot, when no falling edge occurred. */
    motor_lock();
    return BUTTON_STOPPED;
}
