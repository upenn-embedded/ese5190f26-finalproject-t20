#include "encoder.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "config.h"
#include "encoder_isr.h"
#include "pins.h"
#include "quad.h"

volatile int32_t enc_raw_left;
volatile int32_t enc_raw_right;
volatile int32_t enc_latched_left;
volatile int32_t enc_latched_right;

static volatile uint16_t enc_errors;
static uint8_t prev_left; /* last two-bit state of each wheel, used only in the ISR */
static uint8_t prev_right;

void
encoder_init(void) {
    ENC_PORT.DIRCLR = ENC_ALL_bm;

    /*
     * Interrupt on both edges of all four channels: that is 4x decoding.
     * The encoder board has its own 3.3 k pull-ups to the encoder supply.
     * The internal pull-ups are on as well so an unplugged encoder reads a
     * steady level instead of floating and generating interrupts.
     */
    for (uint8_t pin = 0; pin < 8u; pin++) {
        if (ENC_ALL_bm & (uint8_t) (1u << pin)) {
            ENC_PINCTRL(pin) = PORT_PULLUPEN_bm | PORT_ISC_BOTHEDGES_gc;
        }
    }

    uint8_t in = ENC_VPORT.IN;
    prev_left = (uint8_t) ((in >> ENC_LEFT_SHIFT) & 3u);
    prev_right = (uint8_t) ((in >> ENC_RIGHT_SHIFT) & 3u);
    ENC_PORT.INTFLAGS = ENC_ALL_bm; /* drop anything latched while configuring */
}

ISR(ENC_PORT_vect) {
    /*
     * Clear the flags first, then read the pins. An edge that arrives after
     * the clear sets its flag again and the handler runs once more, so no
     * edge is lost. That second run sees no change and adds nothing.
     *
     * The flags are cleared by writing ones to PORTx.INTFLAGS. They are not
     * cleared on entry, so without this the handler would run forever.
     */
    ENC_PORT.INTFLAGS = ENC_PORT.INTFLAGS;
    uint8_t in = ENC_VPORT.IN;

    uint8_t left = (uint8_t) ((in >> ENC_LEFT_SHIFT) & 3u);
    if (left != prev_left) {
        int8_t step = quad_step(prev_left, left);
        prev_left = left;
        if (step == QUAD_INVALID) {
            enc_errors++;
        } else {
            enc_raw_left += step;
        }
    }

    uint8_t right = (uint8_t) ((in >> ENC_RIGHT_SHIFT) & 3u);
    if (right != prev_right) {
        int8_t step = quad_step(prev_right, right);
        prev_right = right;
        if (step == QUAD_INVALID) {
            enc_errors++;
        } else {
            enc_raw_right += step;
        }
    }
}

void
encoder_get_latched(int32_t *left, int32_t *right) {
    uint8_t sreg = SREG;
    cli();
    int32_t l = enc_latched_left;
    int32_t r = enc_latched_right;
    SREG = sreg;

    *left = (ENC_LEFT_SIGN > 0) ? l : -l;
    *right = (ENC_RIGHT_SIGN > 0) ? r : -r;
}

void
encoder_get_now(int32_t *left, int32_t *right) {
    uint8_t sreg = SREG;
    cli();
    int32_t l = enc_raw_left;
    int32_t r = enc_raw_right;
    SREG = sreg;

    *left = (ENC_LEFT_SIGN > 0) ? l : -l;
    *right = (ENC_RIGHT_SIGN > 0) ? r : -r;
}

uint16_t
encoder_error_count(void) {
    uint8_t sreg = SREG;
    cli();
    uint16_t n = enc_errors;
    SREG = sreg;
    return n;
}
