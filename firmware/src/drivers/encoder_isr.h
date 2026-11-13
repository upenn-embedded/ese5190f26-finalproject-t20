/*
 * encoder_isr.h - the encoder state the interrupt handlers share.
 *
 * AVR only. Include this from interrupt code that needs to latch the
 * counts. Everything else uses encoder.h.
 */
#ifndef ENCODER_ISR_H
#define ENCODER_ISR_H

#include <stdint.h>

/* Raw counts as wired, before ENC_*_SIGN is applied. Written only in the encoder ISR. */
extern volatile int32_t enc_raw_left;
extern volatile int32_t enc_raw_right;

/* Copies taken at the 10 ms tick. */
extern volatile int32_t enc_latched_left;
extern volatile int32_t enc_latched_right;

/*
 * Call only from an interrupt handler. Interrupts do not nest here, so the
 * encoder ISR cannot change the counts halfway through the copy.
 */
static inline void
encoder_latch_isr(void) {
    enc_latched_left = enc_raw_left;
    enc_latched_right = enc_raw_right;
}

#endif
