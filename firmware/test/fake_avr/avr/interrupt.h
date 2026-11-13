/*
 * A stand-in for <avr/interrupt.h> for laptop builds.
 *
 * An interrupt handler becomes an ordinary function that a test can call by
 * its vector name, for example TCB0_INT_vect(). cli() and sei() only change
 * the interrupt bit of the fake SREG, which lets a test check that a driver
 * restores it.
 */
#ifndef FAKE_AVR_INTERRUPT_H
#define FAKE_AVR_INTERRUPT_H

#include <avr/io.h>

#define ISR(vector, ...)                                                                                                                                                                               \
    void vector(void);                                                                                                                                                                                 \
    void vector(void)

#define EMPTY_INTERRUPT(vector)                                                                                                                                                                        \
    void vector(void);                                                                                                                                                                                 \
    void vector(void) {}

#define cli() ((void) (SREG = (uint8_t) (SREG & (uint8_t) ~FAKE_SREG_I)))
#define sei() ((void) (SREG = (uint8_t) (SREG | FAKE_SREG_I)))

#endif
