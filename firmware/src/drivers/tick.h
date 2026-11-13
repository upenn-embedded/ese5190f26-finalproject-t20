/*
 * tick.h - system clock setup and the TCB0 time base.
 *
 * TCB0 interrupts every 1 ms. A 16-bit TCB cannot count a 10 ms period at
 * 24 MHz (its longest period is 5.46 ms), so the 10 ms control tick is every
 * tenth interrupt. On that interrupt the encoder counts are latched, which
 * keeps the speed sampling interval exact.
 */
#ifndef TICK_H
#define TICK_H

#include <stdint.h>

/* Switch the main clock to the internal oscillator at 24 MHz. Call first. */
void clock_init(void);

void tick_init(void);

/*
 * How many 10 ms control ticks have fired since the last call: 0 if it is
 * not time yet, 1 normally, more than 1 if the main loop fell behind.
 */
uint8_t tick_take(void);

/* Milliseconds and microseconds since tick_init(). Both wrap. */
uint32_t tick_ms(void);
uint32_t tick_us(void);

#endif
