#include "tick.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "adc.h"
#include "config.h"
#include "encoder_isr.h"

#define TCB_COUNTS_PER_TICK (F_CPU_HZ / TICK_HZ)   /* 24000 */
#define TCB_COUNTS_PER_US   (F_CPU_HZ / 1000000ul) /* 24 */

#if TCB_COUNTS_PER_TICK > 65536ul
#error "The 1 ms tick does not fit in the 16-bit TCB0 at this clock"
#endif

static volatile uint32_t ms_now;
static volatile uint8_t ms_in_period;
static volatile uint8_t control_pending;

void
clock_init(void) {
    /*
     * After reset the chip runs from the internal oscillator at 4 MHz with
     * no prescaler. The frequency select is behind the configuration change
     * protection, so the write must follow the unlock key within four
     * instructions. _PROTECTED_WRITE does both.
     */
    _PROTECTED_WRITE(CLKCTRL.OSCHFCTRLA, CLKCTRL_FRQSEL_24M_gc);
}

void
tick_init(void) {
    TCB0.CTRLA = 0;
    TCB0.CTRLB = TCB_CNTMODE_INT_gc; /* periodic interrupt, no output pin */
    TCB0.CCMP = (uint16_t) (TCB_COUNTS_PER_TICK - 1ul);
    TCB0.CNT = 0;
    TCB0.INTFLAGS = TCB_CAPT_bm;
    TCB0.INTCTRL = TCB_CAPT_bm;
    TCB0.CTRLA = TCB_CLKSEL_DIV1_gc | TCB_ENABLE_bm;
}

ISR(TCB0_INT_vect) {
    TCB0.INTFLAGS = TCB_CAPT_bm; /* not cleared by hardware */

    ms_now++;
    adc_tick_isr();
    if (++ms_in_period >= CONTROL_MS) {
        ms_in_period = 0;
        encoder_latch_isr();
        if (control_pending < 255u) {
            control_pending++;
        }
    }
}

uint8_t
tick_take(void) {
    /* A single byte, but read-then-clear must not lose a tick in between. */
    uint8_t sreg = SREG;
    cli();
    uint8_t n = control_pending;
    control_pending = 0;
    SREG = sreg;
    return n;
}

uint32_t
tick_ms(void) {
    uint8_t sreg = SREG;
    cli();
    uint32_t ms = ms_now;
    SREG = sreg;
    return ms;
}

uint32_t
tick_us(void) {
    uint8_t sreg = SREG;
    cli();
    uint16_t cnt = TCB0.CNT;
    uint32_t ms = ms_now;
    /*
     * If the timer wrapped while interrupts were off, ms_now is one behind.
     * The flag says so. Read the counter again in that case, because the
     * first read may have been from before the wrap.
     */
    if (TCB0.INTFLAGS & TCB_CAPT_bm) {
        cnt = TCB0.CNT;
        ms++;
    }
    SREG = sreg;

    return ms * 1000ul + (uint32_t) (cnt / (uint16_t) TCB_COUNTS_PER_US);
}
