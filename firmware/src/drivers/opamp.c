#include "opamp.h"

#include <avr/io.h>

#include "config.h"

/*
 * TIMEBASE is the number of peripheral clock cycles that last at least 1 us,
 * minus one (datasheet, OPAMP internal timer). The op amps time their
 * warm-up and settling with it. 24 MHz gives exactly 24 cycles, so 23.
 */
#define OPAMP_TIMEBASE_VALUE ((F_CPU_HZ + 999999ul) / 1000000ul - 1ul)

#if OPAMP_TIMEBASE_VALUE > 127ul
#error "OPAMP.TIMEBASE is a 7-bit field"
#endif

/*
 * Pins of the three op amps on this chip (device pack ATDF):
 *   OP0  PD1 +, PD3 -, PD2 out    PD1 to PD3 are cliff sensor inputs
 *   OP1  PD4 +, PD7 -, PD5 out    the FSR buffer
 *   OP2  PE1 +, PE3 -, PE2 out    PE3 is the control-task timing pin
 * So OP0 and OP2 must stay off, or their outputs would drive a cliff input
 * or a header pin. OP1's own negative input pin PD7 is not used either: the
 * feedback comes from inside, which leaves PD7 to the 5 V rail monitor.
 *
 * After OP0 and OP2 are switched off, the writes follow the datasheet's
 * initialization steps: the timebase, then the multiplexers and the mode of
 * the op amp, then the enable of the whole block last. No register here is
 * enable-protected. The OPnCAL registers hold the factory offset
 * calibration and are not touched.
 */
void
opamp_init(void) {
#if FSR_USE_BUFFER
    /* OP0 and OP2 off with their output drivers off (the reset value, written to be certain). */
    OPAMP.OP0CTRLA = 0;
    OPAMP.OP2CTRLA = 0;

    /* 23 at 24 MHz: one count of the internal timer is 1 us. */
    OPAMP.TIMEBASE = (uint8_t) OPAMP_TIMEBASE_VALUE;

    /* Rail-to-rail input range. The divider can swing from 0 V to near VDD; the reduced range saves power but does not cover all of that. */
    OPAMP.PWRCTRL = OPAMP_PWRCTRL_IRSEL_FULL_gc;

    /*
     * Positive input from the INP pin (PD4), negative input from OP1's own
     * output. Output tied to the inverting input is the unity-gain buffer:
     * PD5 follows PD4.
     */
    OPAMP.OP1INMUX = OPAMP_OP1INMUX_MUXPOS_INP_gc | OPAMP_OP1INMUX_MUXNEG_OUT_gc;

    /* Both ends of the resistor ladder disconnected: no gain network. The wiper setting does not matter then. */
    OPAMP.OP1RESMUX = OPAMP_OP1RESMUX_MUXTOP_OFF_gc | OPAMP_OP1RESMUX_MUXBOT_OFF_gc;

    /*
     * The settling time of this load is not known, and for that case the
     * datasheet asks for the largest value, 127 us. It only decides when
     * the SETTLED status flag sets. Nothing waits for it: the first ADC scan
     * starts with the first 1 ms tick after interrupts are enabled, long after.
     */
    OPAMP.OP1SETTLE = 127u; /* us, the largest value of the 7-bit SETTLE field */

    /* Output driver in normal mode on PD5, and on all the time (no event control, off in standby). */
    OPAMP.OP1CTRLA = OPAMP_OP1CTRLA_OUTMODE_NORMAL_gc | OPAMP_ALWAYSON_bm;

    /* Enable the block last. OP1 starts up now; OP0 and OP2 stay off because their ALWAYSON bits are clear. */
    OPAMP.CTRLA = OPAMP_ENABLE_bm;
#else
    /* The FSR is read on PD4 directly: the whole OPAMP block stays off (the reset value, written to be certain). */
    OPAMP.CTRLA = 0;
#endif
}
