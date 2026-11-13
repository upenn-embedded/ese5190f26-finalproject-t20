#include "adc.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "cliff.h"
#include "config.h"
#include "motor_isr.h"

static volatile cliff_t cliffs;
static volatile uint16_t samples[ADC_SENSOR_CHANNELS];
static volatile uint16_t frames;
static volatile uint8_t channel;
static volatile bool busy;
static volatile uint8_t busy_ticks; /* how many 1 ms ticks the current scan has been running */

void
adc_init(void) {
    ADC0.CTRLA = 0;
    PORTD.DIRCLR = PIN0_bm | PIN1_bm | PIN2_bm | PIN3_bm | PIN4_bm;
    /* Keep a pull-up on each cliff input so an unplugged signal is unsafe.
     * This changes the divider loading: calibrate with these pull-ups on.
     */
    for (uint8_t i = 0; i < CLIFF_COUNT; i++) {
        *(&PORTD.PIN0CTRL + i) = PORT_ISC_INPUT_DISABLE_gc | PORT_PULLUPEN_bm;
    }
    PORTD.PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;
    VREF.ADC0REF = VREF_REFSEL_VDD_gc;
    ADC0.CTRLB = ADC_SAMPNUM_NONE_gc;
    ADC0.CTRLC = ADC_PRESC_DIV24_gc; /* 1MHz ADC clock at 24MHz CLK_PER */
    ADC0.CTRLD = ADC_INITDLY_DLY32_gc;
    ADC0.SAMPCTRL = 15u; /* extra acquisition time for the dividers */
    ADC0.MUXPOS = ADC_MUXPOS_AIN0_gc;
    ADC0.INTFLAGS = ADC_RESRDY_bm;
    ADC0.INTCTRL = ADC_RESRDY_bm;
    ADC0.CTRLA = ADC_ENABLE_bm | ADC_RESSEL_12BIT_gc;
    cliff_init(&cliffs);
    frames = 0;
    busy = false;
    busy_ticks = 0;
    motor_lock_isr();
}

void
adc_tick_isr(void) {
    if (cliff_tick(&cliffs)) {
        motor_lock_isr();
    }
    /*
     * A scan takes about 0.2 ms, so it is normally finished long before the
     * next tick. If one is still marked busy after CLIFF_STALE_MS ticks, a
     * conversion was lost. The motors are locked by then (the stale check
     * above), so start a fresh scan instead of staying stuck forever.
     */
    if (busy && ++busy_ticks < CLIFF_STALE_MS) {
        return;
    }
    busy = true;
    busy_ticks = 0;
    channel = 0;
    ADC0.MUXPOS = ADC_MUXPOS_AIN0_gc;
    ADC0.COMMAND = ADC_STCONV_bm;
}

ISR(ADC0_RESRDY_vect) {
    uint16_t raw = ADC0.RES;
    ADC0.INTFLAGS = ADC_RESRDY_bm;
    uint8_t n = channel;
    samples[n] = raw;
    if (n < CLIFF_COUNT && cliff_sample(&cliffs, n, raw)) {
        /* Independent of the scheduler, PWM phase and current drive mode. */
        motor_lock_isr();
    }
    n++;
    if (n < ADC_SENSOR_CHANNELS) {
        channel = n;
        ADC0.MUXPOS = n; /* AIN0..AIN4 are consecutive on PORTD */
        ADC0.COMMAND = ADC_STCONV_bm;
    } else {
        frames++;
        cliff_frame_complete(&cliffs);
        busy = false;
    }
}

void
adc_snapshot(adc_snapshot_t *out) {
    uint8_t sreg = SREG;
    cli();
    for (uint8_t i = 0; i < ADC_SENSOR_CHANNELS; i++) {
        out->raw[i] = samples[i];
    }
    out->frames = frames;
    for (uint8_t i = 0; i < CLIFF_COUNT; i++) {
        out->trip[i] = cliffs.trip[i];
        out->clear[i] = cliffs.clear[i];
    }
    out->valid_mask = cliffs.valid_mask;
    out->unsafe_mask = cliffs.unsafe_mask;
    out->latched_mask = cliffs.latched_mask;
    out->age_ms = cliffs.age_ms;
    SREG = sreg;
}

bool
adc_can_clear(void) {
    return cliff_can_clear(&cliffs);
}

void
adc_clear_latch(void) {
    cliffs.latched_mask = 0;
}

bool
adc_set_threshold(uint8_t sensor, uint16_t trip, uint16_t clear) {
    uint8_t sreg = SREG;
    cli();
    bool ok = cliff_set_threshold(&cliffs, sensor, trip, clear);
    if (ok) {
        motor_lock_isr();
    }
    SREG = sreg;
    return ok;
}
