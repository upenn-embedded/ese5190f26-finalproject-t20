#include "adc.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "cliff.h"
#include "config.h"
#include "motor_isr.h"
#include "pins.h"

/*
 * Scan timing. The ADC clock is 24 MHz / 24 = 1 MHz. One conversion is
 * assumed to take about 30 ADC clock cycles, so about 30 us: SAMPLEN + 2 =
 * 17 cycles to sample and about 13 for the 12-bit result. The result
 * interrupt then needs a few microseconds to start the next conversion.
 * A scan of all eight inputs therefore takes about 0.3 ms, well inside the
 * 1 ms between two ticks. Measure it again if the prescaler or SAMPCTRL
 * change.
 *
 * Channels 4 to 7, after the cliff sensors, are the ones summed for the
 * main loop. They are kept in pin order so a channel number minus
 * ANALOG_FIRST indexes the sums.
 */
#define ANALOG_FIRST ADC_FSR_RAW_CHANNEL
#define ANALOG_COUNT (ADC_SCAN_CHANNELS - ANALOG_FIRST)

#if ANALOG_FIRST != CLIFF_COUNT || ADC_FSR_BUF_CHANNEL != ANALOG_FIRST + 1u || ADC_IR_CHANNEL != ANALOG_FIRST + 2u || ADC_RAIL_CHANNEL != ANALOG_FIRST + 3u ||                                         \
    ADC_RAIL_CHANNEL + 1u != ADC_SCAN_CHANNELS
#error "The scan must be the cliff sensors, then the FSR pin, the FSR buffer, the IR sensor and the rail"
#endif
#if ADC_SENSOR_CHANNELS > ADC_SCAN_CHANNELS || ADC_FSR_CHANNEL != ADC_FSR_RAW_CHANNEL
#error "The A line reports the first five inputs of the scan"
#endif

static volatile cliff_t cliffs;
static volatile uint16_t samples[ADC_SCAN_CHANNELS]; /* the latest reading of every input */
static volatile uint16_t frames;
static volatile uint8_t channel;
static volatile bool busy;
static volatile uint8_t busy_ticks; /* how many 1 ms ticks the current scan has been running */

/* Channels 4..7 added up over whole scans, and how many scans that is. Restarted by adc_take_analog(). */
static volatile uint32_t analog_sum[ANALOG_COUNT];
static volatile uint8_t analog_frames;

void
adc_init(void) {
    ADC0.CTRLA = 0;
    ANALOG_PORT.DIRCLR = 0xff; /* PD0 to PD7 are all inputs */
    /* Keep a pull-up on each cliff input so an unplugged signal is unsafe.
     * This changes the divider loading: calibrate with these pull-ups on.
     */
    for (uint8_t i = 0; i < CLIFF_COUNT; i++) {
        *(&ANALOG_PORT.PIN0CTRL + i) = PORT_ISC_INPUT_DISABLE_gc | PORT_PULLUPEN_bm;
    }
    /*
     * PD4 to PD7 are measured voltages: the FSR divider, OP1's output and
     * the two 10 k / 10 k dividers. A pull-up would shift each of them, and
     * the digital input buffer is not needed on an analog pin.
     */
    for (uint8_t i = ANALOG_FIRST; i < ADC_SCAN_CHANNELS; i++) {
        *(&ANALOG_PORT.PIN0CTRL + i) = PORT_ISC_INPUT_DISABLE_gc;
    }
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
    /* Nothing has been measured yet. On the chip these are already zero after reset; the tests call this repeatedly. */
    for (uint8_t i = 0; i < ADC_SCAN_CHANNELS; i++) {
        samples[i] = 0;
    }
    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        analog_sum[i] = 0;
    }
    analog_frames = 0;
    motor_lock_isr();
}

void
adc_tick_isr(void) {
    if (cliff_tick(&cliffs)) {
        motor_lock_isr();
    }
    /*
     * A scan takes about 0.3 ms, so it is normally finished long before the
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

/*
 * Adds the scan that just finished to the sums. Every slot of channels 4..7
 * was written during this scan, because a scan always starts at channel 0.
 * Once 255 scans are in, the sums stop growing, so they always hold exactly
 * analog_frames whole scans and the average stays right. The main loop takes
 * them every 10 ms (about ten scans), so this only happens if it has been
 * stuck for a quarter of a second.
 */
static void
analog_add_scan(void) {
    if (analog_frames == UINT8_MAX) {
        return;
    }
    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        analog_sum[i] += samples[ANALOG_FIRST + i];
    }
    analog_frames++;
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
    if (n < ADC_SCAN_CHANNELS) {
        channel = n;
        ADC0.MUXPOS = n; /* AIN0..AIN7 are PD0..PD7, consecutive on PORTD */
        ADC0.COMMAND = ADC_STCONV_bm;
    } else {
        frames++;
        cliff_frame_complete(&cliffs);
        busy = false;
        analog_add_scan();
    }
}

/*
 * sum / n, rounded to the nearest count. Ten scans of 12-bit readings, the
 * usual case, fit in 16 bits, and a 16-bit division is several times faster
 * on the AVR than a 32-bit one, so that case gets its own path. The check
 * leaves room for the rounding term.
 */
static uint16_t
average(uint32_t sum, uint8_t n) {
    if (sum <= (uint32_t) (UINT16_MAX - n)) {
        return (uint16_t) (((uint16_t) sum + (uint16_t) (n / 2u)) / n);
    }
    return (uint16_t) ((sum + n / 2u) / n);
}

void
adc_take_analog(adc_analog_t *out) {
    uint32_t sum[ANALOG_COUNT];
    uint16_t latest[ANALOG_COUNT];
    uint16_t avg[ANALOG_COUNT];

    /*
     * Copy and restart in one go, so no scan can land between the two.
     * About 200 CPU cycles (8 us) with interrupts off, like adc_snapshot().
     */
    uint8_t sreg = SREG;
    cli();
    uint8_t n = analog_frames;
    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        sum[i] = analog_sum[i];
        latest[i] = samples[ANALOG_FIRST + i];
        analog_sum[i] = 0;
    }
    analog_frames = 0;
    SREG = sreg;

    /* The divisions run with interrupts on again. */
    for (uint8_t i = 0; i < ANALOG_COUNT; i++) {
        avg[i] = (n == 0u) ? latest[i] : average(sum[i], n);
    }
    out->fsr_pin = avg[ADC_FSR_RAW_CHANNEL - ANALOG_FIRST];
    out->fsr = avg[(FSR_USE_BUFFER ? ADC_FSR_BUF_CHANNEL : ADC_FSR_RAW_CHANNEL) - ANALOG_FIRST];
    out->ir = avg[ADC_IR_CHANNEL - ANALOG_FIRST];
    out->rail = avg[ADC_RAIL_CHANNEL - ANALOG_FIRST];
    out->frames = n;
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
