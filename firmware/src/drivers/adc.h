/*
 * adc.h - ADC0 scan of the eight analog inputs on PORTD: the four cliff
 * sensors, the blade force sensor (FSR), the IR range sensor and the 5 V rail.
 *
 * The 1 ms timer interrupt starts a scan of PD0 to PD7. Each result arrives
 * in the ADC interrupt, which hands the cliff readings to cliff.c and brakes
 * the motors right there if one of them sees an edge (SRS-07). The main loop
 * is not involved, so the brake works even if the loop is stuck.
 *
 * The motors start locked. They can be unlocked only while every cliff
 * sensor has been read recently and reads safe.
 *
 * The cliff sensors come first in every scan, so the brake reacts as fast
 * as it did before the other inputs were added. The other four inputs are
 * only measured: the interrupt adds each finished scan to a running sum,
 * and adc_take_analog() hands the main loop their averages once per control
 * tick (about ten scans) and starts the sums over.
 *
 * Every reading is a 12-bit count with VDD as the reference.
 */
#ifndef ADC_H
#define ADC_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"

/* What the "a" command and its A line show: the four cliffs and the raw FSR pin. */
#define ADC_SENSOR_CHANNELS 5u
#define ADC_FSR_CHANNEL     4u

/* AINn is PDn. The scan converts AIN0 to AIN7 in this order. */
#define ADC_SCAN_CHANNELS   8u
#define ADC_FSR_RAW_CHANNEL 4u /* PD4, the FSR divider itself and OP1's positive input */
#define ADC_FSR_BUF_CHANNEL 5u /* PD5, OP1's output: the same voltage through the buffer */
#define ADC_IR_CHANNEL      6u /* PD6, the Sharp sensor through a 10 k / 10 k divider */
#define ADC_RAIL_CHANNEL    7u /* PD7, the 5 V rail through a 10 k / 10 k divider */

/* Tunable: belongs in config.h. VDD of the board, the ADC reference, in whole mV. MEASURE it with a meter for the rail reading. */
#define ADC_VREF_MV 3300u

#define ADC_FULL_SCALE 4095u /* the largest 12-bit reading */

typedef struct {
    uint16_t raw[ADC_SENSOR_CHANNELS]; /* PD0..3 cliff, PD4 FSR divider */
    uint16_t frames;
    uint16_t trip[4];
    uint16_t clear[4];
    uint8_t valid_mask; /* cliff channels only */
    uint8_t unsafe_mask;
    uint8_t latched_mask; /* cliff bits 0..3; bit 7 means stale ADC */
    uint8_t age_ms;
} adc_snapshot_t;

/* Averages of channels 4 to 7 over the scans since the previous adc_take_analog(), in ADC counts. */
typedef struct {
    uint16_t fsr;     /* the FSR as FSR_USE_BUFFER selects it: channel 5 if 1, channel 4 if 0 */
    uint16_t fsr_pin; /* channel 4, the divider itself */
    uint16_t ir;
    uint16_t rail;
    uint8_t frames; /* scans in the averages, 0 if none finished since the last call (then the latest samples) */
} adc_analog_t;

/* Call after motor_init() (and opamp_init()), before enabling interrupts. Locks the motors. */
void adc_init(void);
/* Call from the 1ms TCB0 ISR; starts one eight-channel scan without waiting. */
void adc_tick_isr(void);
void adc_snapshot(adc_snapshot_t *out);

/*
 * Main loop, once per control tick. Copies the sums and starts them over,
 * with interrupts off for about 8 us, then divides with interrupts on.
 * Only whole scans count. After 255 scans without a call the sums stop
 * growing, so the averages stay exact; frames then says 255. Call it from
 * one place only: every call starts the sums over for everyone.
 */
void adc_take_analog(adc_analog_t *out);

/* Caller MUST keep interrupts disabled across can_clear, clear_latch and
 * motor_unlock so a new cliff cannot arrive between the check and unlock.
 */
bool adc_can_clear(void);
void adc_clear_latch(void);
/* Volatile RAM setting, not saved over reset. Locks motors on success.
 * Only accept this configuration command while the drive is idle.
 */
bool adc_set_threshold(uint8_t sensor, uint16_t trip, uint16_t clear);

/*
 * Rail mV per ADC count, times 65536 and rounded. One count is
 * ADC_VREF_MV / 4096 at the pin, and the rail is RAIL_DIVIDER_X100 / 100
 * times the pin voltage. Times 65536 that is 16 times ADC_VREF_MV times
 * RAIL_DIVIDER_X100, divided by 100: 105600 for 3300 mV and a 10 k / 10 k
 * divider, exact. Any measured ADC_VREF_MV works. Where the factor has to
 * be rounded, that adds at most 0.03 mV at full scale.
 */
#define ADC_RAIL_MV_Q16 ((ADC_VREF_MV * (uint32_t) RAIL_DIVIDER_X100 * 16u + 50u) / 100u)

#if (ADC_VREF_MV * RAIL_DIVIDER_X100 * 16u + 50u) / 100u > 1048575u
#error "adc_rail_mv() needs a full-scale rail reading below 65.5 V"
#endif

/*
 * The 5 V rail in mV from a reading of PD7, rounded to the nearest mV.
 * Readings above full scale count as full scale. The product stays inside
 * 32 bits because the factor is at most 2^20 - 1 (checked above).
 */
static inline uint16_t
adc_rail_mv(uint16_t raw) {
    if (raw > ADC_FULL_SCALE) {
        raw = (uint16_t) ADC_FULL_SCALE;
    }
    return (uint16_t) (((uint32_t) raw * ADC_RAIL_MV_Q16 + 32768u) >> 16);
}

#endif
