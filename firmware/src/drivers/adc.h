/*
 * adc.h - ADC0 scan of the four cliff sensors and the FSR.
 *
 * The 1 ms timer interrupt starts a scan of PD0 to PD4. Each result arrives
 * in the ADC interrupt, which hands the cliff readings to cliff.c and brakes
 * the motors right there if one of them sees an edge (SRS-07). The main loop
 * is not involved, so the brake works even if the loop is stuck.
 *
 * The motors start locked. They can be unlocked only while every cliff
 * sensor has been read recently and reads safe.
 */
#ifndef ADC_H
#define ADC_H

#include <stdbool.h>
#include <stdint.h>

#define ADC_SENSOR_CHANNELS 5u
#define ADC_FSR_CHANNEL     4u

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

/* Call after motor_init(), before enabling interrupts. Locks the motors. */
void adc_init(void);
/* Call from the 1ms TCB0 ISR; starts one five-channel burst without waiting. */
void adc_tick_isr(void);
void adc_snapshot(adc_snapshot_t *out);

/* Caller MUST keep interrupts disabled across can_clear, clear_latch and
 * motor_unlock so a new cliff cannot arrive between the check and unlock.
 */
bool adc_can_clear(void);
void adc_clear_latch(void);
/* Volatile RAM setting, not saved over reset. Locks motors on success.
 * Only accept this configuration command while the drive is idle.
 */
bool adc_set_threshold(uint8_t sensor, uint16_t trip, uint16_t clear);

#endif
