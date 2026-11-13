/*
 * cliff.h - decides from the ADC readings whether a cliff sensor sees an edge.
 *
 * Pure C with no hardware access, so the unit tests can run it. adc.c calls
 * these functions from its interrupts and passes in its own state.
 *
 * A reading at or above "trip" means edge, and at or below "clear" means
 * surface. In between the previous answer is kept, which stops the result
 * from flickering near the threshold. A sensor that has never been read, or
 * readings that stop arriving, count as unsafe.
 */
#ifndef CLIFF_H
#define CLIFF_H

#include <stdbool.h>
#include <stdint.h>

#define CLIFF_COUNT      4u
#define CLIFF_ALL_MASK   0x0fu
#define CLIFF_STALE_MASK 0x80u

typedef struct {
    uint16_t trip[CLIFF_COUNT];
    uint16_t clear[CLIFF_COUNT];
    uint8_t valid_mask;
    uint8_t unsafe_mask;
    uint8_t latched_mask;
    uint8_t age_ms;
} cliff_t;

void cliff_init(volatile cliff_t *s);
bool cliff_sample(volatile cliff_t *s, uint8_t channel, uint16_t raw);
bool cliff_tick(volatile cliff_t *s);
void cliff_frame_complete(volatile cliff_t *s);
bool cliff_can_clear(const volatile cliff_t *s);
bool cliff_set_threshold(volatile cliff_t *s, uint8_t channel, uint16_t trip, uint16_t clear);

#endif
