#include "cliff.h"

#include "config.h"

#if CLIFF_CLEAR_RAW >= CLIFF_TRIP_RAW || CLIFF_TRIP_RAW > 4095u
#error "Cliff thresholds must satisfy clear < trip <= 4095"
#endif

void
cliff_init(volatile cliff_t *s) {
    for (uint8_t i = 0; i < CLIFF_COUNT; i++) {
        s->trip[i] = CLIFF_TRIP_RAW;
        s->clear[i] = CLIFF_CLEAR_RAW;
    }
    s->valid_mask = 0;
    s->unsafe_mask = CLIFF_ALL_MASK;
    s->latched_mask = 0;
    s->age_ms = CLIFF_STALE_MS;
}

bool
cliff_sample(volatile cliff_t *s, uint8_t channel, uint16_t raw) {
    if (channel >= CLIFF_COUNT) {
        return false;
    }
    uint8_t mask = (uint8_t) (1u << channel);
    s->valid_mask |= mask;
    if (raw >= s->trip[channel]) {
        s->unsafe_mask |= mask;
        s->latched_mask |= mask;
        return true;
    }
    if (raw <= s->clear[channel]) {
        s->unsafe_mask &= (uint8_t) ~mask;
    }
    return (s->unsafe_mask & mask) != 0u;
}

bool
cliff_tick(volatile cliff_t *s) {
    if (s->age_ms < UINT8_MAX) {
        s->age_ms++;
    }
    if (s->age_ms >= CLIFF_STALE_MS) {
        s->latched_mask |= CLIFF_STALE_MASK;
        return true;
    }
    return false;
}

void
cliff_frame_complete(volatile cliff_t *s) {
    s->age_ms = 0;
}

bool
cliff_can_clear(const volatile cliff_t *s) {
    return s->valid_mask == CLIFF_ALL_MASK && s->unsafe_mask == 0u && s->age_ms < CLIFF_STALE_MS;
}

bool
cliff_set_threshold(volatile cliff_t *s, uint8_t channel, uint16_t trip, uint16_t clear) {
    if (channel >= CLIFF_COUNT || clear >= trip || trip > 4095u) {
        return false;
    }
    uint8_t mask = (uint8_t) (1u << channel);
    s->trip[channel] = trip;
    s->clear[channel] = clear;
    s->valid_mask &= (uint8_t) ~mask;
    s->unsafe_mask |= mask;
    return true;
}
