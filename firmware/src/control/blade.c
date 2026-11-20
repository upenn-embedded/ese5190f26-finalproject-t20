#include "blade.h"

#include "config.h"

#define FULL_SCALE 4095u /* the largest 12-bit reading */

#if BLADE_CONTACT_OFF_RAW >= BLADE_CONTACT_RAW || BLADE_CONTACT_RAW > FULL_SCALE
#error "Blade contact levels must satisfy off < on <= 4095"
#endif
#if BLADE_OVERLOAD_OFF_RAW >= BLADE_OVERLOAD_RAW || BLADE_OVERLOAD_RAW > FULL_SCALE
#error "Blade overload levels must satisfy off < on <= 4095"
#endif
#if BLADE_CONTACT_TICKS < 1u || BLADE_CONTACT_TICKS > 255u || BLADE_RELEASE_TICKS < 1u || BLADE_RELEASE_TICKS > 255u || BLADE_OVERLOAD_TICKS < 1u || BLADE_OVERLOAD_TICKS > 255u
#error "Blade debounce counts must be between 1 and 255 ticks"
#endif
#if FSR_CAL_POINTS < 2u
#error "The FSR calibration table needs at least two points"
#endif

/*
 * The calibration table, raw counts rising and force not falling
 * (test_analog.c checks config.h for that). With readings capped at 4095,
 * x * rise below stays inside int32 for any rise under 524 N.
 */
static const uint16_t cal_raw[FSR_CAL_POINTS] = FSR_CAL_RAW;
static const int32_t cal_mn[FSR_CAL_POINTS] = FSR_CAL_MN;

int32_t
blade_force_mn(uint16_t raw) {
    if (raw < cal_raw[0]) {
        return 0;
    }
    if (raw > FULL_SCALE) {
        raw = (uint16_t) FULL_SCALE;
    }
    /* The segment that holds raw. Past the last point the last segment carries on. */
    uint8_t i = 0;
    while (i + 2u < FSR_CAL_POINTS && raw >= cal_raw[i + 1u]) {
        i++;
    }
    int32_t span = (int32_t) cal_raw[i + 1u] - (int32_t) cal_raw[i];
    int32_t rise = cal_mn[i + 1u] - cal_mn[i];
    int32_t x = (int32_t) raw - (int32_t) cal_raw[i];
    if (span <= 0) {
        return cal_mn[i + 1u]; /* a broken table with two equal raw points: never divide by zero */
    }
    /* x and rise are not negative, so adding half the span rounds to the nearest mN. */
    return cal_mn[i] + (x * rise + span / 2) / span;
}

/*
 * One tick of a debounced flag with two levels. A reading argues for the
 * other state when it is at or past that state's level: at or above on_raw
 * while the flag is clear, at or below off_raw while it is set. The flag
 * flips after enough such readings in a row. Any other reading, including
 * one between the levels, starts the count over.
 */
static bool
debounce(bool state, uint8_t *count, uint16_t raw, uint16_t on_raw, uint16_t off_raw, uint8_t set_ticks) {
    bool other = state ? (raw <= off_raw) : (raw >= on_raw);
    uint8_t needed = state ? (uint8_t) BLADE_RELEASE_TICKS : set_ticks;

    if (!other) {
        *count = 0;
        return state;
    }
    (*count)++;
    if (*count >= needed) {
        *count = 0;
        return !state;
    }
    return state;
}

void
blade_init(blade_t *b) {
    b->raw = 0;
    b->force_mn = blade_force_mn(0);
    b->contact = false;
    b->overload = false;
    b->contact_on = BLADE_CONTACT_RAW;
    b->contact_off = BLADE_CONTACT_OFF_RAW;
    b->overload_on = BLADE_OVERLOAD_RAW;
    b->overload_off = BLADE_OVERLOAD_OFF_RAW;
    b->contact_count = 0;
    b->overload_count = 0;
}

void
blade_update(blade_t *b, uint16_t fsr_avg) {
    b->raw = fsr_avg;
    b->force_mn = blade_force_mn(fsr_avg);
    b->contact = debounce(b->contact, &b->contact_count, fsr_avg, b->contact_on, b->contact_off, (uint8_t) BLADE_CONTACT_TICKS);
    b->overload = debounce(b->overload, &b->overload_count, fsr_avg, b->overload_on, b->overload_off, (uint8_t) BLADE_OVERLOAD_TICKS);
}

static bool
levels_ok(uint16_t on_raw, uint16_t off_raw) {
    return off_raw < on_raw && on_raw <= FULL_SCALE;
}

bool
blade_set_contact(blade_t *b, uint16_t on_raw, uint16_t off_raw) {
    if (!levels_ok(on_raw, off_raw)) {
        return false;
    }
    b->contact_on = on_raw;
    b->contact_off = off_raw;
    b->contact_count = 0;
    return true;
}

bool
blade_set_overload(blade_t *b, uint16_t on_raw, uint16_t off_raw) {
    if (!levels_ok(on_raw, off_raw)) {
        return false;
    }
    b->overload_on = on_raw;
    b->overload_off = off_raw;
    b->overload_count = 0;
    return true;
}
