#include "range.h"

#include "config.h"

#if IR_CAL_POINTS < 2u
#error "The IR calibration table needs at least two points"
#endif
#if RANGE_MEDIAN_TICKS != 3u
#error "range_update() takes the median of exactly three ticks"
#endif

/*
 * The calibration table, near to far: raw counts falling and distances
 * rising (test_analog.c checks config.h for that). The products below stay
 * inside 32 bits for distances up to 1000 mm.
 */
static const uint16_t cal_raw[IR_CAL_POINTS] = IR_CAL_RAW;
static const int16_t cal_mm[IR_CAL_POINTS] = IR_CAL_MM;

int16_t
range_raw_to_mm(uint16_t raw) {
    if (raw >= cal_raw[0]) {
        return cal_mm[0]; /* at the peak of the curve, or folded back from closer */
    }
    if (raw < cal_raw[IR_CAL_POINTS - 1u]) {
        return RANGE_NONE;
    }
    /* The segment with cal_raw[i] > raw >= cal_raw[i + 1]. */
    uint8_t i = 0;
    while (i + 2u < IR_CAL_POINTS && raw < cal_raw[i + 1u]) {
        i++;
    }
    /*
     * Between the near point (r0, d0) and the far point (r1, d1), with
     * a = r0 - raw and b = raw - r1 counts to the two ends, 1 / d moves in a
     * straight line:
     *     1 / d = (b / d0 + a / d1) / (r0 - r1)
     * so  d = (r0 - r1) * d0 * d1 / (b * d1 + a * d0).
     * At raw = r0 (a = 0) this is exactly d0, at raw = r1 (b = 0) exactly
     * d1, and in between the denominator shrinks as raw falls, so d grows.
     */
    uint32_t span = (uint32_t) cal_raw[i] - cal_raw[i + 1u];
    uint32_t a = (uint32_t) cal_raw[i] - raw;
    uint32_t b = (uint32_t) raw - cal_raw[i + 1u];
    uint32_t d0 = (uint32_t) cal_mm[i];
    uint32_t d1 = (uint32_t) cal_mm[i + 1u];
    uint32_t num = span * d0 * d1;
    uint32_t den = b * d1 + a * d0;
    if (den == 0u) {
        return cal_mm[i + 1u]; /* only with a broken table (a 0 mm point): never divide by zero */
    }
    return (int16_t) ((num + den / 2u) / den);
}

/* The middle one of three values. */
static uint16_t
median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) {
        uint16_t t = a;
        a = b;
        b = t;
    }
    /* Now a <= b. If b <= c too, b is in the middle. Otherwise b is the largest and the middle is the larger of the other two. */
    if (b <= c) {
        return b;
    }
    return (a > c) ? a : c;
}

void
range_init(range_t *r) {
    for (uint8_t i = 0; i < RANGE_MEDIAN_TICKS; i++) {
        r->last[i] = 0;
    }
    r->next = 0;
    r->raw = 0;
    r->mm = range_raw_to_mm(0); /* RANGE_NONE: nothing measured yet */
}

void
range_update(range_t *r, uint16_t ir_avg) {
    if (r->next >= RANGE_MEDIAN_TICKS) {
        r->next = 0; /* only if range_init() was skipped: the write below stays inside last[] */
    }
    r->last[r->next] = ir_avg;
    r->next++;
    if (r->next >= RANGE_MEDIAN_TICKS) {
        r->next = 0;
    }
    r->raw = median3(r->last[0], r->last[1], r->last[2]);
    r->mm = range_raw_to_mm(r->raw);
}
