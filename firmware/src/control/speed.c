#include "speed.h"

/* Signed division that rounds to nearest instead of toward zero. den > 0. */
static int32_t
div_round32(int32_t num, int32_t den) {
    if (num >= 0) {
        return (num + den / 2) / den;
    }
    return -((-num + den / 2) / den);
}

static int64_t
div_round64(int64_t num, int64_t den) {
    if (num >= 0) {
        return (num + den / 2) / den;
    }
    return -((-num + den / 2) / den);
}

static int32_t
sat32(int64_t v) {
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t) v;
}

void
speed_init(speed_est_t *s, int32_t count_now, uint32_t nm_per_count, uint16_t tick_hz) {
    for (uint8_t i = 0; i < SPEED_HIST_LEN; i++) {
        s->hist[i] = count_now;
    }
    s->head = 0;

    /*
     * One count per tick is nm_per_count * tick_hz nm/s, and 0.1 mm/s is
     * 1e5 nm/s. Folding that into one Q12 factor here keeps the per-tick
     * math in 32 bits. 64-bit division costs the AVR hundreds of
     * microseconds, which the 10 ms control task cannot spend four times.
     */
    int64_t k = div_round64((int64_t) nm_per_count * (int64_t) tick_hz * 4096, 100000);
    if (k < 1) {
        k = 1;
    }
    if (k > INT32_MAX / 2) {
        k = INT32_MAX / 2;
    }
    s->k_q12 = (int32_t) k;

    /* Largest delta whose product with k_q12 still leaves room for rounding. */
    s->delta_max = (INT32_MAX / 2) / s->k_q12;
}

void
speed_push(speed_est_t *s, int32_t count_now) {
    s->head = (uint8_t) ((s->head + 1u) & (SPEED_HIST_LEN - 1u));
    s->hist[s->head] = count_now;
}

int16_t
speed_window_x10(const speed_est_t *s, uint8_t ticks) {
    if (ticks == 0u) {
        return 0;
    }
    if (ticks > SPEED_MAX_WINDOW) {
        ticks = (uint8_t) SPEED_MAX_WINDOW;
    }
    uint8_t old = (uint8_t) ((s->head + SPEED_HIST_LEN - ticks) & (SPEED_HIST_LEN - 1u));

    /* Unsigned subtraction so a wrapped 32-bit count still gives the right difference. */
    int32_t delta = (int32_t) ((uint32_t) s->hist[s->head] - (uint32_t) s->hist[old]);

    if (delta > s->delta_max) {
        return INT16_MAX;
    }
    if (delta < -s->delta_max) {
        return INT16_MIN;
    }

    int32_t v = div_round32(delta * s->k_q12, (int32_t) 4096 * (int32_t) ticks);

    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t) v;
}

int32_t
speed_counts_to_mm_x10(int32_t counts, uint32_t nm_per_count) {
    /* 0.1 mm is 100000 nm. */
    return sat32(div_round64((int64_t) counts * (int64_t) nm_per_count, 100000));
}

int32_t
speed_mm_to_counts(int32_t mm, uint32_t nm_per_count) {
    if (nm_per_count == 0u) {
        return 0;
    }
    /* 1 mm is 1000000 nm. */
    return sat32(div_round64((int64_t) mm * 1000000, (int64_t) nm_per_count));
}
