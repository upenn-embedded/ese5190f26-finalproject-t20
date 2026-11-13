#include "fit.h"

void
fit_clear(fit_points_t *p) {
    p->n = 0;
}

void
fit_add(fit_points_t *p, int16_t duty, int16_t speed_x10) {
    if (p->n >= FIT_MAX_POINTS) {
        return;
    }
    p->duty[p->n] = duty;
    p->speed_x10[p->n] = speed_x10;
    p->n++;
}

static int16_t
sat16(int64_t v) {
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t) v;
}

bool
fit_line(const fit_points_t *p, int16_t min_speed_x10, fit_result_t *out) {
    /*
     * 64-bit sums. This runs once after a sweep with the motors stopped, so
     * the slow arithmetic does not matter, and there is no overflow to
     * reason about.
     */
    int64_t n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;

    for (uint8_t i = 0; i < p->n; i++) {
        if (p->speed_x10[i] < min_speed_x10) {
            continue;
        }
        int64_t x = p->duty[i];
        int64_t y = p->speed_x10[i];
        n++;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }

    out->k_q8 = 0;
    out->deadband = 0;
    out->used = (uint8_t) n;
    if (n < 3) {
        return false;
    }

    int64_t den = n * sxx - sx * sx;
    int64_t num = n * sxy - sx * sy;
    if (den <= 0 || num <= 0) {
        return false;
    }

    /* speed = slope * duty + intercept, and the deadband is where speed = 0. */
    int64_t k_q8 = (num * 256 + den / 2) / den;
    if (k_q8 <= 0 || k_q8 > INT32_MAX) {
        return false;
    }
    /* intercept = (sy - slope * sx) / n, deadband = -intercept / slope */
    int64_t deadband = (sx * num - sy * den) / (n * num);

    out->k_q8 = (int32_t) k_q8;
    out->deadband = sat16(deadband);
    return true;
}

void
fit_gains(int32_t k_q8, uint8_t loop_gain_x10, uint16_t integral_time_ms, int16_t *kp_q8, int16_t *ki_q8) {
    if (k_q8 <= 0 || integral_time_ms == 0u) {
        *kp_q8 = 0;
        *ki_q8 = 0;
        return;
    }
    /* kp = (loop_gain_x10 / 10) / (k_q8 / 256), expressed in Q8: * 256 again. */
    int64_t kp = ((int64_t) loop_gain_x10 * 65536 + (int64_t) k_q8 * 5) / ((int64_t) k_q8 * 10);
    int64_t ki = (kp * 1000 + integral_time_ms / 2) / integral_time_ms;

    *kp_q8 = sat16(kp);
    *ki_q8 = sat16(ki);
}
