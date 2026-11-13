#include "gyro_bias.h"

#include "config.h"

void
gyro_bias_start(gyro_bias_t *s, uint32_t now_ms) {
    s->sum = 0;
    s->started_ms = now_ms;
    s->count = 0;
    s->min_raw = INT16_MAX;
    s->max_raw = INT16_MIN;
    s->bias_raw = 0;
    s->ready = false;
}

void
gyro_bias_push(gyro_bias_t *s, int16_t raw, uint32_t now_ms, bool stationary) {
    if (s->ready) {
        return;
    }
    if (!stationary) {
        gyro_bias_start(s, now_ms);
        return;
    }
    if (s->count == 0u) {
        s->started_ms = now_ms;
    }
    if (raw < s->min_raw) {
        s->min_raw = raw;
    }
    if (raw > s->max_raw) {
        s->max_raw = raw;
    }
    if ((int32_t) s->max_raw - s->min_raw > IMU_CAL_SPREAD_RAW) {
        gyro_bias_start(s, now_ms);
        return;
    }
    /* Bound the accumulation even if a caller supplies an unrealistic rate. */
    if (s->count == 1000u) {
        gyro_bias_start(s, now_ms);
        return;
    }
    s->sum += raw;
    s->count++;
    if (now_ms - s->started_ms >= IMU_CAL_MS && s->count >= IMU_CAL_MIN_SAMPLES) {
        s->bias_raw = (int16_t) (s->sum / (int32_t) s->count);
        s->ready = true;
    }
}

int32_t
gyro_bias_rate_mdps(const gyro_bias_t *s, int16_t raw) {
    if (!s->ready) {
        return 0;
    }
    /* LSM6DSOX at +/-250deg/s: 8.75 millidegrees/s per LSB. */
    return ((int32_t) raw - s->bias_raw) * 35 / 4;
}
