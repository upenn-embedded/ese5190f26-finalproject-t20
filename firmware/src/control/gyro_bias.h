/*
 * gyro_bias.h - measures the gyro's zero offset while the robot stands still.
 *
 * Pure C with no hardware access, so the unit tests can run it. Samples are
 * averaged over a two second window. The window restarts if the robot moves
 * or if the readings spread too far apart to trust.
 */
#ifndef GYRO_BIAS_H
#define GYRO_BIAS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t sum;
    uint32_t started_ms;
    uint16_t count;
    int16_t min_raw;
    int16_t max_raw;
    int16_t bias_raw;
    bool ready;
} gyro_bias_t;

void gyro_bias_start(gyro_bias_t *s, uint32_t now_ms);
void gyro_bias_push(gyro_bias_t *s, int16_t raw, uint32_t now_ms, bool stationary);
int32_t gyro_bias_rate_mdps(const gyro_bias_t *s, int16_t raw);

#endif
