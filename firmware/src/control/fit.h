/*
 * fit.h - straight-line fit of the duty sweep, and the PI gains it implies.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * The sweep gives (duty, speed) points. Above the deadband a DC motor's
 * speed is close to a straight line in duty:
 *
 *   speed = k * (duty - deadband)
 *
 * fit_line() finds k and the deadband by least squares over the points
 * where the wheel was actually turning. fit_gains() turns k into PI gains
 * with the rule in config.h.
 */
#ifndef FIT_H
#define FIT_H

#include <stdbool.h>
#include <stdint.h>

#define FIT_MAX_POINTS 16u

typedef struct {
    int16_t duty[FIT_MAX_POINTS];
    int16_t speed_x10[FIT_MAX_POINTS];
    uint8_t n;
} fit_points_t;

typedef struct {
    int32_t k_q8;     /* 0.1 mm/s per duty count, Q8 */
    int16_t deadband; /* duty counts where the fitted line crosses zero speed */
    uint8_t used;     /* points that went into the fit */
} fit_result_t;

void fit_clear(fit_points_t *p);

/* Add one point. Extra points past FIT_MAX_POINTS are ignored. */
void fit_add(fit_points_t *p, int16_t duty, int16_t speed_x10);

/*
 * Fit the points whose speed is at least min_speed_x10. Returns false if
 * fewer than three such points exist or the slope is not positive, which
 * means the sweep did not produce usable data.
 */
bool fit_line(const fit_points_t *p, int16_t min_speed_x10, fit_result_t *out);

/*
 * PI gains for a motor with slope k_q8:
 *   kp = loop_gain / k        ki = kp / integral_time
 * Both results are Q8 and saturate at INT16_MAX.
 */
void fit_gains(int32_t k_q8, uint8_t loop_gain_x10, uint16_t integral_time_ms, int16_t *kp_q8, int16_t *ki_q8);

#endif
