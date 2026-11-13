/*
 * speed.h - wheel speed from encoder counts sampled once per control tick.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * The estimator keeps the last SPEED_HIST_LEN count samples. A speed is the
 * count difference across a window of 1 to SPEED_MAX_WINDOW ticks:
 *
 *   - the 10-tick (100 ms) window is the "measured wheel speed" that the
 *     README defines and that SRS-02 is judged on
 *   - a shorter window feeds the PI loop, which cannot afford 50 ms of lag
 *
 * Speeds are int16 in units of 0.1 mm/s ("x10"), so 1000 means 100 mm/s.
 */
#ifndef SPEED_H
#define SPEED_H

#include <stdint.h>

#define SPEED_HIST_LEN   16u /* power of two */
#define SPEED_MAX_WINDOW (SPEED_HIST_LEN - 1u)

typedef struct {
    int32_t hist[SPEED_HIST_LEN];
    uint8_t head;      /* index of the newest sample */
    int32_t k_q12;     /* 0.1 mm/s per (count per tick), Q12 */
    int32_t delta_max; /* largest |count difference| that does not overflow */
} speed_est_t;

/*
 * Start at rest: every history slot holds count_now, so all windows read 0.
 * nm_per_count is the wheel travel per encoder count in nanometers, and
 * tick_hz is how often speed_push() will be called.
 */
void speed_init(speed_est_t *s, int32_t count_now, uint32_t nm_per_count, uint16_t tick_hz);

/* Record the encoder count for this control tick. Call exactly once per tick. */
void speed_push(speed_est_t *s, int32_t count_now);

/* Speed over the last `ticks` ticks in 0.1 mm/s, saturated to int16. */
int16_t speed_window_x10(const speed_est_t *s, uint8_t ticks);

/* Encoder counts to tenths of a millimeter, saturated to int32. Slow (64-bit). */
int32_t speed_counts_to_mm_x10(int32_t counts, uint32_t nm_per_count);

/* Millimeters to encoder counts, saturated to int32. Slow (64-bit). */
int32_t speed_mm_to_counts(int32_t mm, uint32_t nm_per_count);

#endif
