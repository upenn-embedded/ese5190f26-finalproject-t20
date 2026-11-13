/*
 * looptime.h - statistics on how regularly the control task starts (SRS-01).
 *
 * Pure C with no hardware access, so the unit tests can run it.
 *
 * main.c measures the time between two control task starts and passes it to
 * looptime_period(). The "t" command prints the statistics and starts a new
 * window with looptime_reset().
 */
#ifndef LOOPTIME_H
#define LOOPTIME_H

#include <stdint.h>

typedef struct {
    uint32_t count;           /* periods measured in this window */
    int32_t deviation_sum_us; /* sum of (period - nominal), used for the average */
    uint16_t min_us;
    uint16_t max_us;
    uint16_t out_of_band; /* periods outside nominal +/- 1 ms */
    uint16_t overruns;    /* control ticks that were skipped because the loop was late */
    uint16_t exec_max_us; /* longest time spent in one control tick */
} looptime_t;

void looptime_reset(looptime_t *t);

/* Record one measured period. Returns the period clamped to 16 bits, for the telemetry line. */
uint16_t looptime_period(looptime_t *t, uint32_t period_us);

void looptime_overrun(looptime_t *t);
void looptime_exec(looptime_t *t, uint32_t exec_us);

/* Average period of the window, or 0 if nothing was measured yet. */
uint32_t looptime_average_us(const looptime_t *t);

#endif
