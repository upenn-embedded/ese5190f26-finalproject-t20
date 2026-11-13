#include "looptime.h"

#include "config.h"

#define NOMINAL_US   ((int32_t) CONTROL_MS * 1000)
#define TOLERANCE_US 1000 /* SRS-01: 10 ms +/- 1 ms */

/* One wild period must not dominate the average, so each deviation is limited to this. */
#define DEVIATION_LIMIT_US 60000

void
looptime_reset(looptime_t *t) {
    t->count = 0;
    t->deviation_sum_us = 0;
    t->min_us = UINT16_MAX;
    t->max_us = 0;
    t->out_of_band = 0;
    t->overruns = 0;
    t->exec_max_us = 0;
}

static uint16_t
clamp_u16(uint32_t v) {
    return (v > UINT16_MAX) ? UINT16_MAX : (uint16_t) v;
}

uint16_t
looptime_period(looptime_t *t, uint32_t period_us) {
    uint16_t period16 = clamp_u16(period_us);

    if (period16 < t->min_us) {
        t->min_us = period16;
    }
    if (period16 > t->max_us) {
        t->max_us = period16;
    }
    if (period_us < (uint32_t) (NOMINAL_US - TOLERANCE_US) || period_us > (uint32_t) (NOMINAL_US + TOLERANCE_US)) {
        if (t->out_of_band < UINT16_MAX) {
            t->out_of_band++;
        }
    }

    /*
     * The average is kept as a sum of small deviations from 10 ms. A plain
     * sum of the periods themselves would overflow 32 bits after 71 minutes.
     * If the count or the sum ever reaches its limit, the window stops
     * growing and min, max and the counters above keep working.
     */
    int32_t deviation = (int32_t) period16 - NOMINAL_US;
    if (deviation > DEVIATION_LIMIT_US) {
        deviation = DEVIATION_LIMIT_US;
    }
    if (t->count < UINT32_MAX && t->deviation_sum_us < INT32_MAX - DEVIATION_LIMIT_US && t->deviation_sum_us > INT32_MIN + NOMINAL_US) {
        t->count++;
        t->deviation_sum_us += deviation;
    }
    return period16;
}

void
looptime_overrun(looptime_t *t) {
    if (t->overruns < UINT16_MAX) {
        t->overruns++;
    }
}

void
looptime_exec(looptime_t *t, uint32_t exec_us) {
    uint16_t exec16 = clamp_u16(exec_us);

    if (exec16 > t->exec_max_us) {
        t->exec_max_us = exec16;
    }
}

uint32_t
looptime_average_us(const looptime_t *t) {
    if (t->count == 0u) {
        return 0;
    }
    /* count can pass INT32_MAX only after years, so limiting it here costs nothing. */
    int32_t count = (t->count > (uint32_t) INT32_MAX) ? INT32_MAX : (int32_t) t->count;

    /* Round to nearest using the remainder. Adding count / 2 to the sum first could overflow. */
    int32_t mean_dev = t->deviation_sum_us / count;
    int32_t rest = t->deviation_sum_us % count;
    if (rest >= 0 && rest >= count - rest) {
        mean_dev++;
    } else if (rest < 0 && -rest >= count + rest) {
        mean_dev--;
    }

    return (uint32_t) (NOMINAL_US + mean_dev);
}
