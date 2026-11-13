#include "pi.h"

void
pi_reset(pi_state_t *s) {
    s->integ_q8 = 0;
    s->saturated = 0;
}

int16_t
pi_update(pi_state_t *s, const pi_gains_t *g, int16_t setpoint_x10, int16_t measured_x10) {
    if (setpoint_x10 == 0 || g->rate_hz == 0u || g->out_max <= 0) {
        pi_reset(s);
        return 0;
    }

    /*
     * Every product below is widened to int32 first. On the AVR an int is
     * 16 bits, so kp_q8 * error would overflow without the casts.
     * Worst cases: 32767 * 65535 = 2.1e9, which still fits in int32.
     */
    int32_t error = (int32_t) setpoint_x10 - (int32_t) measured_x10;

    int32_t ff = ((int32_t) g->kff_q8 * (int32_t) setpoint_x10) / 256;
    ff += (setpoint_x10 > 0) ? (int32_t) g->ff_offset : -(int32_t) g->ff_offset;

    int32_t p = ((int32_t) g->kp_q8 * error) / 256;

    int32_t integ_limit = (int32_t) g->out_max * 256;
    int32_t integ_step = ((int32_t) g->ki_q8 * error) / (int32_t) g->rate_hz;
    if (integ_step > integ_limit) {
        integ_step = integ_limit;
    }
    if (integ_step < -integ_limit) {
        integ_step = -integ_limit;
    }
    int32_t integ_new = s->integ_q8 + integ_step;
    if (integ_new > integ_limit) {
        integ_new = integ_limit;
    }
    if (integ_new < -integ_limit) {
        integ_new = -integ_limit;
    }

    int32_t out = ff + p + integ_new / 256;

    /*
     * Anti-windup: while the output is clamped, the integrator may only move
     * in the direction that brings the output back off the limit.
     */
    s->saturated = 0;
    if (out > (int32_t) g->out_max) {
        out = g->out_max;
        s->saturated = 1;
        if (integ_new < s->integ_q8) {
            s->integ_q8 = integ_new;
        }
    } else if (out < -(int32_t) g->out_max) {
        out = -(int32_t) g->out_max;
        s->saturated = 1;
        if (integ_new > s->integ_q8) {
            s->integ_q8 = integ_new;
        }
    } else {
        s->integ_q8 = integ_new;
    }

    return (int16_t) out;
}
