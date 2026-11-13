#include "report.h"

#include "config.h"
#include "motor.h"
#include "speed.h"

static void
comma(fmt_t *f) {
    fmt_ch(f, ',');
}

void
report_config(fmt_t *f) {
    fmt_str(f, "C,");
    fmt_u32(f, NM_PER_COUNT);
    comma(f);
    fmt_u32(f, ENC_COUNTS_PER_WHEEL_REV);
    comma(f);
    fmt_i16(f, MOTOR_DUTY_MAX);
    comma(f);
    fmt_u16(f, CONTROL_HZ);
}

void
report_telemetry(fmt_t *f, uint32_t ms, uint16_t period_us, const drive_status_t *st) {
    fmt_str(f, "D,");
    fmt_u32(f, ms);
    comma(f);
    fmt_u16(f, period_us);
    comma(f);
    fmt_u16(f, st->mode);
    comma(f);
    fmt_i16(f, st->set_l_x10);
    comma(f);
    fmt_i16(f, st->set_r_x10);
    comma(f);
    fmt_i16(f, st->spd_l_x10);
    comma(f);
    fmt_i16(f, st->spd_r_x10);
    comma(f);
    fmt_i16(f, st->duty_l);
    comma(f);
    fmt_i16(f, st->duty_r);
    comma(f);
    fmt_i32(f, st->pos_l);
    comma(f);
    fmt_i32(f, st->pos_r);
}

void
report_timing(fmt_t *f, const looptime_t *t, uint16_t dropped_lines) {
    fmt_str(f, "T,");
    fmt_u32(f, t->count);
    comma(f);
    fmt_u16(f, (t->count != 0u) ? t->min_us : 0u);
    comma(f);
    fmt_u16(f, t->max_us);
    comma(f);
    fmt_u32(f, looptime_average_us(t));
    comma(f);
    fmt_u16(f, t->out_of_band);
    comma(f);
    fmt_u16(f, t->overruns);
    comma(f);
    fmt_u16(f, t->exec_max_us);
    comma(f);
    fmt_u16(f, dropped_lines);
}

void
report_encoders(fmt_t *f, const drive_status_t *st, uint16_t errors) {
    /* Counts and distances are both measured from the last "z" command. */
    fmt_str(f, "E,");
    fmt_i32(f, st->pos_l);
    comma(f);
    fmt_i32(f, st->pos_r);
    comma(f);
    fmt_i32_x10(f, speed_counts_to_mm_x10(st->pos_l, NM_PER_COUNT));
    comma(f);
    fmt_i32_x10(f, speed_counts_to_mm_x10(st->pos_r, NM_PER_COUNT));
    comma(f);
    fmt_u16(f, errors);
}

void
report_gains(fmt_t *f, const pi_gains_t *g) {
    fmt_str(f, "G,");
    fmt_i16(f, g->kp_q8);
    comma(f);
    fmt_i16(f, g->ki_q8);
    comma(f);
    fmt_i16(f, g->kff_q8);
    comma(f);
    fmt_i16(f, g->ff_offset);
}

bool
report_event(fmt_t *f, const drive_event_t *ev) {
    switch (ev->type) {
    case DRIVE_EV_STEP_DONE:
        fmt_str(f, "# step done: ");
        fmt_i32_x10(f, ev->a);
        fmt_str(f, " mm/s");
        return true;
    case DRIVE_EV_RUN_DONE:
        fmt_str(f, "R,");
        fmt_i32_x10(f, ev->a);
        comma(f);
        fmt_i32_x10(f, ev->b);
        comma(f);
        fmt_i32(f, ev->c);
        return true;
    case DRIVE_EV_RUN_TIMEOUT:
        fmt_str(f, "# run TIMEOUT after ");
        fmt_i32(f, ev->c);
        fmt_str(f, " ms at ");
        fmt_i32_x10(f, ev->a);
        fmt_str(f, " / ");
        fmt_i32_x10(f, ev->b);
        fmt_str(f, " mm");
        return true;
    case DRIVE_EV_SWEEP_POINT:
        fmt_str(f, "W,");
        fmt_i32(f, ev->a);
        comma(f);
        fmt_i32(f, ev->b);
        comma(f);
        fmt_i32(f, ev->c);
        return true;
    case DRIVE_EV_TIMEOUT:
        fmt_str(f, "# done");
        return true;
    case DRIVE_EV_STALL:
        fmt_str(f, (ev->a == 0) ? "# STALL left wheel: motors stopped" : "# STALL right wheel: motors stopped");
        return true;
    case DRIVE_EV_LOCKED:
        fmt_str(f, "# LOCKED: motors stopped");
        return true;
    case DRIVE_EV_SWEEP_DONE: /* main.c follows this one with the fit lines */
    case DRIVE_EV_NONE:
    default:
        return false;
    }
}

void
report_fit(fmt_t *f, const fit_result_t *fit) {
    fmt_str(f, "F,");
    fmt_i32(f, fit->k_q8);
    comma(f);
    fmt_i16(f, fit->deadband);
    comma(f);
    fmt_u16(f, fit->used);
}

void
report_fit_hint(fmt_t *f, const fit_result_t *fit) {
    int16_t kp, ki;

    fit_gains(fit->k_q8, PI_LOOP_GAIN_X10, PI_INTEGRAL_TIME_MS, &kp, &ki);
    fmt_str(f, "# sweep: suggested gains, apply with: g ");
    fmt_i16(f, kp);
    fmt_ch(f, ' ');
    fmt_i16(f, ki);
    fmt_str(f, " 0 0");
}
