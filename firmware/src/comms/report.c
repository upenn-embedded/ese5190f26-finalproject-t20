#include "report.h"

#include "config.h"
#include "motor.h"
#include "speed.h"

/* Each helper appends a comma and one value, so a line reads as its letter followed by its fields. */
static void
u16(fmt_t *f, uint16_t v) {
    fmt_ch(f, ',');
    fmt_u16(f, v);
}

static void
i16(fmt_t *f, int16_t v) {
    fmt_ch(f, ',');
    fmt_i16(f, v);
}

static void
u32(fmt_t *f, uint32_t v) {
    fmt_ch(f, ',');
    fmt_u32(f, v);
}

static void
i32(fmt_t *f, int32_t v) {
    fmt_ch(f, ',');
    fmt_i32(f, v);
}

/* A value held in tenths, printed with one decimal. */
static void
tenths(fmt_t *f, int32_t v) {
    fmt_ch(f, ',');
    fmt_i32_x10(f, v);
}

void
report_config(fmt_t *f) {
    fmt_ch(f, 'C');
    u32(f, NM_PER_COUNT);
    u32(f, ENC_COUNTS_PER_WHEEL_REV);
    i16(f, MOTOR_DUTY_MAX);
    u16(f, CONTROL_HZ);
}

void
report_telemetry(fmt_t *f, uint32_t ms, uint16_t period_us, const drive_status_t *st) {
    fmt_ch(f, 'D');
    u32(f, ms);
    u16(f, period_us);
    u16(f, st->mode);
    i16(f, st->set_l_x10);
    i16(f, st->set_r_x10);
    i16(f, st->spd_l_x10);
    i16(f, st->spd_r_x10);
    i16(f, st->duty_l);
    i16(f, st->duty_r);
    i32(f, st->pos_l);
    i32(f, st->pos_r);
}

void
report_timing(fmt_t *f, const looptime_t *t, uint16_t dropped_lines) {
    fmt_ch(f, 'T');
    u32(f, t->count);
    u16(f, (t->count != 0u) ? t->min_us : 0u);
    u16(f, t->max_us);
    u32(f, looptime_average_us(t));
    u16(f, t->out_of_band);
    u16(f, t->overruns);
    u16(f, t->exec_max_us);
    u16(f, dropped_lines);
}

void
report_encoders(fmt_t *f, const drive_status_t *st, uint16_t errors) {
    /* Counts and distances are both measured from the last "z" command. */
    fmt_ch(f, 'E');
    i32(f, st->pos_l);
    i32(f, st->pos_r);
    tenths(f, speed_counts_to_mm_x10(st->pos_l, NM_PER_COUNT));
    tenths(f, speed_counts_to_mm_x10(st->pos_r, NM_PER_COUNT));
    u16(f, errors);
}

void
report_gains(fmt_t *f, const pi_gains_t *g) {
    fmt_ch(f, 'G');
    i16(f, g->kp_q8);
    i16(f, g->ki_q8);
    i16(f, g->kff_q8);
    i16(f, g->ff_offset);
}

void
report_adc(fmt_t *f, const adc_snapshot_t *s, bool motors_locked) {
    fmt_ch(f, 'A');
    for (uint8_t i = 0; i < ADC_SENSOR_CHANNELS; i++) {
        u16(f, s->raw[i]);
    }
    u16(f, s->valid_mask);
    u16(f, s->unsafe_mask);
    u16(f, s->latched_mask);
    u16(f, s->age_ms);
    u16(f, s->frames);
    u16(f, motors_locked);
}

void
report_cliff_threshold(fmt_t *f, const adc_snapshot_t *s, uint8_t sensor) {
    fmt_ch(f, 'K');
    u16(f, sensor);
    u16(f, s->trip[sensor]);
    u16(f, s->clear[sensor]);
}

void
report_imu(fmt_t *f, uint32_t ms, const imu_status_t *imu) {
    fmt_ch(f, 'I');
    u32(f, ms);
    u16(f, (uint16_t) imu->state);
    i16(f, imu->raw_z);
    i16(f, imu->bias_z);
    i32(f, imu->yaw_mdps);
    u32(f, imu->sample_ms);
    u16(f, imu->samples);
    u16(f, imu->calibration_samples);
    u16(f, imu->errors);
}

void
report_object(fmt_t *f, const packet_task_t *task) {
    fmt_ch(f, 'O');
    u16(f, task->sequence);
    u16(f, task->x_mm);
    u16(f, task->y_mm);
    u16(f, task->target_x_mm);
    u16(f, task->target_y_mm);
}

void
report_uart_counters(fmt_t *f, uint16_t debug_rx_lost, uint16_t debug_tx_dropped, uint16_t bridge_rx_errors, uint16_t bridge_tx_dropped) {
    fmt_ch(f, 'U');
    u16(f, debug_rx_lost);
    u16(f, debug_tx_dropped);
    u16(f, bridge_rx_errors);
    u16(f, bridge_tx_dropped);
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
        fmt_ch(f, 'R');
        tenths(f, ev->a);
        tenths(f, ev->b);
        i32(f, ev->c);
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
        fmt_ch(f, 'W');
        i32(f, ev->a);
        i32(f, ev->b);
        i32(f, ev->c);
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
    case DRIVE_EV_SWEEP_DONE: /* commands.c follows this one with the fit lines */
    case DRIVE_EV_NONE:
    default:
        return false;
    }
}

void
report_fit(fmt_t *f, const fit_result_t *fit) {
    fmt_ch(f, 'F');
    i32(f, fit->k_q8);
    i16(f, fit->deadband);
    u16(f, fit->used);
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
