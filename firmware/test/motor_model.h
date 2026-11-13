/*
 * motor_model.h - a simple two-wheel motor model for host builds, plus the
 * motor.h and encoder.h functions that drive.c expects, implemented on it.
 *
 * Include this from exactly one .c file of a host program. No hardware
 * driver is linked. Each wheel is a first-order system with a deadband,
 * which is a fair first guess for a small gearmotor:
 *
 *   steady speed [0.1 mm/s] = k * (|duty| - deadband)     for |duty| > deadband
 *   the speed approaches that with time constant tau
 *
 * The encoder is quantized to whole counts, has uneven edge spacing, and is
 * sampled every 10 ms, the way the timer interrupt latches it on the robot.
 *
 * This is a model, not a measurement. It checks the control logic and the
 * tools. The requirements are validated on the robot.
 */
#ifndef MOTOR_MODEL_H
#define MOTOR_MODEL_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "config.h"
#include "drive.h"
#include "encoder.h"
#include "motor.h"

typedef struct {
    double k;        /* 0.1 mm/s per duty count above the deadband */
    double tau;      /* seconds */
    double deadband; /* duty counts */
    bool stuck;      /* wheel held still */
    double v;        /* mm/s */
    double pos;      /* mm */
    int16_t duty;
} wheel_t;

static wheel_t wl, wr;
static bool model_locked;
static int motor_set_calls;
static int motor_set_out_of_range;
static int32_t latched_l, latched_r;

/*
 * Real magnetic encoders do not space their edges evenly. The 4-count term
 * models the two hall sensors not sitting exactly 90 degrees apart, and the
 * 28-count term models uneven magnet poles over one motor revolution. The
 * mapping stays monotonic, so no count is ever skipped or repeated.
 */
static double encoder_unevenness = 0.3;

static void
wheel_step(wheel_t *w, double dt) {
    double mag = fabs((double) w->duty);
    double target = 0.0;
    double tau = w->tau;

    if (mag > w->deadband) {
        target = w->k * (mag - w->deadband) / 10.0;
        if (w->duty < 0) {
            target = -target;
        }
    } else {
        tau = w->tau * 0.5; /* short brake stops faster than the motor spins up */
    }
    if (w->stuck) {
        w->v = 0.0;
        return;
    }
    w->v += (target - w->v) * dt / tau;
    w->pos += w->v * dt;
}

static int32_t
counts_of(double pos_mm) {
    const double two_pi = 6.283185307179586;
    double x = pos_mm * 1e6 / (double) NM_PER_COUNT;

    x += encoder_unevenness * (sin(two_pi * x / 4.0) + sin(two_pi * x / 28.0));
    return (int32_t) floor(x);
}

/* One 10 ms control period: latch, run the task, then let the motors move. */
static void
sim_tick(void) {
    latched_l = counts_of(wl.pos);
    latched_r = counts_of(wr.pos);
    drive_task();
    for (int i = 0; i < 100; i++) {
        wheel_step(&wl, 1e-4);
        wheel_step(&wr, 1e-4);
    }
}

/* A fresh robot at rest. right_scale makes the right motor weaker or stronger than the left. */
static void
sim_reset(double k, double tau, double deadband, double right_scale) {
    memset(&wl, 0, sizeof wl);
    memset(&wr, 0, sizeof wr);
    wl.k = k;
    wl.tau = tau;
    wl.deadband = deadband;
    wr.k = k * right_scale;
    wr.tau = tau;
    wr.deadband = deadband;
    model_locked = false;
    motor_set_calls = 0;
    motor_set_out_of_range = 0;
    latched_l = 0;
    latched_r = 0;
    drive_init();
}

/* ---- The hardware interface drive.c expects ---------------------------------- */

void
motor_init(void) {}

void
motor_enable(void) {}

void
motor_disable(void) {}

void
motor_set(int16_t left, int16_t right) {
    motor_set_calls++;
    if (model_locked) {
        return;
    }
    if (left < -MOTOR_DUTY_MAX || left > MOTOR_DUTY_MAX || right < -MOTOR_DUTY_MAX || right > MOTOR_DUTY_MAX) {
        motor_set_out_of_range++;
    }
    wl.duty = left;
    wr.duty = right;
}

void
motor_brake(void) {
    wl.duty = 0;
    wr.duty = 0;
}

void
motor_lock(void) {
    model_locked = true;
    motor_brake();
}

void
motor_unlock(void) {
    model_locked = false;
}

bool
motor_locked(void) {
    return model_locked;
}

void
encoder_init(void) {}

void
encoder_get_latched(int32_t *left, int32_t *right) {
    *left = latched_l;
    *right = latched_r;
}

void
encoder_get_now(int32_t *left, int32_t *right) {
    *left = counts_of(wl.pos);
    *right = counts_of(wr.pos);
}

uint16_t
encoder_error_count(void) {
    return 0;
}

#endif
