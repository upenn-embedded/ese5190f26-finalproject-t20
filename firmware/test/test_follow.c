/*
 * test_follow.c - the route follower closing the loop on a simulated robot,
 * and the drive's tracking mode it relies on.
 *
 * Every tick runs in the order the firmware uses: robot_tick() latches the
 * encoders and runs the real drive_task() on the motor model, then the
 * odometry is updated from drive_counts() and the simulated gyro,
 * follow_tick() turns the estimated pose into wheel setpoints, and those go
 * to drive_track_set(). Results are judged on the TRUE pose of the
 * simulator, not on the robot's own estimate.
 *
 * Each motor model gets the PI gains the duty sweep suggests for it, the way
 * the bring-up procedure sets them on the robot.
 *
 * What this can and cannot show: it checks the control logic, the units and
 * the order of operations across a wide range of plausible motors. It is not
 * a measurement. SRS-03 is validated on the robot.
 */
#include <stdlib.h>

#include "robot_sim.h"

#include "fit.h"
#include "follow.h"
#include "odom.h"
#include "test.h"
#include "trig.h"

/* ---- Motor models ------------------------------------------------------------------ */

typedef struct {
    double k;           /* 0.1 mm/s per duty count above the deadband */
    double deadband;    /* duty counts */
    double right_scale; /* the right motor is this much stronger */
    int16_t kp_q8;      /* gains from the duty sweep, filled in by tune_motors() */
    int16_t ki_q8;
} motor_t;

#define MOTOR_TAU 0.05

static motor_t motors[36];
static size_t motor_count;

/* Can this motor pair drive straight at the cruise speed with some margin? (HRS-01 would fail otherwise.) */
static bool
fast_enough(const motor_t *m) {
    double weaker = (m->right_scale < 1.0) ? m->right_scale : 1.0;
    return m->k * weaker * (1200.0 - m->deadband) / 10.0 >= 1.15 * CRUISE_SPEED_MM_S;
}

/* The duty sweep on this motor model and the gains it suggests, as in test_drive_sim.c. */
static bool
sweep_gains(motor_t *m) {
    fit_points_t pts;
    fit_result_t fit;
    drive_event_t ev;
    bool done = false;

    robot_reset(0, 0, 0, m->k, MOTOR_TAU, m->deadband, m->right_scale);
    fit_clear(&pts);
    if (!drive_cmd_sweep(1000)) {
        return false;
    }
    for (int t = 0; t < 2000 && !done; t++) {
        robot_tick();
        while (drive_poll_event(&ev)) {
            if (ev.type == DRIVE_EV_SWEEP_POINT) {
                fit_add(&pts, (int16_t) ev.a, (int16_t) ((ev.b + ev.c) / 2));
            } else if (ev.type == DRIVE_EV_SWEEP_DONE) {
                done = true;
            }
        }
    }
    if (!done || !fit_line(&pts, SWEEP_MIN_SPEED_X10, &fit)) {
        return false;
    }
    fit_gains(fit.k_q8, PI_LOOP_GAIN_X10, PI_INTEGRAL_TIME_MS, &m->kp_q8, &m->ki_q8);
    return true;
}

static void
tune_motors(void) {
    static const double ks[] = {1.1, 1.4, 1.8, 2.4};
    static const double deadbands[] = {40, 120, 220};
    static const double scales[] = {0.9, 1.0, 1.1};

    motor_count = 0;
    for (size_t a = 0; a < 4; a++) {
        for (size_t b = 0; b < 3; b++) {
            for (size_t c = 0; c < 3; c++) {
                motor_t *m = &motors[motor_count++];
                m->k = ks[a];
                m->deadband = deadbands[b];
                m->right_scale = scales[c];
                CHECK(sweep_gains(m));
            }
        }
    }
}

/* The model the default gains in config.h assume. */
static motor_t nominal = {1.4, 120, 1.0, PI_KP_Q8, PI_KI_Q8};

/* ---- The control loop ---------------------------------------------------------------- */

static odom_t od;
static follow_t fo;
static bool gyro_on;           /* pass the gyro to the odometry as valid */
static bool feed_drive;        /* false skips drive_track_set(), for the watchdog test */
static int16_t set_l, set_r;   /* the follower's setpoints of the last tick */
static int ticks_since_start;  /* since start() */
static double worst_turn_deg;  /* the worst true heading error at the end of a turn */
static double worst_leg_mm;    /* the worst true position error at the end of a 500 mm leg */
static double worst_route_mm;  /* the worst true position error at the end of a route */
static double worst_route_deg; /* and its worst true heading error */
static double worst_side_mm;   /* the furthest the true robot strayed from a route's planned segments */

/* A robot at rest at a true pose, the odometry started there, the follower idle and the drive tracking. */
static void
start(const motor_t *m, double x_mm, double y_mm, double heading_deg, bool gyro) {
    robot_reset(x_mm, y_mm, heading_deg, m->k, MOTOR_TAU, m->deadband, m->right_scale);
    drive_gains()->kp_q8 = m->kp_q8;
    drive_gains()->ki_q8 = m->ki_q8;
    if (gyro) {
        /* A calibrated LSM6DSOX: a little bias left over from the calibration, and noise. */
        robot_gyro_bias_mdps = 10.0;
        robot_gyro_noise_mdps = 40.0;
    }
    pose_t p = robot_true_pose();
    int32_t l, r;
    drive_counts(&l, &r);
    odom_init(&od, l, r, &p);
    follow_init(&fo);
    gyro_on = gyro;
    feed_drive = true;
    set_l = 0;
    set_r = 0;
    ticks_since_start = 0;
    CHECK(drive_cmd_track());
}

/* One control tick, in the firmware's order. */
static follow_status_t
tick(void) {
    int32_t l, r;

    robot_tick();
    drive_counts(&l, &r);
    odom_update(&od, l, r, robot_gyro_mdps(), gyro_on);
    follow_status_t s = follow_tick(&fo, &od.pose, &set_l, &set_r);
    if (feed_drive) {
        (void) drive_track_set(set_l, set_r);
    }
    CHECK(abs(set_l) <= MAX_SPEED_MM_S * 10 && abs(set_r) <= MAX_SPEED_MM_S * 10);
    ticks_since_start++;
    return s;
}

/* Tick until the follower is no longer busy, then 30 more ticks for the robot to come to rest. Returns the busy ticks, or -1. */
static int
run(int max_ticks) {
    int t = 0;
    while (tick() == FOLLOW_BUSY) {
        if (++t >= max_ticks) {
            printf("  the follower was still busy after %d ticks\n", t);
            return -1;
        }
    }
    for (int i = 0; i < 30; i++) {
        (void) tick();
    }
    return t;
}

static double
wrap_deg(double d) {
    return fmod(d + 180.0 + 360.0 * 1000.0, 360.0) - 180.0;
}

static double
true_heading_err_deg(double want_deg) {
    return wrap_deg(robot_th_rad * 180.0 / ROBOT_PI - want_deg);
}

static double
est_heading_err_deg(double want_deg) {
    return wrap_deg((double) od.pose.th_udeg / 1e6 - want_deg);
}

static double
true_dist_mm(double x_mm, double y_mm) {
    return hypot(robot_x_mm - x_mm, robot_y_mm - y_mm);
}

static int32_t
udeg(double deg) {
    return (int32_t) lround(deg * 1e6);
}

static void
note_worst(double *worst, double v) {
    if (v > *worst) {
        *worst = v;
    }
}

/* Distance from the true robot center to the segment a-b, mm. */
static double
true_dist_to_segment(point_mm_t a, point_mm_t b) {
    double ax = a.x_mm, ay = a.y_mm, bx = b.x_mm, by = b.y_mm;
    double len2 = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
    double t = (len2 > 0.0) ? ((robot_x_mm - ax) * (bx - ax) + (robot_y_mm - ay) * (by - ay)) / len2 : 0.0;
    if (t < 0.0) {
        t = 0.0;
    }
    if (t > 1.0) {
        t = 1.0;
    }
    return hypot(robot_x_mm - (ax + t * (bx - ax)), robot_y_mm - (ay + t * (by - ay)));
}

/* ---- The drive's tracking mode --------------------------------------------------------- */

static void
test_drive_track_mode(void) {
    const drive_status_t *st = drive_status();
    int32_t l, r;

    robot_reset(0, 0, 0, 1.4, MOTOR_TAU, 120, 1.0);
    CHECK_EQ(st->stop, DRIVE_STOP_NONE);

    /* Refused while locked, and nothing changes. */
    motor_lock();
    CHECK(!drive_cmd_track());
    CHECK_EQ(st->mode, DRIVE_IDLE);
    motor_unlock();

    /* Setpoints are ignored unless tracking. */
    CHECK(!drive_track_set(500, 500));
    robot_tick();
    CHECK_EQ(st->set_l_x10, 0);
    CHECK_EQ(wl.duty, 0);

    /* Tracking starts braked, with the telemetry off. */
    CHECK(drive_cmd_track());
    CHECK_EQ(st->mode, DRIVE_TRACK);
    CHECK(!st->logging);
    CHECK_EQ(st->stop, DRIVE_STOP_NONE);
    CHECK(drive_track_set(0, 0));
    robot_tick();
    CHECK_EQ(st->set_l_x10, 0);
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);

    /* Speeding up is limited to DRIVE_TRACK_SLEW_X10 per tick. */
    for (int i = 1; i <= 20; i++) {
        CHECK(drive_track_set(1000, 700));
        robot_tick();
        CHECK_EQ(st->set_l_x10, (i * DRIVE_TRACK_SLEW_X10 < 1000) ? i * DRIVE_TRACK_SLEW_X10 : 1000);
        CHECK_EQ(st->set_r_x10, (i * DRIVE_TRACK_SLEW_X10 < 700) ? i * DRIVE_TRACK_SLEW_X10 : 700);
        CHECK(st->duty_l > 0 && st->duty_r > 0);
    }

    /* A new drive_cmd_track() while tracking keeps the loops running: same setpoints, the duty does not collapse. */
    int16_t duty_before = st->duty_l;
    CHECK(drive_cmd_track());
    CHECK_EQ(st->set_l_x10, 1000);
    CHECK(drive_track_set(1000, 700));
    robot_tick();
    CHECK_EQ(st->set_l_x10, 1000);
    CHECK(st->duty_l > duty_before / 2);

    /* Slowing down happens at once. */
    CHECK(drive_track_set(200, 700));
    robot_tick();
    CHECK_EQ(st->set_l_x10, 200);
    CHECK_EQ(st->set_r_x10, 700);

    /* A change of direction goes through zero at once, then speeds up under the limit. */
    CHECK(drive_track_set(-600, 700));
    robot_tick();
    CHECK_EQ(st->set_l_x10, -DRIVE_TRACK_SLEW_X10);
    CHECK(drive_track_set(-600, 700));
    robot_tick();
    CHECK_EQ(st->set_l_x10, -2 * DRIVE_TRACK_SLEW_X10);
    CHECK(drive_track_set(0, -100));
    robot_tick();
    CHECK_EQ(st->set_l_x10, 0);
    CHECK_EQ(st->set_r_x10, -DRIVE_TRACK_SLEW_X10);
    CHECK_EQ(st->duty_l, 0); /* a zero setpoint holds that wheel with zero duty */

    /* Both zero brakes. */
    CHECK(drive_track_set(0, 0));
    robot_tick();
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);
    CHECK_EQ(st->duty_l, 0);
    CHECK_EQ(st->duty_r, 0);
    CHECK_EQ(st->mode, DRIVE_TRACK);

    /* Setpoints past the limit are clamped to +/-MAX_SPEED_MM_S. */
    for (int i = 0; i < 60; i++) {
        CHECK(drive_track_set(INT16_MAX, INT16_MIN));
        robot_tick();
        CHECK(st->set_l_x10 <= MAX_SPEED_MM_S * 10 && st->set_r_x10 >= -MAX_SPEED_MM_S * 10);
    }
    CHECK_EQ(st->set_l_x10, MAX_SPEED_MM_S * 10);
    CHECK_EQ(st->set_r_x10, -MAX_SPEED_MM_S * 10);
    CHECK_EQ(motor_set_out_of_range, 0);

    /* drive_counts() is what drive_task() latched, not the live count. */
    drive_counts(&l, &r);
    CHECK_EQ(l, latched_l);
    CHECK_EQ(r, latched_r);
    int32_t now_l, now_r;
    encoder_get_now(&now_l, &now_r);
    CHECK(now_l != l); /* the wheels moved on after the latch */

    /* Another command replaces tracking, and then setpoints are refused. */
    CHECK(drive_cmd_speed(60, 60, 1000));
    CHECK_EQ(st->mode, DRIVE_SPEED);
    CHECK(!drive_track_set(100, 100));
    drive_stop();
}

/* Runs the drive alone until it goes idle. Returns the ticks, or -1. */
static int
until_idle(int max_ticks) {
    drive_event_t ev;
    for (int t = 1; t <= max_ticks; t++) {
        robot_tick();
        while (drive_poll_event(&ev)) {
        }
        if (drive_status()->mode == DRIVE_IDLE) {
            return t;
        }
    }
    return -1;
}

/* drive_status()->stop says why the drive last went idle, for every way it can. */
static void
test_drive_stop_reasons(void) {
    const drive_status_t *st = drive_status();

    robot_reset(0, 0, 0, 1.4, MOTOR_TAU, 120, 1.0);
    CHECK_EQ(st->stop, DRIVE_STOP_NONE);

    CHECK(drive_cmd_speed(60, 60, 100));
    CHECK_EQ(st->stop, DRIVE_STOP_NONE);
    CHECK(until_idle(50) > 0);
    CHECK_EQ(st->stop, DRIVE_STOP_TIMEOUT);

    CHECK(drive_cmd_duty(300, 300, 50));
    CHECK_EQ(st->stop, DRIVE_STOP_NONE); /* starting any command clears it */
    CHECK(until_idle(50) > 0);
    CHECK_EQ(st->stop, DRIVE_STOP_TIMEOUT);

    CHECK(drive_cmd_step(60, 100));
    CHECK(until_idle(200) > 0);
    CHECK_EQ(st->stop, DRIVE_STOP_DONE);

    CHECK(drive_cmd_run(50, 60));
    CHECK(until_idle(500) > 0);
    CHECK_EQ(st->stop, DRIVE_STOP_DONE);

    CHECK(drive_cmd_sweep(500));
    CHECK(until_idle(1000) > 0);
    CHECK_EQ(st->stop, DRIVE_STOP_DONE);

    /* A run that creeps along slower than it should but above the stall level hits its time limit. */
    CHECK(drive_cmd_run(RUN_MAX_MM, 20));
    for (unsigned t = 0; t <= MAX_CMD_MS / CONTROL_MS && st->mode != DRIVE_IDLE; t++) {
        latched_l += 2;
        latched_r += 2;
        drive_task();
    }
    CHECK_EQ(st->mode, DRIVE_IDLE);
    CHECK_EQ(st->stop, DRIVE_STOP_TIMEOUT);

    robot_reset(0, 0, 0, 1.4, MOTOR_TAU, 120, 1.0);
    wr.stuck = true;
    CHECK(drive_cmd_speed(60, 60, 5000));
    CHECK(until_idle(100) > 0);
    CHECK_EQ(st->stop, DRIVE_STOP_STALL);
    wr.stuck = false;

    /* drive_stop() on an idle drive keeps the reason, so a stall stays visible. */
    drive_stop();
    CHECK_EQ(st->stop, DRIVE_STOP_STALL);

    CHECK(drive_cmd_speed(60, 60, 5000));
    for (int t = 0; t < 20; t++) {
        robot_tick();
    }
    drive_stop();
    CHECK_EQ(st->mode, DRIVE_IDLE);
    CHECK_EQ(st->stop, DRIVE_STOP_COMMAND);

    CHECK(drive_cmd_speed(60, 60, 5000));
    robot_tick();
    motor_lock();
    CHECK(until_idle(5) == 1);
    CHECK_EQ(st->stop, DRIVE_STOP_LOCKED);
    motor_unlock();

    CHECK(drive_cmd_track());
    CHECK(until_idle(10) == DRIVE_TRACK_WATCHDOG_TICKS + 1); /* the setpoint from drive_cmd_track() lasts three ticks */
    CHECK_EQ(st->stop, DRIVE_STOP_WATCHDOG);

    drive_init();
    CHECK_EQ(st->stop, DRIVE_STOP_NONE);
}

/* ---- Turns in place ------------------------------------------------------------------- */

/* One turn to an absolute heading. Checks the true heading within 2 degrees and the estimate within the tolerance. */
static void
check_turn(double target_deg, double x_mm, double y_mm, const char *what) {
    CHECK(follow_turn(&fo, &od.pose, udeg(target_deg)));
    int t = run(2000);
    CHECK(t > 0);
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_NONE);
    double te = fabs(true_heading_err_deg(target_deg));
    double ee = fabs(est_heading_err_deg(target_deg));
    CHECK(te <= 2.0);
    CHECK(ee <= FOLLOW_TURN_TOL_MDEG / 1000.0);
    CHECK(true_dist_mm(x_mm, y_mm) < 3.0); /* a turn in place stays in place */
    CHECK_EQ(drive_status()->mode, DRIVE_TRACK);
    note_worst(&worst_turn_deg, te);
    if (te > 2.0 || ee > FOLLOW_TURN_TOL_MDEG / 1000.0) {
        printf("  %s to %.1f deg: true error %.2f deg, estimate %.2f deg\n", what, target_deg, te, ee);
    }
}

/* +90, -90, 180 and -135 degrees, then full turns both ways as four quarter turns, on one motor model. */
static void
turn_set(const motor_t *m, bool gyro, double track_scale) {
    static const double deltas[] = {90, -90, 180, -135};

    for (size_t i = 0; i < sizeof deltas / sizeof deltas[0]; i++) {
        start(m, 500, 380, 30, gyro);
        robot_track_mm *= track_scale;
        check_turn(30 + deltas[i], 500, 380, "turn");
    }
    for (int way = -1; way <= 1; way += 2) {
        start(m, 500, 380, -60, gyro);
        robot_track_mm *= track_scale;
        double th0 = robot_th_rad;
        for (int q = 1; q <= 4; q++) {
            check_turn(-60 + way * 90.0 * q, 500, 380, "full turn");
        }
        double turned_deg = (robot_th_rad - th0) * 180.0 / ROBOT_PI;
        CHECK(fabs(turned_deg - way * 360.0) <= 2.0);
        note_worst(&worst_turn_deg, fabs(turned_deg - way * 360.0));
    }
}

static void
test_turns(void) {
    for (size_t i = 0; i < motor_count; i++) {
        turn_set(&motors[i], true, 1.0);
        turn_set(&motors[i], false, 1.0);
    }
    printf("  turns in place over %zu motor models, gyro and encoders only: worst true heading error %.2f deg (SRS-03 allows 5)\n", motor_count, worst_turn_deg);

    /*
     * A true track width 5 % off what TRACK_WIDTH_UM says. With the gyro the
     * heading is still right. With the encoders alone a 90 degree turn would
     * be off by about 4.5 degrees, which is why the track width is calibrated.
     */
    double worst_gyro = 0.0;
    for (size_t i = 0; i < motor_count; i += 4) {
        double before = worst_turn_deg;
        worst_turn_deg = 0.0;
        turn_set(&motors[i], true, 1.05);
        turn_set(&motors[i], true, 0.95);
        note_worst(&worst_gyro, worst_turn_deg);
        worst_turn_deg = (before > worst_turn_deg) ? before : worst_turn_deg;
    }
    start(&nominal, 500, 380, 0, false);
    robot_track_mm *= 1.05;
    CHECK(follow_turn(&fo, &od.pose, udeg(90)));
    CHECK(run(1000) > 0);
    double enc_only = fabs(true_heading_err_deg(90));
    CHECK(enc_only > 3.0); /* the test would notice a track width error */
    printf("  track width 5 %% off: with the gyro worst %.2f deg, encoders only %.2f deg on a 90 deg turn\n", worst_gyro, enc_only);

    /*
     * A gyro that reads 0.5 % high turns the robot short by as much, which
     * the odometry cannot see. Shown here, not judged: a full turn ends near
     * the SRS-03 limit for a single turn, so the gyro scale needs checking on
     * the robot too.
     */
    start(&nominal, 500, 380, 0, true);
    robot_gyro_scale = 1.005;
    check_turn(90, 500, 380, "gyro scale");
    double scale_90 = true_heading_err_deg(90);
    for (int q = 2; q <= 4; q++) {
        CHECK(follow_turn(&fo, &od.pose, udeg(90.0 * q)));
        CHECK(run(2000) > 0);
    }
    printf("  gyro reading 0.5 %% high: %.2f deg short after 90 deg, %.2f deg after a full turn\n", -scale_90, -true_heading_err_deg(0));
}

/* ---- Straight legs and routes ----------------------------------------------------------- */

/* A 500 mm straight leg from a route of two points. The true center must end within 5 mm of the target. */
static void
leg_case(const motor_t *m, bool gyro, double heading_deg) {
    double x0 = 300, y0 = 380;
    double x1 = x0 + 500.0 * cos(heading_deg * ROBOT_PI / 180.0);
    double y1 = y0 + 500.0 * sin(heading_deg * ROBOT_PI / 180.0);
    point_mm_t pts[2] = {{(int16_t) x0, (int16_t) y0}, {(int16_t) lround(x1), (int16_t) lround(y1)}};

    start(m, x0, y0, heading_deg, gyro);
    CHECK(follow_route(&fo, &od.pose, pts, 2, false, 0, CRUISE_SPEED_MM_S));
    int t = run(2000);
    CHECK(t > 0);
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    double err = true_dist_mm(pts[1].x_mm, pts[1].y_mm);
    CHECK(err <= 5.0);
    CHECK(fabs(true_heading_err_deg(heading_deg)) <= 2.0);
    note_worst(&worst_leg_mm, err);
    if (err > 5.0) {
        printf("  500 mm leg k=%.1f deadband=%.0f right=%.2f gyro=%d: %.2f mm off\n", m->k, m->deadband, m->right_scale, gyro, err);
    }
}

static void
test_straight_legs(void) {
    int cases = 0;
    for (size_t i = 0; i < motor_count; i++) {
        if (!fast_enough(&motors[i])) {
            continue;
        }
        leg_case(&motors[i], true, 0);
        leg_case(&motors[i], false, 0);
        leg_case(&motors[i], true, 135);
        cases += 3;
    }
    CHECK(cases >= 60);
    printf("  500 mm legs at %d mm/s, %d cases: worst true position error %.2f mm (SRS-03 allows 15)\n", CRUISE_SPEED_MM_S, cases, worst_leg_mm);
}

/* A route, checked at the end on the true pose and all along for how far the robot strays from the planned segments. */
static void
route_case(const motor_t *m, bool gyro, const point_mm_t *pts, uint8_t n, double start_deg, double final_deg, const char *what) {
    start(m, pts[0].x_mm, pts[0].y_mm, start_deg, gyro);
    CHECK(follow_route(&fo, &od.pose, pts, n, true, udeg(final_deg), CRUISE_SPEED_MM_S));
    double side = 0.0;
    int t = 0;
    follow_status_t s;
    do {
        s = tick();
        double best = 1e9;
        for (uint8_t i = 0; i + 1u < n; i++) {
            double d = true_dist_to_segment(pts[i], pts[i + 1u]);
            if (d < best) {
                best = d;
            }
        }
        if (best > side) {
            side = best;
        }
    } while (s == FOLLOW_BUSY && ++t < 12000);
    if (s == FOLLOW_BUSY) {
        printf("  %s: still busy after %d ticks\n", what, t);
    }
    for (int i = 0; i < 30; i++) {
        (void) tick();
    }
    CHECK_EQ(s, FOLLOW_DONE);
    double pe = true_dist_mm(pts[n - 1u].x_mm, pts[n - 1u].y_mm);
    double he = fabs(true_heading_err_deg(final_deg));
    CHECK(pe <= 8.0);
    CHECK(he <= 2.0);
    CHECK(side <= 8.0);
    note_worst(&worst_route_mm, pe);
    note_worst(&worst_route_deg, he);
    note_worst(&worst_side_mm, side);
    if (pe > 8.0 || he > 2.0 || side > 8.0) {
        printf("  %s k=%.1f deadband=%.0f right=%.2f gyro=%d: end %.2f mm, %.2f deg off, strayed %.2f mm\n", what, m->k, m->deadband, m->right_scale, gyro, pe, he, side);
    }
}

static void
test_routes(void) {
    static const point_mm_t l_shape[] = {{200, 200}, {200, 500}, {600, 500}};
    static const point_mm_t square[] = {{300, 250}, {700, 250}, {700, 550}, {300, 550}, {300, 250}};
    /* Like the planner's output: the start, then centers of 50 mm cells joined by straight segments. */
    static const point_mm_t zigzag[] = {{175, 175}, {325, 325}, {325, 475}, {625, 475}, {725, 375}, {825, 575}};
    int cases = 0;

    for (size_t i = 0; i < motor_count; i += 2) {
        if (!fast_enough(&motors[i])) {
            continue;
        }
        bool gyro = (i % 4) == 0;
        route_case(&motors[i], gyro, l_shape, 3, 90, 0, "L route");
        route_case(&motors[i], gyro, square, 5, 0, 90, "square route");
        route_case(&motors[i], !gyro, zigzag, 6, 90, -90, "zigzag route");
        cases += 3;
    }
    /* The longest route there can be: FOLLOW_MAX_POINTS points, a meander across the board, with and without the gyro. */
    point_mm_t meander[FOLLOW_MAX_POINTS];
    for (unsigned i = 0; i < FOLLOW_MAX_POINTS; i++) {
        meander[i].x_mm = (int16_t) (175 + 50 * i);
        meander[i].y_mm = (int16_t) ((i % 4u == 1u || i % 4u == 2u) ? 375 : 175);
    }
    route_case(&nominal, true, meander, FOLLOW_MAX_POINTS, 90, 180, "16-point route");
    route_case(&nominal, false, meander, FOLLOW_MAX_POINTS, 90, 180, "16-point route");
    cases += 2;

    CHECK(cases >= 20);
    printf("  routes (L, square, zigzag, 16 points), %d cases: worst end %.2f mm and %.2f deg, strayed at most %.2f mm from the segments\n", cases, worst_route_mm, worst_route_deg, worst_side_mm);
}

/* ---- follow_line ----------------------------------------------------------------------- */

/* A pose 20 mm (or off_mm) to the left of the robot, facing heading_deg: the line passes there. */
static pose_t
line_pose(double heading_deg, double off_mm) {
    pose_t p = od.pose;
    double a = heading_deg * ROBOT_PI / 180.0;
    p.x_um -= (int32_t) lround(off_mm * 1000.0 * sin(a));
    p.y_um += (int32_t) lround(off_mm * 1000.0 * cos(a));
    p.th_udeg = udeg(heading_deg);
    return p;
}

static void
test_lines(void) {
    double worst_side = 0.0, worst_end = 0.0;

    for (size_t i = 0; i < motor_count; i += 3) {
        for (int reverse = 0; reverse < 2; reverse++) {
            const motor_t *m = &motors[i];
            /* Facing +x at (200, 380). The line runs 20 mm to the left (y = 400). Forward to x = 600, or backing up to x = -200. */
            start(m, 200, 380, 0, (i % 2) == 0);
            pose_t lp = line_pose(0, 20);
            point_mm_t to = {(int16_t) (reverse ? -200 : 600), 400};
            CHECK(follow_line(&fo, &lp, to, 0, PUSH_SPEED_MM_S, reverse != 0));
            CHECK(follow_along_mm(&fo, &od.pose) == 400);
            int t = run(3000);
            CHECK(t > 0);
            CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
            double side = fabs(robot_y_mm - 400.0);
            double end = fabs(robot_x_mm - to.x_mm);
            CHECK(side <= 2.0);
            CHECK(end <= 5.0);
            CHECK(fabs(true_heading_err_deg(0)) <= 2.0);
            note_worst(&worst_side, side);
            note_worst(&worst_end, end);
            if (side > 2.0 || end > 5.0) {
                printf("  line reverse=%d k=%.1f: %.2f mm to the side, %.2f mm from the end\n", reverse, m->k, side, end);
            }
            /* Once done, the distance left is about zero (or just past). */
            CHECK(abs((int) follow_along_mm(&fo, &od.pose)) <= 3);
        }
    }
    printf("  follow_line started 20 mm off the line, forward and reverse: worst %.2f mm to the side, %.2f mm from the end\n", worst_side, worst_end);

    /* Slower than FOLLOW_MIN_SPEED_MM_S works too: then the asked speed is also the floor. */
    start(&nominal, 200, 380, 0, true);
    pose_t lp = line_pose(0, 0);
    CHECK(follow_line(&fo, &lp, (point_mm_t) {230, 380}, 0, 8, false));
    int slow_ticks = run(2000);
    CHECK(slow_ticks >= 360); /* 30 mm at 8 mm/s is 3.75 s */
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    CHECK(fabs(robot_x_mm - 230.0) <= 2.0);
    CHECK_EQ(drive_status()->mode, DRIVE_TRACK); /* no stall at that speed */

    /* 45 mm off is still within the limit and converges. */
    start(&nominal, 200, 380, 0, true);
    lp = line_pose(0, -45);
    CHECK(follow_line(&fo, &lp, (point_mm_t) {700, 335}, 0, PUSH_SPEED_MM_S, false));
    CHECK(run(3000) > 0);
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    CHECK(fabs(robot_y_mm - 335.0) <= 2.0);

    /* More than 50 mm off: OFF_LINE at the first tick, with zero setpoints. */
    start(&nominal, 200, 380, 0, true);
    lp = line_pose(0, 60);
    CHECK(follow_line(&fo, &lp, (point_mm_t) {600, 440}, 0, PUSH_SPEED_MM_S, false));
    CHECK_EQ(tick(), FOLLOW_FAILED);
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_OFF_LINE);
    CHECK_EQ(set_l, 0);
    CHECK_EQ(set_r, 0);

    /* Pushed sideways in the middle of a line (the true robot and its estimate both jump 55 mm): OFF_LINE. */
    start(&nominal, 200, 380, 0, true);
    lp = line_pose(0, 0);
    CHECK(follow_line(&fo, &lp, (point_mm_t) {700, 380}, 0, PUSH_SPEED_MM_S, false));
    for (int t = 0; t < 150; t++) {
        CHECK_EQ(tick(), FOLLOW_BUSY);
    }
    robot_y_mm += 55.0;
    pose_t shifted = od.pose;
    shifted.y_um += 55000;
    odom_set_pose(&od, &shifted);
    CHECK_EQ(tick(), FOLLOW_FAILED);
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_OFF_LINE);
    CHECK_EQ(set_l, 0);
    CHECK_EQ(set_r, 0);
}

/*
 * The approach runs straight into the push: when contact comes, the mission
 * starts the next follow_line while the first is still running. The wheel
 * setpoints must carry on smoothly, with no step to zero.
 */
static void
test_line_switch(void) {
    /* The second line starts 3 mm along (still speeding up) or 150 mm along (cruising), forward and backing up. */
    static const double switch_mm[] = {3.0, 150.0};
    int worst_step = 0;

    for (int reverse = 0; reverse < 2; reverse++) {
        for (size_t w = 0; w < 2; w++) {
            start(&nominal, 400, 380, 0, true);
            pose_t lp = line_pose(0, 0);
            int16_t sign = reverse ? -1 : 1;
            CHECK(follow_line(&fo, &lp, (point_mm_t) {(int16_t) (400 + sign * 300), 380}, 0, PUSH_SPEED_MM_S, reverse != 0));
            int max_step = 0, t = 0, switched_at = -1;
            int16_t prev_l = 0, prev_r = 0;
            bool stopped_between = false;
            follow_status_t s;
            do {
                s = tick();
                /* In the 20 ticks after the switch, every step between two ticks counts, and neither wheel may stop. */
                if (switched_at >= 0 && t <= switched_at + 20) {
                    int step = abs(set_l - prev_l) > abs(set_r - prev_r) ? abs(set_l - prev_l) : abs(set_r - prev_r);
                    if (step > max_step) {
                        max_step = step;
                    }
                    if (set_l * sign <= 0 || set_r * sign <= 0) {
                        stopped_between = true;
                    }
                }
                prev_l = set_l;
                prev_r = set_r;
                if (switched_at < 0 && fabs(robot_x_mm - 400.0) >= switch_mm[w]) {
                    CHECK_EQ(s, FOLLOW_BUSY);
                    CHECK(set_l * sign > 0 && set_r * sign > 0);
                    lp = line_pose(0, 0);
                    CHECK(follow_line(&fo, &lp, (point_mm_t) {(int16_t) (400 + sign * 450), 380}, 0, PUSH_SPEED_MM_S, reverse != 0));
                    switched_at = t;
                }
                t++;
            } while (s == FOLLOW_BUSY && t < 3000);
            CHECK(switched_at > 0);
            CHECK_EQ(s, FOLLOW_DONE);
            CHECK(!stopped_between);
            CHECK(max_step <= DRIVE_TRACK_SLEW_X10);
            CHECK(fabs(robot_x_mm - (400 + sign * 450)) <= 5.0);
            if (max_step > worst_step) {
                worst_step = max_step;
            }
        }
    }
    printf("  line to line while moving (speeding up or cruising, forward or backing up): largest setpoint step after the switch %d (0.1 mm/s per tick)\n", worst_step);
}

/* ---- Stall, lock and watchdog while tracking ---------------------------------------------- */

static void
test_drive_stops_while_following(void) {
    const drive_status_t *st = drive_status();
    drive_event_t ev;
    point_mm_t pts[2] = {{200, 380}, {800, 380}};

    /* A wheel held still: the drive's stall check stops both motors. */
    start(&nominal, 200, 380, 0, true);
    CHECK(follow_route(&fo, &od.pose, pts, 2, false, 0, CRUISE_SPEED_MM_S));
    for (int t = 0; t < 100; t++) {
        (void) tick();
    }
    while (drive_poll_event(&ev)) {
    }
    wl.stuck = true;
    int ticks = 0;
    bool stall_event = false;
    while (st->mode != DRIVE_IDLE && ticks < 200) {
        (void) tick();
        ticks++;
        while (drive_poll_event(&ev)) {
            stall_event |= (ev.type == DRIVE_EV_STALL && ev.a == 0);
        }
    }
    CHECK_EQ(st->mode, DRIVE_IDLE);
    CHECK_EQ(st->stop, DRIVE_STOP_STALL);
    CHECK(stall_event);
    CHECK(ticks <= (int) STALL_TICKS + 15);
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);
    CHECK(!drive_track_set(500, 500)); /* the follower may still be busy, but the drive no longer listens */
    printf("  left wheel held during a leg: drive idle with STALL after %d ticks\n", ticks);
    wl.stuck = false;

    /* motor_lock() while turning, as the cliff interrupt or the STOP button does. */
    start(&nominal, 500, 380, 0, false);
    CHECK(follow_turn(&fo, &od.pose, udeg(170)));
    for (int t = 0; t < 40; t++) {
        (void) tick();
    }
    CHECK(wr.duty != 0);
    while (drive_poll_event(&ev)) {
    }
    motor_lock();
    CHECK_EQ(wl.duty, 0);
    int calls = motor_set_calls;
    (void) tick();
    CHECK_EQ(st->mode, DRIVE_IDLE);
    CHECK_EQ(st->stop, DRIVE_STOP_LOCKED);
    CHECK(drive_poll_event(&ev));
    CHECK_EQ(ev.type, DRIVE_EV_LOCKED);
    for (int t = 0; t < 20; t++) {
        (void) tick();
    }
    CHECK_EQ(motor_set_calls, calls); /* nothing drove the motors again */
    CHECK(!drive_cmd_track());
    motor_unlock();
    CHECK(drive_cmd_track());

    /* The watchdog: two ticks without a setpoint are tolerated, three are not. */
    start(&nominal, 200, 380, 0, true);
    CHECK(follow_route(&fo, &od.pose, pts, 2, false, 0, CRUISE_SPEED_MM_S));
    for (int t = 0; t < 60; t++) {
        (void) tick();
    }
    feed_drive = false;
    (void) tick();
    (void) tick();
    feed_drive = true;
    (void) tick(); /* its drive_task() still had a setpoint from two ticks ago */
    CHECK_EQ(st->mode, DRIVE_TRACK);
    (void) tick();
    CHECK_EQ(st->mode, DRIVE_TRACK);
    CHECK(wl.duty > 0);
    feed_drive = false;
    for (int t = 0; t < 3; t++) {
        (void) tick();
        CHECK_EQ(st->mode, DRIVE_TRACK);
    }
    robot_tick(); /* the next drive_task() finds three ticks without a setpoint */
    CHECK_EQ(st->mode, DRIVE_IDLE);
    CHECK_EQ(st->stop, DRIVE_STOP_WATCHDOG);
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);
    CHECK(!st->logging);
}

/* ---- The follower's own rules --------------------------------------------------------------- */

static void
test_arguments_and_states(void) {
    follow_t before;
    point_mm_t pts[FOLLOW_MAX_POINTS + 1];
    for (unsigned i = 0; i <= FOLLOW_MAX_POINTS; i++) {
        pts[i].x_mm = (int16_t) (200 + 20 * i);
        pts[i].y_mm = 380;
    }

    start(&nominal, 200, 380, 0, true);
    CHECK_EQ(follow_status(&fo), FOLLOW_IDLE);
    CHECK_EQ(follow_along_mm(&fo, &od.pose), 0);
    int16_t l = 1, r = 1;
    CHECK_EQ(follow_tick(&fo, &od.pose, &l, &r), FOLLOW_IDLE);
    CHECK(l == 0 && r == 0);

    /* Bad arguments change nothing, idle or busy. */
    for (int busy = 0; busy < 2; busy++) {
        if (busy) {
            CHECK(follow_line(&fo, &od.pose, (point_mm_t) {600, 380}, 0, 60, false));
            for (int t = 0; t < 50; t++) {
                (void) tick();
            }
        }
        memcpy(&before, &fo, sizeof fo);
        CHECK(!follow_route(&fo, &od.pose, pts, 0, false, 0, 100));
        CHECK(!follow_route(&fo, &od.pose, pts, FOLLOW_MAX_POINTS + 1, false, 0, 100));
        CHECK(!follow_route(&fo, &od.pose, NULL, 2, false, 0, 100));
        CHECK(!follow_route(&fo, &od.pose, pts, 2, false, 0, 0));
        CHECK(!follow_route(&fo, &od.pose, pts, 2, false, 0, -20));
        CHECK(!follow_route(&fo, &od.pose, pts, 2, false, 0, MAX_SPEED_MM_S + 1));
        CHECK(!follow_line(&fo, &od.pose, (point_mm_t) {600, 380}, 0, 0, false));
        CHECK(!follow_line(&fo, &od.pose, (point_mm_t) {600, 380}, 0, MAX_SPEED_MM_S + 1, true));
        CHECK(!follow_line(&fo, NULL, (point_mm_t) {600, 380}, 0, 60, false));
        CHECK(!follow_turn(&fo, NULL, 0));
        CHECK(memcmp(&before, &fo, sizeof fo) == 0);
    }
    /* The limits themselves are fine. */
    CHECK(follow_route(&fo, &od.pose, pts, FOLLOW_MAX_POINTS, false, 0, MAX_SPEED_MM_S));
    CHECK(follow_route(&fo, &od.pose, pts, 1, false, 0, 1));

    /* Cancel: idle at once, zero on the next tick, no line any more. */
    CHECK(follow_line(&fo, &od.pose, (point_mm_t) {600, 380}, 0, 60, false));
    for (int t = 0; t < 30; t++) {
        (void) tick();
    }
    CHECK(set_l > 0);
    follow_cancel(&fo);
    CHECK_EQ(follow_status(&fo), FOLLOW_IDLE);
    CHECK_EQ(tick(), FOLLOW_IDLE);
    CHECK(set_l == 0 && set_r == 0);
    CHECK_EQ(follow_along_mm(&fo, &od.pose), 0);

    /* A turn that is already within the tolerance is done at once, with zero output. */
    start(&nominal, 500, 380, 45, true);
    CHECK(follow_turn(&fo, &od.pose, udeg(45.6)));
    CHECK_EQ(tick(), FOLLOW_DONE);
    CHECK(set_l == 0 && set_r == 0);
    CHECK_EQ(follow_along_mm(&fo, &od.pose), 0);

    /* A route that is already there and has no final heading is done at once too. */
    point_mm_t here[2] = {{500, 380}, {503, 377}};
    CHECK(follow_route(&fo, &od.pose, here, 2, false, 0, 100));
    CHECK_EQ(tick(), FOLLOW_DONE);
    CHECK(set_l == 0 && set_r == 0);
    /* With a final heading it only turns. */
    CHECK(follow_route(&fo, &od.pose, here, 2, true, udeg(-45), 100));
    CHECK(run(1000) > 0);
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    CHECK(fabs(true_heading_err_deg(-45)) <= 2.0);
    CHECK(true_dist_mm(500, 380) < 3.0);
}

/* pts[0] is skipped only when the robot is already there. Otherwise it is a real waypoint. */
static void
test_first_point(void) {
    point_mm_t skip[2] = {{203, 383}, {500, 380}};
    start(&nominal, 200, 380, 0, true);
    CHECK(follow_route(&fo, &od.pose, skip, 2, false, 0, 100));
    CHECK(follow_along_mm(&fo, &od.pose) == 300); /* it drives straight to the second point */
    CHECK(run(2000) > 0);
    CHECK(true_dist_mm(500, 380) <= 5.0);

    /* 12 mm to the side: the robot goes there first, then on. */
    point_mm_t visit[2] = {{200, 368}, {500, 380}};
    start(&nominal, 200, 380, 0, true);
    CHECK(follow_route(&fo, &od.pose, visit, 2, false, 0, 100));
    double closest = 1e9;
    follow_status_t s;
    int t = 0;
    do {
        s = tick();
        double d = true_dist_mm(200, 368);
        if (d < closest) {
            closest = d;
        }
    } while (s == FOLLOW_BUSY && ++t < 3000);
    CHECK_EQ(s, FOLLOW_DONE);
    CHECK(closest <= 3.0);
    CHECK(true_dist_mm(500, 380) <= 5.0);
}

/*
 * Something turns the robot by 40 degrees in the middle of a leg: it stops
 * driving, turns back to face the point and still gets there. The turn
 * starts on the same tick, without a tick of zero setpoints in between.
 */
static void
test_realign(void) {
    point_mm_t pts[2] = {{200, 380}, {700, 380}};

    start(&nominal, 200, 380, 0, true);
    CHECK(follow_route(&fo, &od.pose, pts, 2, false, 0, CRUISE_SPEED_MM_S));
    for (int t = 0; t < 150; t++) {
        CHECK_EQ(tick(), FOLLOW_BUSY);
    }
    CHECK(set_l > 500 && set_r > 500);
    robot_th_rad += 40.0 * ROBOT_PI / 180.0;
    pose_t turned = od.pose;
    turned.th_udeg = trig_wrap(turned.th_udeg + udeg(40));
    odom_set_pose(&od, &turned);
    CHECK_EQ(tick(), FOLLOW_BUSY);
    CHECK_EQ(set_l, FOLLOW_MIN_SPEED_MM_S * 10); /* turning clockwise in place, back toward the point */
    CHECK_EQ(set_r, -FOLLOW_MIN_SPEED_MM_S * 10);
    CHECK(run(3000) > 0);
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    CHECK(true_dist_mm(700, 380) <= 5.0);

    /*
     * Carried 300 mm to the side and set down facing the point: the robot
     * faces 27 degrees away from its line, but there is nothing to turn for.
     * It drives on along a new line from where it is, without stopping.
     */
    start(&nominal, 200, 380, 0, true);
    point_mm_t far[2] = {{200, 380}, {900, 380}};
    CHECK(follow_route(&fo, &od.pose, far, 2, false, 0, CRUISE_SPEED_MM_S));
    for (int t = 0; t < 150; t++) {
        CHECK_EQ(tick(), FOLLOW_BUSY);
    }
    robot_y_mm += 300.0;
    robot_th_rad = atan2(380.0 - robot_y_mm, 900.0 - robot_x_mm);
    pose_t moved = robot_true_pose();
    odom_set_pose(&od, &moved);
    CHECK_EQ(tick(), FOLLOW_BUSY);
    CHECK(set_l > 500 && set_r > 500);
    CHECK(run(3000) > 0);
    CHECK_EQ(follow_status(&fo), FOLLOW_DONE);
    CHECK(true_dist_mm(900, 380) <= 5.0);

    /*
     * The edge between those two cases, on a frozen pose 250 mm to either side
     * of the line. Facing the point 1.0001 degrees off is within the turn
     * tolerance as a turn measures it (under a micrometer of wheel arc more),
     * so the robot drives on. A turn started there would end at once and the
     * tick would output zero. At 1.0003 degrees it turns in place.
     */
    static const int32_t past_tol_udeg[] = {100, 300};
    for (int side = -1; side <= 1; side += 2) {
        for (size_t i = 0; i < 2; i++) {
            point_mm_t straight[2] = {{0, 0}, {1000, 0}};
            pose_t p = geom_pose(0, 0, 0);
            int16_t l, r;
            follow_init(&fo);
            CHECK(follow_route(&fo, &p, straight, 2, false, 0, CRUISE_SPEED_MM_S));
            for (int t = 0; t < 5; t++) {
                CHECK_EQ(follow_tick(&fo, &p, &l, &r), FOLLOW_BUSY);
            }
            p = geom_pose(500, (int16_t) (250 * side), 0);
            p.th_udeg = trig_wrap(trig_atan2(-p.y_um, 1000000 - p.x_um) + side * (TRIG_UDEG + past_tol_udeg[i]));
            CHECK_EQ(follow_tick(&fo, &p, &l, &r), FOLLOW_BUSY);
            if (i == 0) {
                CHECK(l > 0 && r > 0);                   /* the last setpoints carry on */
                CHECK_EQ(follow_along_mm(&fo, &p), 559); /* along a new line from here to the point */
            } else {
                CHECK(l != 0 && l == -r); /* turning in place */
                CHECK_EQ(follow_along_mm(&fo, &p), 0);
            }
        }
    }
}

/*
 * A turn that finds its target behind it. In the simulation the stop lead
 * keeps every turn inside the tolerance, so these poses are set by hand:
 * 2 degrees past the target it turns back the short way, from the minimum
 * speed, and finishes; 0.8 degrees past is within the tolerance and done.
 */
static void
test_turn_overshoot(void) {
    int16_t l, r;
    pose_t q = geom_pose(500, 380, 0);

    follow_init(&fo);
    CHECK(follow_turn(&fo, &q, udeg(90)));
    CHECK_EQ(follow_tick(&fo, &q, &l, &r), FOLLOW_BUSY);
    CHECK(l < 0 && r > 0); /* counterclockwise */
    q.th_udeg = udeg(92);
    CHECK_EQ(follow_tick(&fo, &q, &l, &r), FOLLOW_BUSY);
    CHECK_EQ(l, FOLLOW_MIN_SPEED_MM_S * 10); /* clockwise, back toward 90 */
    CHECK_EQ(r, -FOLLOW_MIN_SPEED_MM_S * 10);
    q.th_udeg = udeg(90.2);
    CHECK_EQ(follow_tick(&fo, &q, &l, &r), FOLLOW_DONE);
    CHECK(l == 0 && r == 0);

    q = geom_pose(500, 380, 0);
    CHECK(follow_turn(&fo, &q, udeg(90)));
    CHECK_EQ(follow_tick(&fo, &q, &l, &r), FOLLOW_BUSY);
    q.th_udeg = udeg(90.8);
    CHECK_EQ(follow_tick(&fo, &q, &l, &r), FOLLOW_DONE);
    CHECK(l == 0 && r == 0);
}

/* A robot that never moves (a frozen pose) times out: about twice the expected time plus 3 s, then zero. */
static void
test_timeouts(void) {
    pose_t frozen;
    int16_t l, r;

    start(&nominal, 200, 380, 0, true);
    frozen = od.pose;
    CHECK(follow_line(&fo, &frozen, (point_mm_t) {400, 380}, 0, 60, false));
    /* 200 mm at 60 mm/s: 3333 ms, plus 200 ms of speed changes and 150 ms of creep. Twice that plus 3 s is 1036 ticks. */
    int t = 0;
    while (follow_tick(&fo, &frozen, &l, &r) == FOLLOW_BUSY && t < 5000) {
        CHECK(l > 0);
        t++;
    }
    CHECK_EQ(t, 1036);
    CHECK_EQ(follow_status(&fo), FOLLOW_FAILED);
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_TIMEOUT);
    CHECK(l == 0 && r == 0);
    CHECK_EQ(follow_tick(&fo, &frozen, &l, &r), FOLLOW_FAILED);
    CHECK(l == 0 && r == 0);

    /* A turn: 90 degrees is a 110 mm wheel arc, 1500 ms at 73 mm/s plus 333 ms and 150 ms: twice that plus 3 s. */
    CHECK(follow_turn(&fo, &frozen, udeg(90)));
    t = 0;
    while (follow_tick(&fo, &frozen, &l, &r) == FOLLOW_BUSY && t < 5000) {
        t++;
    }
    CHECK(t >= 650 && t <= 720);
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_TIMEOUT);
    CHECK(l == 0 && r == 0);

    /* A new primitive after a failure clears the error. */
    CHECK(follow_turn(&fo, &frozen, 0));
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_NONE);
    CHECK_EQ(follow_status(&fo), FOLLOW_BUSY);

    /* A damaged follower stops instead of driving on stale numbers. */
    fo.phase = 99;
    CHECK_EQ(follow_tick(&fo, &frozen, &l, &r), FOLLOW_FAILED);
    CHECK(l == 0 && r == 0);
}

/* The distance left along a line counts down to zero and goes negative once passed. */
static void
test_along(void) {
    start(&nominal, 200, 380, 0, true);
    pose_t p = od.pose;
    CHECK(follow_line(&fo, &p, (point_mm_t) {450, 999}, 0, 60, false)); /* the end point need not lie on the line */
    CHECK_EQ(follow_along_mm(&fo, &p), 250);
    p.x_um += 100400;
    CHECK_EQ(follow_along_mm(&fo, &p), 150);
    p.x_um += 160000;
    CHECK_EQ(follow_along_mm(&fo, &p), -10);
    p.y_um += 30000; /* to the side does not count */
    CHECK_EQ(follow_along_mm(&fo, &p), -10);

    /* Backing up, it is measured the way the robot moves. */
    p = od.pose;
    CHECK(follow_line(&fo, &p, (point_mm_t) {80, 380}, 0, 60, true));
    CHECK_EQ(follow_along_mm(&fo, &p), 120);
    p.x_um -= 130000;
    CHECK_EQ(follow_along_mm(&fo, &p), -10);

    /* Far away values do not overflow: 2 km past the end of the line (backing up toward -x). */
    p.x_um = INT32_MIN;
    p.y_um = INT32_MAX;
    CHECK(follow_along_mm(&fo, &p) < -2000000);
    int16_t l, r;
    CHECK_EQ(follow_tick(&fo, &p, &l, &r), FOLLOW_FAILED); /* far off the line */
    CHECK_EQ(follow_error(&fo), FOLLOW_ERR_OFF_LINE);
}

int
main(void) {
    test_drive_track_mode();
    test_drive_stop_reasons();
    tune_motors();
    test_arguments_and_states();
    test_first_point();
    test_along();
    test_timeouts();
    test_realign();
    test_turn_overshoot();
    test_turns();
    test_straight_legs();
    test_routes();
    test_lines();
    test_line_switch();
    test_drive_stops_while_following();
    CHECK_EQ(motor_set_out_of_range, 0);
    return test_result("test_follow");
}
