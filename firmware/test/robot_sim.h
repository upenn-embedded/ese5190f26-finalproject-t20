/*
 * robot_sim.h - a whole robot for host tests: the two-wheel motor model of
 * motor_model.h, the robot's true pose on the mat, and a simulated gyro.
 *
 * Include it from exactly one .c file of a host program, instead of
 * motor_model.h (it includes that itself). The program links the real
 * drive.c, which runs on the motor model.
 *
 * robot_tick() is one 10 ms control period, in the order the firmware sees
 * it: the timer latches the encoder counts, drive_task() runs on them, then
 * the motors move for 10 ms (sim_tick() does those three). After that the
 * true pose follows the change of wl.pos and wr.pos with exact
 * differential-drive kinematics, using robot_track_mm, the TRUE distance
 * between the wheels. A test may set it different from TRACK_WIDTH_UM to
 * model a calibration error.
 *
 * The gyro: robot_gyro_mdps() is the yaw rate the IMU driver would report,
 * in millidegrees per second, for the same 10 ms the latched counts
 * describe (the period before the latch). It is the true rate times
 * robot_gyro_scale, plus robot_gyro_bias_mdps and gaussian noise of
 * robot_gyro_noise_mdps, in whole LSM6DSOX steps of 8.75 mdps, converted the
 * way gyro_bias_rate_mdps() converts them. A new value is drawn once per
 * robot_tick().
 *
 * The true pose is in double precision: robot_x_mm and robot_y_mm in the
 * board frame (README 5.1), robot_th_rad counterclockwise from +x and NOT
 * wrapped, so a test can see how far the robot really turned.
 *
 * Later tests extend this file (a block the blade pushes, the FSR and IR
 * models). Their part of a tick belongs after robot_move() in robot_tick().
 *
 * This is a model, not a measurement: no wheel slip, no friction on the mat,
 * no backlash. It checks the control logic and the units.
 */
#ifndef ROBOT_SIM_H
#define ROBOT_SIM_H

#include "motor_model.h"

#include "geom.h"

static const double ROBOT_PI = 3.14159265358979323846;

/* The true robot. */
static double robot_x_mm;
static double robot_y_mm;
static double robot_th_rad;     /* not wrapped */
static double robot_track_mm;   /* true distance between the wheels' contact points */
static double robot_rate_rad_s; /* true yaw rate over the last robot_tick() */

/* The gyro's errors. robot_reset() sets a perfect gyro. */
static double robot_gyro_scale;
static double robot_gyro_bias_mdps;
static double robot_gyro_noise_mdps; /* standard deviation */
static uint32_t robot_rng;

static double robot_gyro_period_rad_s; /* true rate over the period the latched counts describe */
static int32_t robot_gyro_reading;     /* what robot_gyro_mdps() returns this tick */

/* Roughly a unit gaussian, from a fixed sequence so every run is the same: twelve uniforms minus six. */
static double
robot_gauss(void) {
    double s = 0.0;
    for (int i = 0; i < 12; i++) {
        robot_rng = robot_rng * 1664525u + 1013904223u;
        s += (double) (robot_rng >> 8) / 16777216.0;
    }
    return s - 6.0;
}

/* Exact differential-drive kinematics for wheel travels dl and dr (mm) at constant wheel speeds. */
static void
robot_move(double dl, double dr) {
    double ds = (dl + dr) / 2.0;
    double dth = (dr - dl) / robot_track_mm;

    if (fabs(dth) < 1e-12) {
        robot_x_mm += ds * cos(robot_th_rad);
        robot_y_mm += ds * sin(robot_th_rad);
    } else {
        double radius = ds / dth;
        robot_x_mm += radius * (sin(robot_th_rad + dth) - sin(robot_th_rad));
        robot_y_mm -= radius * (cos(robot_th_rad + dth) - cos(robot_th_rad));
    }
    robot_th_rad += dth;
    robot_rate_rad_s = dth / ((double) CONTROL_MS / 1000.0);
}

/* The IMU driver's reading of a true rate: scale, bias, noise, then whole LSB steps of 8.75 mdps. */
static int32_t
robot_gyro_sample(double rate_rad_s) {
    double mdps = rate_rad_s * 180.0 / ROBOT_PI * 1000.0 * robot_gyro_scale + robot_gyro_bias_mdps;
    if (robot_gyro_noise_mdps > 0.0) {
        mdps += robot_gyro_noise_mdps * robot_gauss();
    }
    long lsb = lround(mdps / 8.75);
    if (lsb > 32767) {
        lsb = 32767; /* the sensor's 16-bit output */
    }
    if (lsb < -32768) {
        lsb = -32768;
    }
    return (int32_t) (lsb * 35 / 4);
}

/* A fresh robot at rest at a true pose, on a motor model (see sim_reset()). The odometry is the caller's. */
static void
robot_reset(double x_mm, double y_mm, double heading_deg, double k, double tau, double deadband, double right_scale) {
    sim_reset(k, tau, deadband, right_scale);
    robot_x_mm = x_mm;
    robot_y_mm = y_mm;
    robot_th_rad = heading_deg * ROBOT_PI / 180.0;
    robot_track_mm = (double) TRACK_WIDTH_UM / 1000.0;
    robot_rate_rad_s = 0.0;
    robot_gyro_scale = 1.0;
    robot_gyro_bias_mdps = 0.0;
    robot_gyro_noise_mdps = 0.0;
    robot_rng = 2463534242u;
    robot_gyro_period_rad_s = 0.0;
    robot_gyro_reading = 0;
}

/* One 10 ms control period. Afterwards drive_counts() and robot_gyro_mdps() describe the same 10 ms. */
static void
robot_tick(void) {
    /* The counts latched now cover the motion of the previous period, so the gyro sample does too. */
    robot_gyro_period_rad_s = robot_rate_rad_s;
    robot_gyro_reading = robot_gyro_sample(robot_gyro_period_rad_s);

    double l0 = wl.pos;
    double r0 = wr.pos;
    sim_tick();
    robot_move(wl.pos - l0, wr.pos - r0);
}

static int32_t
robot_gyro_mdps(void) {
    return robot_gyro_reading;
}

/* The true pose as the odometry would hold it: micrometers and a wrapped heading in microdegrees. */
static pose_t
robot_true_pose(void) {
    pose_t p;
    double th_deg = fmod(robot_th_rad * 180.0 / ROBOT_PI, 360.0);
    if (th_deg > 180.0) {
        th_deg -= 360.0;
    } else if (th_deg <= -180.0) {
        th_deg += 360.0;
    }
    p.x_um = (int32_t) lround(robot_x_mm * 1000.0);
    p.y_um = (int32_t) lround(robot_y_mm * 1000.0);
    p.th_udeg = (int32_t) lround(th_deg * 1e6);
    if (p.th_udeg <= -180000000) {
        p.th_udeg += 360000000;
    }
    return p;
}

#endif
