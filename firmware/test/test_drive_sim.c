/*
 * test_drive_sim.c - runs the real drive.c, pi.c and speed.c against the
 * motor model in motor_model.h, on the laptop.
 *
 * What this can and cannot show: it checks the control logic, the units,
 * the test sequencing and that the gain rule holds SRS-02 across a wide
 * range of plausible motors. It is not a measurement. SRS-02 is validated on
 * the robot (see firmware/README.md).
 */
#include <stdlib.h>

#include "motor_model.h"

#include "fit.h"
#include "speed.h"
#include "test.h"

/* ---- Helpers ----------------------------------------------------------------- */

/* Run until the wanted event arrives. Returns the tick count, or -1 on another event or timeout. */
static int
run_until(drive_event_type_t want, drive_event_t *out, int max_ticks) {
    drive_event_t ev;

    for (int t = 0; t < max_ticks; t++) {
        sim_tick();
        while (drive_poll_event(&ev)) {
            if (ev.type == want) {
                if (out != NULL) {
                    *out = ev;
                }
                return t + 1;
            }
            if (ev.type != DRIVE_EV_SWEEP_POINT) {
                printf("  unexpected event %d while waiting for %d\n", (int) ev.type, (int) want);
                return -1;
            }
        }
    }
    return -1;
}

static bool
in_band(int16_t measured_x10, int16_t target_x10) {
    /* SRS-02: within +/-10 % of the commanded speed. */
    return abs(measured_x10 - target_x10) * 10 <= abs(target_x10);
}

/*
 * One SRS-02 step test. Returns the settle time in ms: the first moment
 * after which both wheels stay in the band until the hold ends. Returns -1
 * if the test did not finish cleanly.
 */
static int
step_test(int16_t mm_s, int *worst_overshoot_pct) {
    const drive_status_t *st = drive_status();
    drive_event_t ev;
    int t_step = -1;
    int last_out = -1;
    int overshoot = 0;
    bool done = false;

    if (!drive_cmd_step(mm_s, 2500)) {
        return -1;
    }
    for (int t = 0; t < 400 && !done; t++) {
        sim_tick();
        if (st->set_l_x10 != 0) {
            if (t_step < 0) {
                t_step = t;
            }
            if (!in_band(st->spd_l_x10, st->set_l_x10) || !in_band(st->spd_r_x10, st->set_r_x10)) {
                last_out = t - t_step;
            }
            int16_t peak = (abs(st->spd_l_x10) > abs(st->spd_r_x10)) ? st->spd_l_x10 : st->spd_r_x10;
            int pct = (abs(peak) - abs(st->set_l_x10)) * 100 / abs(st->set_l_x10);
            if (pct > overshoot) {
                overshoot = pct;
            }
        }
        while (drive_poll_event(&ev)) {
            if (ev.type == DRIVE_EV_STEP_DONE) {
                done = true;
            } else {
                printf("  unexpected event %d in step test\n", (int) ev.type);
                return -1;
            }
        }
    }
    if (!done || t_step < 0) {
        return -1;
    }
    if (worst_overshoot_pct != NULL && overshoot > *worst_overshoot_pct) {
        *worst_overshoot_pct = overshoot;
    }
    /* The sample one tick after the last out-of-band sample is the first settled one. */
    return (last_out + 1) * (int) CONTROL_MS;
}

/* ---- Tests ------------------------------------------------------------------- */

/*
 * Run the duty sweep on the current motor model and apply the gains the
 * firmware would suggest, exactly as the bring-up procedure does on the robot.
 */
static bool
sweep_and_apply(fit_result_t *fit) {
    fit_points_t pts;
    drive_event_t ev;
    bool done = false;

    fit_clear(&pts);
    if (!drive_cmd_sweep(1000)) {
        return false;
    }
    for (int t = 0; t < 2000 && !done; t++) {
        sim_tick();
        while (drive_poll_event(&ev)) {
            if (ev.type == DRIVE_EV_SWEEP_POINT) {
                fit_add(&pts, (int16_t) ev.a, (int16_t) ((ev.b + ev.c) / 2));
            } else if (ev.type == DRIVE_EV_SWEEP_DONE) {
                done = true;
            } else {
                return false;
            }
        }
    }
    if (!done || !fit_line(&pts, SWEEP_MIN_SPEED_X10, fit)) {
        return false;
    }
    pi_gains_t *g = drive_gains();
    fit_gains(fit->k_q8, PI_LOOP_GAIN_X10, PI_INTEGRAL_TIME_MS, &g->kp_q8, &g->ki_q8);

    /* Let the wheels stop, as they would between bench commands. */
    for (int t = 0; t < 100; t++) {
        sim_tick();
    }
    return true;
}

/*
 * SRS-02 across a wide range of motors, with gains set by the sweep.
 *
 * load_scale models what the sweep cannot see: the motor needing more or
 * less duty during the step than it did during the sweep, for example with
 * a block against the blade or on a different surface. 0.8 means the wheels
 * turn 20 % slower for the same duty.
 */
static void
test_step_grid(void) {
    static const double ks[] = {1.1, 1.4, 1.8, 2.4};
    static const double taus[] = {0.02, 0.04, 0.07, 0.10, 0.13};
    static const double deadbands[] = {40, 120, 220};
    static const double loads[] = {0.8, 1.0, 1.25};
    static const int16_t speeds[] = {PUSH_SPEED_MM_S, CRUISE_SPEED_MM_S, -PUSH_SPEED_MM_S};
    int worst_settle = 0;
    int worst_overshoot = 0;
    int cases = 0;

    for (size_t a = 0; a < 4; a++) {
        for (size_t b = 0; b < 5; b++) {
            for (size_t c = 0; c < 3; c++) {
                for (size_t d = 0; d < 3; d++) {
                    for (size_t e = 0; e < 3; e++) {
                        /* Skip motors too weak to reach the speed at all (HRS-01 would already fail). */
                        double top = ks[a] * loads[e] * 0.9 * (1200.0 - deadbands[c]) / 10.0;
                        if (top < 1.15 * abs(speeds[d])) {
                            continue;
                        }
                        fit_result_t fit;
                        sim_reset(ks[a], taus[b], deadbands[c], 0.9);
                        CHECK(sweep_and_apply(&fit));
                        /* The fit recovers the model: slope within 5 %, deadband within 15 counts. */
                        CHECK(fabs(fit.k_q8 / 256.0 - ks[a] * 0.95) < 0.05 * ks[a]);
                        CHECK(fabs(fit.deadband - deadbands[c]) < 15.0);

                        wl.k *= loads[e];
                        wr.k *= loads[e];
                        int overshoot = 0;
                        int settle = step_test(speeds[d], &overshoot);
                        cases++;
                        CHECK(settle >= 0);
                        CHECK(settle <= 300);
                        CHECK(overshoot <= 10);
                        if (settle > 300 || settle < 0 || overshoot > 10) {
                            printf("  step %d mm/s k=%.1f tau=%.0f ms deadband=%.0f load=%.2f: settle %d ms, overshoot %d %%\n", speeds[d], ks[a], taus[b] * 1e3, deadbands[c], loads[e], settle,
                                   overshoot);
                        }
                        if (settle > worst_settle) {
                            worst_settle = settle;
                        }
                        if (overshoot > worst_overshoot) {
                            worst_overshoot = overshoot;
                        }
                        /* The step test ends braked and idle. */
                        CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
                        CHECK_EQ(wl.duty, 0);
                        CHECK_EQ(wr.duty, 0);
                    }
                }
            }
        }
    }
    printf("  step grid, gains from the sweep: %d cases, worst settle %d ms (limit 300), worst overshoot %d %% (limit 10)\n", cases, worst_settle, worst_overshoot);
    CHECK(cases > 300);
}

/* The untuned defaults in config.h must already pass on motors near the assumed one. */
static void
test_step_defaults(void) {
    static const double ks[] = {1.2, 1.4, 1.7};
    static const double taus[] = {0.03, 0.06, 0.10};
    static const int16_t speeds[] = {PUSH_SPEED_MM_S, CRUISE_SPEED_MM_S};
    int worst_settle = 0;
    int worst_overshoot = 0;

    for (size_t a = 0; a < 3; a++) {
        for (size_t b = 0; b < 3; b++) {
            for (size_t d = 0; d < 2; d++) {
                sim_reset(ks[a], taus[b], 120, 0.95);
                int overshoot = 0;
                int settle = step_test(speeds[d], &overshoot);
                CHECK(settle >= 0 && settle <= 300);
                CHECK(overshoot <= 10);
                if (settle > worst_settle) {
                    worst_settle = settle;
                }
                if (overshoot > worst_overshoot) {
                    worst_overshoot = overshoot;
                }
            }
        }
    }
    printf("  step, default gains, motors near the assumed one: worst settle %d ms, worst overshoot %d %%\n", worst_settle, worst_overshoot);
}

static void
test_step_sequence(void) {
    const drive_status_t *st = drive_status();

    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_step(100, 1000));
    CHECK(st->logging);

    /* 20 ticks at rest, then exactly 100 ticks at speed, then 30 ticks stopped. */
    int rest = 0, at_speed = 0, after = 0;
    drive_event_t ev;
    bool done = false;
    while (!done) {
        sim_tick();
        if (st->set_l_x10 == 1000 && st->set_r_x10 == 1000) {
            at_speed++;
        } else {
            /* Before and after the step the log shows a braked robot: zero setpoint and zero duty. */
            CHECK(st->set_l_x10 == 0 && st->set_r_x10 == 0);
            CHECK(st->duty_l == 0 && st->duty_r == 0);
            CHECK(wl.duty == 0 && wr.duty == 0);
            if (at_speed == 0) {
                rest++;
            } else {
                after++;
            }
        }
        if (drive_poll_event(&ev)) {
            CHECK_EQ(ev.type, DRIVE_EV_STEP_DONE);
            CHECK_EQ(ev.a, 1000);
            done = true;
        }
        CHECK(rest + at_speed + after < 1000);
        if (rest + at_speed + after >= 1000) {
            break;
        }
    }
    CHECK_EQ(rest, (int) STEP_PRE_TICKS);
    CHECK_EQ(at_speed, 100);
    CHECK_EQ(after, (int) STEP_POST_TICKS);
    CHECK(!st->logging);

    /*
     * A step test asked for while the robot is still driving. The test is
     * "from rest", so its first phase has to brake the motors and hold them
     * braked, not leave the old duty running for those 200 ms.
     */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_speed(100, 100, 5000));
    for (int t = 0; t < 100; t++) {
        sim_tick();
    }
    CHECK(wl.duty > 0);
    CHECK(drive_cmd_step(60, 500));
    for (unsigned t = 0; t < STEP_PRE_TICKS; t++) {
        sim_tick();
        CHECK(wl.duty == 0 && wr.duty == 0);
        CHECK(st->duty_l == 0 && st->set_l_x10 == 0);
    }

    /* A duty command over a running speed command shows no leftover setpoints in the status either. */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_speed(100, 100, 5000));
    for (int t = 0; t < 50; t++) {
        sim_tick();
    }
    CHECK(drive_cmd_duty(300, 300, 500));
    sim_tick();
    CHECK(st->set_l_x10 == 0 && st->set_r_x10 == 0);
    CHECK_EQ(st->duty_l, 360);
}

static void
test_run(void) {
    static const double scales[] = {1.0, 0.85, 1.15};
    static const int16_t dists[] = {500, -500, 60, 1500};

    for (size_t i = 0; i < 3; i++) {
        for (size_t j = 0; j < 4; j++) {
            drive_event_t ev;

            sim_reset(1.4, 0.05, 120, scales[i]);
            CHECK(drive_cmd_run(dists[j], CRUISE_SPEED_MM_S));
            int ticks = run_until(DRIVE_EV_RUN_DONE, &ev, 3000);
            CHECK(ticks > 0);
            if (ticks < 0) {
                continue;
            }
            /* The model's true travel, not just the firmware's own estimate. */
            double mid = (wl.pos + wr.pos) / 2.0;
            double skew = wl.pos - wr.pos;
            CHECK(fabs(mid - dists[j]) < 3.0);
            CHECK(fabs(skew) < 2.0);
            /* What the firmware reports agrees with the model. */
            CHECK(fabs(ev.a / 10.0 - wl.pos) < 0.2);
            CHECK(fabs(ev.b / 10.0 - wr.pos) < 0.2);
            CHECK(fabs(wl.v) < 1.0 && fabs(wr.v) < 1.0);
            CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
            if (i == 0 && j == 0) {
                printf("  run 500 mm: stopped at %.1f mm, left-right skew %.2f mm, %ld ms\n", mid, skew, (long) ev.c);
            }
            if (fabs(mid - dists[j]) >= 3.0 || fabs(skew) >= 2.0) {
                printf("  run %d mm scale %.2f: mid %.2f skew %.2f\n", dists[j], scales[i], mid, skew);
            }
        }
    }
}

static void
test_stall(void) {
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    wr.stuck = true;
    CHECK(drive_cmd_speed(60, 60, 5000));
    int ticks = run_until(DRIVE_EV_STALL, &ev, 200);
    /* 400 ms of the stall definition, checked on the 100 ms average. */
    CHECK_EQ(ticks, (int) STALL_TICKS); /* the wheel is slow from the first tick, so exactly 400 ms */
    CHECK_EQ(ev.a, 1);
    CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);

    /* A healthy wheel pair never trips it, forward or reverse, fast or slow. */
    static const int16_t v[] = {20, 60, 100, -60};
    for (size_t i = 0; i < 4; i++) {
        sim_reset(1.4, 0.10, 220, 0.9);
        CHECK(drive_cmd_speed(v[i], v[i], 3000));
        CHECK(run_until(DRIVE_EV_TIMEOUT, &ev, 400) == 301);
    }
}

static void
test_lock(void) {
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_speed(100, 100, 5000));
    for (int i = 0; i < 50; i++) {
        sim_tick();
    }
    CHECK(wl.duty > 0);

    motor_lock(); /* what the cliff ISR or the STOP button does */
    CHECK_EQ(wl.duty, 0);
    int calls = motor_set_calls;
    CHECK(run_until(DRIVE_EV_LOCKED, &ev, 5) == 1);
    CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
    for (int i = 0; i < 50; i++) {
        sim_tick();
    }
    /* The control loop never touched the motors again. */
    CHECK_EQ(motor_set_calls, calls);
    CHECK_EQ(wl.duty, 0);
    CHECK(!drive_poll_event(&ev));

    /* Every command is refused while locked. */
    CHECK(!drive_cmd_speed(60, 60, 1000));
    CHECK(!drive_cmd_duty(500, 500, 1000));
    CHECK(!drive_cmd_step(60, 1000));
    CHECK(!drive_cmd_run(500, 100));
    CHECK(!drive_cmd_sweep(1000));

    motor_unlock();
    CHECK(drive_cmd_speed(60, 60, 1000));
}

static void
test_open_loop(void) {
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_duty(500, -500, 1000));
    sim_tick();
    CHECK_EQ(wl.duty, 600);
    CHECK_EQ(wr.duty, -600);
    /* The status that goes into the telemetry line: no setpoints in this mode, the duties as commanded, not logged by itself. */
    CHECK_EQ(drive_status()->set_l_x10, 0);
    CHECK_EQ(drive_status()->set_r_x10, 0);
    CHECK_EQ(drive_status()->duty_l, 600);
    CHECK_EQ(drive_status()->duty_r, -600);
    CHECK(!drive_status()->logging);
    CHECK(run_until(DRIVE_EV_TIMEOUT, &ev, 200) == 100);
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);

    /* The sweep reports one point per stage, each close to the model's steady speed. */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_sweep(1000));
    int points = 0;
    bool done = false;
    for (int t = 0; t < 2000 && !done; t++) {
        sim_tick();
        while (drive_poll_event(&ev)) {
            if (ev.type == DRIVE_EV_SWEEP_POINT) {
                points++;
                CHECK_EQ(ev.a, 120 * points);
                double want = (ev.a > 120) ? 1.4 * (ev.a - 120.0) : 0.0;
                CHECK(fabs(ev.b - want) < 15.0);
                CHECK(fabs(ev.c - want) < 15.0);
            } else {
                CHECK_EQ(ev.type, DRIVE_EV_SWEEP_DONE);
                done = true;
            }
        }
    }
    CHECK(done);
    CHECK_EQ(points, (int) SWEEP_STAGES);
    CHECK_EQ(wl.duty, 0);
}

static void
test_command_duration(void) {
    /* A one-tick command must actually drive for a full control interval. */
    static const uint16_t durations[] = {1, CONTROL_MS, CONTROL_MS + 1u, 25};
    for (unsigned i = 0; i < sizeof durations / sizeof durations[0]; i++) {
        for (unsigned mode = 0; mode < 2; mode++) {
            sim_reset(1.4, 0.05, 120, 1.0);
            if (mode == 0) {
                CHECK(drive_cmd_duty(500, 500, durations[i]));
            } else {
                CHECK(drive_cmd_speed(60, 60, durations[i]));
            }
            unsigned ticks = (durations[i] + CONTROL_MS - 1u) / CONTROL_MS;
            for (unsigned t = 0; t < ticks; t++) {
                sim_tick();
                CHECK(wl.duty > 0 && wr.duty > 0);
                CHECK(drive_status()->mode != DRIVE_IDLE);
            }
            sim_tick();
            drive_event_t ev;
            CHECK(drive_poll_event(&ev));
            CHECK_EQ(ev.type, DRIVE_EV_TIMEOUT);
            CHECK_EQ(wl.duty, 0);
            CHECK_EQ(wr.duty, 0);
        }
    }

    /* Slow but non-stalled wheel readings cannot keep a run alive forever. */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_run(RUN_MAX_MM, 20));
    unsigned timeout_ticks = MAX_CMD_MS / CONTROL_MS;
    for (unsigned t = 0; t < timeout_ticks; t++) {
        latched_l += 2; /* about 7.6 mm/s, above 20% of the 20 mm/s command */
        latched_r += 2;
        drive_task();
        CHECK_EQ(drive_status()->mode, DRIVE_RUN);
    }
    drive_task();
    drive_event_t ev;
    CHECK(drive_poll_event(&ev));
    CHECK_EQ(ev.type, DRIVE_EV_RUN_TIMEOUT);
    /* The event says how far the wheels got: 2 counts per tick for the whole time limit. */
    CHECK_EQ(ev.a, speed_counts_to_mm_x10((int32_t) (2u * timeout_ticks), NM_PER_COUNT));
    CHECK_EQ(ev.a, ev.b);
    CHECK_EQ(ev.c, (int32_t) MAX_CMD_MS);
    CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(wr.duty, 0);
}

/*
 * A pivot: one wheel drives while the other is told to stand still. The
 * resting wheel is held with zero duty, and standing still is not a stall.
 */
static void
test_one_wheel_at_rest(void) {
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_speed(60, 0, 2000));
    for (int t = 0; t < 150; t++) {
        sim_tick();
        CHECK_EQ(wr.duty, 0);
        CHECK(!drive_poll_event(&ev)); /* no stall, nothing else */
    }
    CHECK_EQ(drive_status()->mode, DRIVE_SPEED);
    CHECK(wl.duty > 0);
    CHECK(abs(drive_status()->spd_l_x10 - 600) <= 60);
    CHECK_EQ(drive_status()->set_r_x10, 0);
    CHECK_EQ(drive_status()->duty_r, 0);
    CHECK(fabs(wr.pos) < 0.5);
    CHECK(!drive_status()->logging); /* a plain speed command is not a logged test */
}

/*
 * A command never inherits anything from the one before it: not the
 * integrator of the speed loops, not the ramp of a run, not queued events,
 * not changed gains after a restart.
 */
static void
test_each_command_starts_clean(void) {
    drive_event_t ev;

    /* After a stop the status shows a robot at rest. */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_speed(100, 100, 5000));
    for (int t = 0; t < 100; t++) {
        sim_tick();
    }
    int16_t steady_duty = wl.duty;
    CHECK(steady_duty > 600); /* most of this is the integrator by now */
    drive_stop();
    CHECK_EQ(drive_status()->set_l_x10, 0);
    CHECK_EQ(drive_status()->set_r_x10, 0);
    CHECK_EQ(drive_status()->duty_l, 0);
    CHECK_EQ(drive_status()->duty_r, 0);
    for (int t = 0; t < 60; t++) {
        sim_tick();
    }

    /*
     * A slow command from rest. Its first duty is the proportional part,
     * 366 / 256 * 200 = 285, plus one integrator step, 4571 * 200 / 100 / 256 = 35.
     * Any integrator left over from the earlier command would add hundreds.
     */
    CHECK(drive_cmd_speed(20, 20, 1000));
    sim_tick();
    CHECK_EQ(wl.duty, 320);
    CHECK_EQ(wr.duty, 320);
    drive_stop();

    /*
     * A new command given while another is still running also starts from
     * clean loops. At 100 mm/s a command for 20 mm/s sees an error of about
     * -800, and with no integrator left the output goes straight to about
     * -1140. With the old integrator still in place it would be near -340.
     */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_speed(100, 100, 5000));
    for (int t = 0; t < 100; t++) {
        sim_tick();
    }
    CHECK(drive_cmd_speed(20, 20, 1000));
    sim_tick();
    CHECK(wl.duty < -900);
    CHECK(wr.duty < -900);

    /* A second run starts its ramp from zero again: 3 mm/s on its first tick. */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_run(60, CRUISE_SPEED_MM_S));
    CHECK(drive_status()->logging); /* a run is a logged test */
    CHECK(run_until(DRIVE_EV_RUN_DONE, &ev, 1000) > 0);
    CHECK(drive_cmd_run(60, CRUISE_SPEED_MM_S));
    sim_tick();
    CHECK_EQ(drive_status()->set_l_x10, RUN_ACCEL_X10_PER_TICK);
    CHECK_EQ(drive_status()->set_r_x10, RUN_ACCEL_X10_PER_TICK);
    drive_stop();

    /* The position zero holds on the following ticks. It is not just a one-off change of the report. */
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_duty(600, 300, 500));
    CHECK(run_until(DRIVE_EV_TIMEOUT, &ev, 100) > 0);
    for (int t = 0; t < 60; t++) {
        sim_tick();
    }
    CHECK(drive_status()->pos_l > 500 && drive_status()->pos_r > 100);
    drive_zero_position();
    sim_tick();
    sim_tick();
    CHECK(abs((int) drive_status()->pos_l) <= 1);
    CHECK(abs((int) drive_status()->pos_r) <= 1);

    /* Starting the firmware again drops queued events and puts the default gains back. */
    CHECK(drive_cmd_duty(300, 300, 10));
    sim_tick();
    sim_tick(); /* its "done" event is now waiting */
    drive_gains()->kp_q8 = 1;
    drive_gains()->ki_q8 = 2;
    drive_gains()->kff_q8 = 3;
    drive_gains()->ff_offset = 4;
    drive_init();
    CHECK(!drive_poll_event(&ev));
    CHECK_EQ(drive_gains()->kp_q8, PI_KP_Q8);
    CHECK_EQ(drive_gains()->ki_q8, PI_KI_Q8);
    CHECK_EQ(drive_gains()->kff_q8, PI_KFF_Q8);
    CHECK_EQ(drive_gains()->ff_offset, PI_FF_OFFSET);
    CHECK_EQ(drive_gains()->out_max, 1200);
    CHECK_EQ(drive_gains()->rate_hz, 100);
}

/*
 * The correction that keeps a run straight may change each wheel's speed by
 * a quarter at most. Holding one wheel for a moment makes the two sides
 * differ by far more than that would need, in both directions.
 */
static void
test_run_correction_is_limited(void) {
    for (int held = 0; held < 2; held++) {
        wheel_t *wheel = held ? &wr : &wl;

        sim_reset(1.4, 0.05, 120, 1.0);
        CHECK(drive_cmd_run(1000, CRUISE_SPEED_MM_S));
        for (int t = 0; t < 100; t++) {
            sim_tick();
        }
        CHECK_EQ(drive_status()->set_l_x10, 1000);
        wheel->stuck = true;
        for (int t = 0; t < 30; t++) { /* 300 ms, shorter than the stall time */
            sim_tick();
            CHECK(drive_status()->set_l_x10 >= 750 && drive_status()->set_l_x10 <= 1250);
            CHECK(drive_status()->set_r_x10 >= 750 && drive_status()->set_r_x10 <= 1250);
        }
        /* The side that was held is behind, so it gets the full extra quarter and the other side loses it. */
        CHECK_EQ(held ? drive_status()->set_r_x10 : drive_status()->set_l_x10, 1250);
        CHECK_EQ(held ? drive_status()->set_l_x10 : drive_status()->set_r_x10, 750);
        wheel->stuck = false;
        drive_stop();
    }
}

/*
 * If nothing reads the events, the queue of four fills up and later events
 * are dropped. The motion itself must not care, and the oldest four are
 * still there in order when someone finally reads them.
 */
static void
test_unread_events_do_not_pile_up(void) {
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_sweep(1000));
    for (int t = 0; t < 700; t++) {
        sim_tick(); /* ten sweep points and the end of the sweep, none of them read */
    }
    CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
    CHECK_EQ(wl.duty, 0);
    for (int32_t point = 1; point <= 4; point++) {
        CHECK(drive_poll_event(&ev));
        CHECK_EQ(ev.type, DRIVE_EV_SWEEP_POINT);
        CHECK_EQ(ev.a, 120 * point);
    }
    CHECK(!drive_poll_event(&ev));

    /* The queue works normally again afterward. */
    CHECK(drive_cmd_duty(300, 300, 50));
    CHECK(run_until(DRIVE_EV_TIMEOUT, &ev, 20) > 0);
}

/*
 * A motor wired backwards turns the wrong way, so more duty makes the error
 * worse. The speed loop must not sit at full duty forever. The stall rule
 * counts a wheel turning the wrong way as stalled, which stops both motors
 * within about half a second.
 */
static void
test_wrong_way_motor_is_stopped(void) {
    static const int16_t speeds[] = {60, -100};

    for (size_t i = 0; i < 2; i++) {
        drive_event_t ev;

        sim_reset(1.4, 0.05, 120, 1.0);
        wr.k = -wr.k; /* the right motor runs backwards */
        CHECK(drive_cmd_speed(speeds[i], speeds[i], 20000));
        int ticks_until_stop = run_until(DRIVE_EV_STALL, &ev, 200);
        CHECK(ticks_until_stop > 0 && ticks_until_stop <= (int) STALL_TICKS + 12);
        CHECK_EQ(ev.a, 1); /* the right wheel is the one reported */
        CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
        CHECK_EQ(wl.duty, 0);
        CHECK_EQ(wr.duty, 0);
        CHECK(fabs(wr.pos) < 80.0); /* it did not get far the wrong way */
    }
}

/*
 * Random commands, stops and locks for a long time, on random motors. After
 * every tick the basic promises must hold: duty inside full scale, motors
 * untouched while locked, and every command ends by itself.
 */
static void
test_random_command_storm(void) {
    uint32_t state = 12345;
    int idle_for = 0, busy_for = 0, commands = 0, finished = 0;
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    for (long t = 0; t < 400000; t++) {
        state = state * 1664525u + 1013904223u;
        uint32_t r = state >> 8;
        int16_t a = (int16_t) ((int) (r % 2601u) - 1300); /* past both limits now and then */
        int16_t b = (int16_t) ((int) ((r >> 5) % 2601u) - 1300);
        uint16_t ms = (uint16_t) ((r >> 3) % 32000u);

        switch (r % 400u) {
        case 0:
            commands += drive_cmd_duty(a, b, ms);
            break;
        case 1:
            commands += drive_cmd_speed((int16_t) (a / 4), (int16_t) (b / 4), ms);
            break;
        case 2:
            commands += drive_cmd_step((int16_t) (a / 4), ms);
            break;
        case 3:
            commands += drive_cmd_run((int16_t) (a * 2), (int16_t) (b / 4));
            break;
        case 4:
            commands += drive_cmd_sweep((int16_t) (b + 300));
            break;
        case 5:
            drive_stop();
            break;
        case 6:
            motor_lock();
            break;
        case 7:
        case 8:
            motor_unlock();
            break;
        case 9:
            drive_zero_position();
            break;
        case 10: /* a different robot: weak, strong, sluggish, sticky or with a wheel held */
            wl.k = 0.3 + (double) (r % 30u) / 10.0;
            wr.k = 0.3 + (double) ((r >> 4) % 30u) / 10.0;
            wl.tau = wr.tau = 0.01 + (double) ((r >> 9) % 20u) / 100.0;
            wl.deadband = wr.deadband = (double) ((r >> 6) % 400u);
            wl.stuck = ((r >> 12) % 5u) == 0u;
            break;
        default:
            break;
        }

        int calls_before = motor_set_calls;
        bool locked_before = motor_locked();
        sim_tick();
        while (drive_poll_event(&ev)) {
            finished += ev.type != DRIVE_EV_SWEEP_POINT;
        }

        CHECK_EQ(motor_set_out_of_range, 0);
        if (locked_before) {
            /* A locked robot is idle and the control loop leaves the motors alone. */
            CHECK_EQ(motor_set_calls, calls_before);
            CHECK_EQ(drive_status()->mode, DRIVE_IDLE);
            CHECK(wl.duty == 0 && wr.duty == 0);
        }
        if (drive_status()->mode == DRIVE_IDLE) {
            CHECK(wl.duty == 0 && wr.duty == 0); /* idle always means braked */
            CHECK(!drive_status()->logging);
            idle_for++;
            busy_for = 0;
        } else {
            busy_for++;
            idle_for = 0;
        }
        /* The longest any command may run: a 30 s run or command plus the rest phases around it. */
        CHECK(busy_for <= 3200);
        if (busy_for > 3200) {
            printf("  a command never ended (mode %d) at tick %ld\n", drive_status()->mode, t);
            return;
        }
    }
    CHECK(commands > 1000); /* the storm really did start many commands */
    CHECK(finished > 500);  /* and many ran to an event */
    (void) idle_for;
}

/*
 * A run measures its distance from where each wheel is when it starts, and
 * the position report is measured from where the robot was at start-up.
 * Both must hold when the wheels have already turned, by different amounts.
 */
static void
test_run_after_earlier_motion(void) {
    drive_event_t ev;

    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(drive_cmd_duty(800, 300, 1500)); /* a curve: the left wheel travels much further */
    CHECK(run_until(DRIVE_EV_TIMEOUT, &ev, 400) > 0);
    for (int i = 0; i < 50; i++) {
        sim_tick();
    }
    double start_l = wl.pos, start_r = wr.pos;
    CHECK(start_l - start_r > 50.0);

    CHECK(drive_cmd_run(300, CRUISE_SPEED_MM_S));
    CHECK(run_until(DRIVE_EV_RUN_DONE, &ev, 3000) > 0);
    CHECK(fabs((wl.pos - start_l) - 300.0) < 3.0);
    CHECK(fabs((wr.pos - start_r) - 300.0) < 3.0);
    CHECK(fabs(ev.a / 10.0 - 300.0) < 3.0); /* the report is the distance of this run, not the total */
    CHECK(fabs(ev.b / 10.0 - 300.0) < 3.0);

    /* A robot whose encoders already hold counts when the firmware starts reports position zero. */
    wl.pos = 250.0;
    wr.pos = -40.0;
    latched_l = counts_of(wl.pos);
    latched_r = counts_of(wr.pos);
    wl.v = wr.v = 0.0;
    wl.duty = wr.duty = 0;
    drive_init();
    sim_tick();
    CHECK_EQ(drive_status()->pos_l, 0);
    CHECK_EQ(drive_status()->pos_r, 0);
    CHECK_EQ(drive_status()->spd_l_x10, 0); /* and no phantom speed from the jump */
    CHECK_EQ(drive_status()->spd_r_x10, 0);

    /* One wheel twice as strong as the other: the correction is at its limit and the run still ends straight. */
    static const double scales[] = {0.5, 2.0};
    for (size_t i = 0; i < 2; i++) {
        sim_reset(1.0, 0.05, 120, scales[i]);
        CHECK(drive_cmd_run(500, PUSH_SPEED_MM_S));
        CHECK(run_until(DRIVE_EV_RUN_DONE, &ev, 3000) > 0);
        CHECK(fabs(wl.pos - wr.pos) < 2.0);
        CHECK(fabs((wl.pos + wr.pos) / 2.0 - 500.0) < 3.0);
    }
}

/*
 * A run commanded faster than the motors can go must still end straight.
 * The ramp has to stop rising once a motor is at full duty. Otherwise both
 * loops sit at the limit and the weaker wheel falls behind.
 */
static void
test_run_faster_than_possible(void) {
    static const int16_t speeds[] = {150, 200, 300};

    for (size_t i = 0; i < 3; i++) {
        drive_event_t ev;

        sim_reset(1.4, 0.05, 120, 0.90); /* tops out near 151 and 136 mm/s */
        CHECK(drive_cmd_run(500, speeds[i]));
        CHECK(run_until(DRIVE_EV_RUN_DONE, &ev, 3000) > 0);
        CHECK(fabs(wl.pos - wr.pos) < 2.0);
        CHECK(fabs((wl.pos + wr.pos) / 2.0 - 500.0) < 3.0);
        if (fabs(wl.pos - wr.pos) >= 2.0) {
            printf("  run 500 at %d mm/s: left %.1f mm, right %.1f mm\n", speeds[i], wl.pos, wr.pos);
        }
    }
}

static void
test_arguments(void) {
    sim_reset(1.4, 0.05, 120, 1.0);
    CHECK(!drive_cmd_speed(MAX_SPEED_MM_S + 1, 0, 1000));
    CHECK(!drive_cmd_speed(0, -MAX_SPEED_MM_S - 1, 1000));
    CHECK(!drive_cmd_speed(60, 60, 0));
    CHECK(!drive_cmd_speed(60, 60, MAX_CMD_MS + 1u));
    CHECK(!drive_cmd_duty(1001, 0, 1000));
    CHECK(!drive_cmd_duty(0, -1001, 1000));
    CHECK(!drive_cmd_duty(-1001, 0, 1000));
    CHECK(!drive_cmd_duty(0, 1001, 1000));
    CHECK(!drive_cmd_duty(1001, 1001, 1000));
    CHECK(!drive_cmd_duty(500, 500, 0));
    CHECK(!drive_cmd_duty(500, 500, MAX_CMD_MS + 1u));
    CHECK(drive_cmd_duty(1000, -1000, MAX_CMD_MS)); /* the limits themselves are allowed */
    drive_stop();
    CHECK(!drive_cmd_step(0, 1000));
    CHECK(!drive_cmd_step(60, 0));
    CHECK(!drive_cmd_run(0, 100));
    CHECK(!drive_cmd_run(RUN_MAX_MM + 1, 100));
    CHECK(!drive_cmd_run(500, 0));
    CHECK(!drive_cmd_run(500, -100));
    CHECK(!drive_cmd_sweep(0));
    CHECK(!drive_cmd_sweep(1001));
    CHECK_EQ(drive_status()->mode, DRIVE_IDLE);

    /* drive_stop() from any mode brakes at once. */
    CHECK(drive_cmd_speed(100, 100, 5000));
    for (int i = 0; i < 30; i++) {
        sim_tick();
    }
    CHECK(wl.duty != 0);
    drive_stop();
    CHECK_EQ(wl.duty, 0);
    CHECK_EQ(drive_status()->mode, DRIVE_IDLE);

    /* Position is counted from drive_zero_position(). */
    sim_tick();
    CHECK(drive_status()->pos_l > 0);
    drive_zero_position();
    CHECK_EQ(drive_status()->pos_l, 0);
    CHECK_EQ(drive_status()->pos_r, 0);
}

int
main(void) {
    test_step_sequence();
    test_step_grid();
    test_step_defaults();
    test_run();
    test_stall();
    test_lock();
    test_open_loop();
    test_command_duration();
    test_run_faster_than_possible();
    test_run_after_earlier_motion();
    test_wrong_way_motor_is_stopped();
    test_unread_events_do_not_pile_up();
    test_one_wheel_at_rest();
    test_each_command_starts_clean();
    test_run_correction_is_limited();
    test_random_command_storm();
    test_arguments();
    CHECK_EQ(motor_set_out_of_range, 0); /* drive.c never asked for more than full duty */
    return test_result("test_drive_sim");
}
