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
        } else if (at_speed == 0) {
            rest++;
        } else {
            after++;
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
    CHECK(ticks >= (int) STALL_TICKS && ticks <= (int) STALL_TICKS + 2);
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
    CHECK_EQ(drive_status()->set_l_x10, 0);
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
    test_arguments();
    CHECK_EQ(motor_set_out_of_range, 0); /* drive.c never asked for more than full duty */
    return test_result("test_drive_sim");
}
