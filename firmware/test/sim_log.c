/*
 * sim_log.c - prints the lines the robot would send, from the motor model.
 *
 * Host only. It runs the real drive.c and report.c against test/motor_model.h
 * and writes the same C/D/R/W/F lines the firmware sends, so tools/analyze.py,
 * tools/plot.py and tools/capture.py can be tried without a robot:
 *
 *   build/host/sim_log step 60  > step60.log
 *   build/host/sim_log run 500  > run500.log
 *   build/host/sim_log sweep    > sweep.log
 *
 * The output is SIMULATED and says so on its first line. It is not a
 * measurement and must never be filed as validation evidence.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "motor_model.h"

#include "fit.h"
#include "fmt.h"
#include "report.h"

static char line_buf[128];
static fmt_t line;
static fit_points_t sweep_points;
static uint32_t now_ms = 1000;

static void
begin(void) {
    fmt_init(&line, line_buf, sizeof line_buf - 1u);
}

static void
end(void) {
    line_buf[line.len] = '\0';
    puts(line_buf);
}

/* Run until the drive is idle again and its events are printed. Returns false on a stall or lock. */
static bool
run_to_idle(int max_ticks) {
    drive_event_t ev;
    bool ok = true;

    for (int t = 0; t < max_ticks; t++) {
        sim_tick();
        now_ms += CONTROL_MS;
        bool was_logging = drive_status()->logging;

        while (drive_poll_event(&ev)) {
            if (ev.type == DRIVE_EV_SWEEP_POINT) {
                fit_add(&sweep_points, (int16_t) ev.a, (int16_t) ((ev.b + ev.c) / 2));
            }
            if (ev.type == DRIVE_EV_STALL || ev.type == DRIVE_EV_LOCKED) {
                ok = false;
            }
            begin();
            if (report_event(&line, &ev)) {
                end();
            }
            if (ev.type == DRIVE_EV_SWEEP_DONE) {
                fit_result_t fit;
                if (fit_line(&sweep_points, SWEEP_MIN_SPEED_X10, &fit)) {
                    begin();
                    report_fit(&line, &fit);
                    end();
                    begin();
                    report_fit_hint(&line, &fit);
                    end();
                }
            }
        }
        if (was_logging) {
            begin();
            report_telemetry(&line, now_ms, 10000, drive_status());
            end();
        }
        if (drive_status()->mode == DRIVE_IDLE) {
            return ok;
        }
    }
    return false;
}

int
main(int argc, char **argv) {
    const char *what = (argc > 1) ? argv[1] : "";
    int value = (argc > 2) ? atoi(argv[2]) : 0;

    /* A plausible motor: 0.14 mm/s per duty count, 50 ms time constant, 10 % deadband. */
    sim_reset(1.4, 0.05, 120, 0.95);
    fit_clear(&sweep_points);

    puts("# SIMULATED by test/sim_log.c from a motor model. Not a measurement.");
    begin();
    report_config(&line);
    end();

    bool started;
    if (strcmp(what, "step") == 0) {
        started = drive_cmd_step((int16_t) (value ? value : PUSH_SPEED_MM_S), STEP_HOLD_MS);
    } else if (strcmp(what, "run") == 0) {
        started = drive_cmd_run((int16_t) (value ? value : 500), CRUISE_SPEED_MM_S);
    } else if (strcmp(what, "sweep") == 0) {
        started = drive_cmd_sweep(1000);
    } else {
        fprintf(stderr, "usage: sim_log step [mm/s] | run [mm] | sweep\n");
        return 2;
    }
    if (!started) {
        fprintf(stderr, "sim_log: the drive refused the command\n");
        return 2;
    }
    return run_to_idle(6000) ? 0 : 1;
}
