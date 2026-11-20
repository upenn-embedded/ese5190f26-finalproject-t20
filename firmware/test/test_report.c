/*
 * test_report.c - host tests for report.c: the exact text of every line the
 * firmware sends on the debug UART.
 *
 * Nothing in the firmware reads these lines back, so a changed field order
 * or a reworded line compiles fine and only shows up later as a broken tool:
 *
 *   tools/analyze.py  wants exactly 11 integer fields on a D line and 8 on a T line
 *   tools/plot.py     indexes the D, W, F, R and C fields by position
 *   tools/capture.py  waits for "# step done", "# done", "# sweep: suggested gains"
 *                     and aborts on "# STALL", "# LOCKED" and "# run TIMEOUT"
 *
 * Every expected line below is written out as a literal, with the arithmetic
 * next to it where a number had to be worked out.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "drive.h"
#include "fit.h"
#include "fmt.h"
#include "looptime.h"
#include "pi.h"
#include "report.h"
#include "test.h"

/*
 * The room commands.c gives one line: LINE_MAX is 100 and out_begin() keeps
 * one byte for the newline. commands.c is not part of this build, so the
 * number is repeated here.
 */
#define LINE_CAP 99u

static char line_buf[LINE_CAP + 1u]; /* one spare byte, so the text is always terminated */
static fmt_t line;

static void
begin(void) {
    memset(line_buf, 0, sizeof line_buf);
    fmt_init(&line, line_buf, (uint16_t) LINE_CAP);
}

/* True if the text since begin() is exactly `want` and nothing was dropped. Prints both on a mismatch. */
static bool
line_is(const char *want) {
    size_t n = strlen(want);

    if (line.overflow == 0u && (size_t) line.len == n && memcmp(line_buf, want, n) == 0) {
        return true;
    }
    printf("  got  \"%.*s\"%s\n  want \"%s\"\n", (int) line.len, line_buf, line.overflow ? " (overflow)" : "", want);
    return false;
}

/*
 * The number of comma separated fields after the leading letter, or -1 if
 * the line does not start with "<letter>," or a field is not what analyze.py
 * accepts as an integer: an optional minus sign and one to ten digits.
 */
static int
int_fields(char letter) {
    const char *p = line_buf;
    int fields = 0;

    if (line.len < 3u || p[0] != letter || p[1] != ',') {
        return -1;
    }
    p += 2;
    for (;;) {
        int digits = 0;
        if (*p == '-') {
            p++;
        }
        while (*p >= '0' && *p <= '9') {
            p++;
            digits++;
        }
        if (digits < 1 || digits > 10) {
            return -1;
        }
        fields++;
        if (*p == '\0') {
            return fields;
        }
        if (*p != ',') {
            return -1;
        }
        p++;
    }
}

/* ---- C line ------------------------------------------------------------------ */

static void
test_config(void) {
    /*
     * Worked out from config.h by hand:
     *   counts per wheel rev = 7 pulses * 4 edges * 100 gear ratio = 2800
     *   nm per count = pi * 34 mm / 2800 = 106814150 nm / 2800 = 38148.4 -> 38148
     *   duty max     = 24 MHz / 20 kHz PWM = 1200
     *   control rate = 100 Hz
     * plot.py reads the first field to turn counts into millimeters.
     */
    begin();
    report_config(&line);
    CHECK(line_is("C,38148,2800,1200,100"));
}

/* ---- D line ------------------------------------------------------------------ */

static void
telemetry(uint32_t ms, uint16_t period_us, const drive_status_t *st) {
    begin();
    report_telemetry(&line, ms, period_us, st);
}

static void
test_telemetry_text(void) {
    /*
     * Every value is different from its neighbors, so two swapped fields
     * (left and right, setpoint and measurement) cannot go unnoticed. The
     * mode numbers 3, 4 and 5 are the ones plot.py selects rows by.
     */
    const drive_status_t step = {
        .mode = DRIVE_STEP, .logging = true, .set_l_x10 = 600, .set_r_x10 = 610, .spd_l_x10 = 587, .spd_r_x10 = 593, .duty_l = 431, .duty_r = 452, .pos_l = 1234, .pos_r = 1250};
    telemetry(12340, 10004, &step);
    CHECK(line_is("D,12340,10004,3,600,610,587,593,431,452,1234,1250"));
    CHECK_EQ(int_fields('D'), 11);

    /* Driving backward: every signed field keeps its sign. The time is past 65535 ms. */
    const drive_status_t back = {
        .mode = DRIVE_RUN, .logging = true, .set_l_x10 = -1000, .set_r_x10 = -1010, .spd_l_x10 = -987, .spd_r_x10 = -993, .duty_l = -731, .duty_r = -752, .pos_l = -13107, .pos_r = -13120};
    telemetry(70000, 9996, &back);
    CHECK(line_is("D,70000,9996,4,-1000,-1010,-987,-993,-731,-752,-13107,-13120"));
    CHECK_EQ(int_fields('D'), 11);

    /* Turning on the spot: the left side negative, the right side positive. */
    const drive_status_t spin = {
        .mode = DRIVE_SPEED, .logging = false, .set_l_x10 = -600, .set_r_x10 = 610, .spd_l_x10 = -587, .spd_r_x10 = 593, .duty_l = -431, .duty_r = 452, .pos_l = -70000, .pos_r = 70001};
    telemetry(1000, 10000, &spin);
    CHECK(line_is("D,1000,10000,2,-600,610,-587,593,-431,452,-70000,70001"));

    /* The sweep is open loop: setpoints are 0 while speed and duty are not. */
    const drive_status_t sweep = {
        .mode = DRIVE_SWEEP, .logging = true, .set_l_x10 = 0, .set_r_x10 = 0, .spd_l_x10 = 812, .spd_r_x10 = 797, .duty_l = 600, .duty_r = 599, .pos_l = 100000, .pos_r = 99000};
    telemetry(5, 10001, &sweep);
    CHECK(line_is("D,5,10001,5,0,0,812,797,600,599,100000,99000"));

    /* At rest right after boot the line still has all eleven fields. */
    const drive_status_t idle = {.mode = DRIVE_IDLE};
    telemetry(0, 0, &idle);
    CHECK(line_is("D,0,0,0,0,0,0,0,0,0,0,0"));
    CHECK_EQ(int_fields('D'), 11);
}

static void
test_telemetry_extremes(void) {
    drive_status_t st = {.mode = DRIVE_SWEEP,
                         .logging = true,
                         .set_l_x10 = INT16_MIN,
                         .set_r_x10 = INT16_MIN,
                         .spd_l_x10 = INT16_MIN,
                         .spd_r_x10 = INT16_MIN,
                         .duty_l = INT16_MIN,
                         .duty_r = INT16_MIN,
                         .pos_l = INT32_MIN,
                         .pos_r = INT32_MIN};

    /* The most negative value of every signed field, at the last millisecond before the tick counter wraps. */
    telemetry(UINT32_MAX, UINT16_MAX, &st);
    CHECK(line_is("D,4294967295,65535,5,-32768,-32768,-32768,-32768,-32768,-32768,-2147483648,-2147483648"));
    CHECK_EQ(int_fields('D'), 11);

    /*
     * The longest D line there can be. mode is a uint8_t, so 255 is the
     * widest it can print even though no such mode exists:
     *   "D," 2 + ms 10 + ",65535" 6 + ",255" 4 + 6 * ",-32768" 42 + 2 * ",-2147483648" 24 = 88
     * It has to fit the 99 characters commands.c allows, or the end of the
     * line (the positions) would be cut off.
     */
    st.mode = 255;
    telemetry(UINT32_MAX, UINT16_MAX, &st);
    CHECK(line_is("D,4294967295,65535,255,-32768,-32768,-32768,-32768,-32768,-32768,-2147483648,-2147483648"));
    CHECK_EQ(line.len, 88);
    CHECK_EQ(line.overflow, 0);
    CHECK_EQ(int_fields('D'), 11);

    /* The positive ends. */
    const drive_status_t top = {.mode = DRIVE_RUN,
                                .logging = true,
                                .set_l_x10 = INT16_MAX,
                                .set_r_x10 = INT16_MAX,
                                .spd_l_x10 = INT16_MAX,
                                .spd_r_x10 = INT16_MAX,
                                .duty_l = INT16_MAX,
                                .duty_r = INT16_MAX,
                                .pos_l = INT32_MAX,
                                .pos_r = INT32_MAX};
    telemetry(UINT32_MAX, UINT16_MAX, &top);
    CHECK(line_is("D,4294967295,65535,4,32767,32767,32767,32767,32767,32767,2147483647,2147483647"));
}

/* ---- T line ------------------------------------------------------------------ */

static void
test_timing(void) {
    looptime_t t;

    /*
     * Nothing measured yet. looptime_reset() parks min at 65535 so the first
     * period becomes the minimum. Printing that would put min above max and
     * average, and analyze.py would reject the line, so min must read 0.
     * The last field is the caller's dropped-line count, not part of the window.
     */
    looptime_reset(&t);
    begin();
    report_timing(&line, &t, 7);
    CHECK(line_is("T,0,0,0,0,0,0,0,7"));
    CHECK_EQ(int_fields('T'), 8);

    /* Overruns and execution time are still reported in an empty window. */
    looptime_reset(&t);
    looptime_overrun(&t);
    looptime_exec(&t, 250);
    begin();
    report_timing(&line, &t, 0);
    CHECK(line_is("T,0,0,0,0,0,1,250,0"));

    /*
     * A real window, with a different number in every field:
     *   periods 9990, 10020, 10000 and 12001 us -> count 4, min 9990, max 12001
     *   average = 42011 / 4 = 10502.75 -> 10503
     *   12001 is outside 10 ms +/- 1 ms -> 1 out of band
     *   two overruns, longest execution 395 us, 17 dropped lines
     */
    looptime_reset(&t);
    (void) looptime_period(&t, 9990);
    (void) looptime_period(&t, 10020);
    (void) looptime_period(&t, 10000);
    (void) looptime_period(&t, 12001);
    looptime_overrun(&t);
    looptime_overrun(&t);
    looptime_exec(&t, 180);
    looptime_exec(&t, 395);
    looptime_exec(&t, 200);
    begin();
    report_timing(&line, &t, 17);
    CHECK(line_is("T,4,9990,12001,10503,1,2,395,17"));
    CHECK_EQ(int_fields('T'), 8);

    /* A single period keeps its own value as min, max and average: min is only forced to 0 when count is 0. */
    looptime_reset(&t);
    (void) looptime_period(&t, 10007);
    begin();
    report_timing(&line, &t, 0);
    CHECK(line_is("T,1,10007,10007,10007,0,0,0,0"));

    /* The widest values the 16-bit fields can take: a 70 ms gap is clamped to 65535 us. */
    looptime_reset(&t);
    (void) looptime_period(&t, 70000);
    looptime_overrun(&t);
    looptime_exec(&t, 99999);
    begin();
    report_timing(&line, &t, UINT16_MAX);
    CHECK(line_is("T,1,65535,65535,65535,1,1,65535,65535"));
    CHECK_EQ(int_fields('T'), 8);
}

/* ---- E line ------------------------------------------------------------------ */

static void
encoders(int32_t pos_l, int32_t pos_r, uint16_t errors) {
    /* Speeds and duties are set to prove that only the positions reach this line. */
    const drive_status_t st = {
        .mode = DRIVE_SPEED, .logging = true, .set_l_x10 = 111, .set_r_x10 = 222, .spd_l_x10 = 333, .spd_r_x10 = 444, .duty_l = 555, .duty_r = 666, .pos_l = pos_l, .pos_r = pos_r};

    begin();
    report_encoders(&line, &st, errors);
}

static void
test_encoders(void) {
    /*
     * The millimeter fields are the count fields converted, left then right:
     *   2800 counts = one wheel turn = 2800 * 38148 nm = 106.81 mm  -> "106.8"
     *   -1400 counts = half a turn backward = -53.41 mm              -> "-53.4"
     * This is the number the wheel diameter calibration in the README compares with a ruler.
     */
    encoders(2800, -1400, 3);
    CHECK(line_is("E,2800,-1400,106.8,-53.4,3"));

    /* The same with the wheels exchanged: each distance follows its own wheel. */
    encoders(-1400, 2800, 0);
    CHECK(line_is("E,-1400,2800,-53.4,106.8,0"));

    /* Right after "z". */
    encoders(0, 0, 0);
    CHECK(line_is("E,0,0,0.0,0.0,0"));

    /*
     * Less than a millimeter. The minus sign must survive a zero in front of
     * the decimal point.
     *   500 mm = 500e6 nm / 38148 = 13106.8 -> 13107 counts = 500.006 mm -> "500.0"
     *   -2 counts = -0.076 mm -> "-0.1"
     */
    encoders(13107, -2, 0);
    CHECK(line_is("E,13107,-2,500.0,-0.1,0"));

    /*
     * The ends of the count range do not overflow the distance:
     *   2147483648 * 38148 nm = 81922206203904 nm = 81922206.2 mm
     * The decode error count is 16 bits wide.
     */
    encoders(INT32_MIN, INT32_MAX, UINT16_MAX);
    CHECK(line_is("E,-2147483648,2147483647,-81922206.2,81922206.2,65535"));
}

/* ---- G line ------------------------------------------------------------------ */

static void
test_gains(void) {
    /* out_max and rate_hz belong to the controller, not to the "g" command, and must not be printed. */
    pi_gains_t g = {.kp_q8 = 366, .ki_q8 = 4571, .kff_q8 = 179, .ff_offset = 120, .out_max = 1200, .rate_hz = 100};

    /* The order is the argument order of the "g" command: kp ki kff offset. */
    begin();
    report_gains(&line, &g);
    CHECK(line_is("G,366,4571,179,120"));

    g.kp_q8 = INT16_MIN;
    g.ki_q8 = INT16_MAX;
    g.kff_q8 = -1;
    g.ff_offset = 0;
    begin();
    report_gains(&line, &g);
    CHECK(line_is("G,-32768,32767,-1,0"));
}

/* ---- Motion events ----------------------------------------------------------- */

static bool
event(drive_event_type_t type, int32_t a, int32_t b, int32_t c) {
    const drive_event_t ev = {.type = type, .a = a, .b = b, .c = c};

    begin();
    return report_event(&line, &ev);
}

/* The sensor, IMU, object and counter lines. Each field has its own value so a swapped or missing field shows. */
static void
test_sensor_and_link_lines(void) {
    adc_snapshot_t adc = {
        .raw = {101, 202, 303, 404, 505},
        .frames = 60000,
        .trip = {3000, 3100, 3200, 3300},
        .clear = {2800, 2700, 2600, 2500},
        .valid_mask = 0x0f,
        .unsafe_mask = 0x05,
        .latched_mask = 0x84,
        .age_ms = 2,
    };

    /* A,<five raw readings>,<valid>,<unsafe>,<latched>,<age ms>,<scans>,<locked> */
    begin();
    report_adc(&line, &adc, true);
    CHECK(line_is("A,101,202,303,404,505,15,5,132,2,60000,1"));
    begin();
    report_adc(&line, &adc, false);
    CHECK(line_is("A,101,202,303,404,505,15,5,132,2,60000,0"));

    /* K,<sensor>,<trip>,<clear> for each of the four cliff sensors. */
    static const char *const thresholds[4] = {"K,0,3000,2800", "K,1,3100,2700", "K,2,3200,2600", "K,3,3300,2500"};
    for (uint8_t sensor = 0; sensor < 4u; sensor++) {
        begin();
        report_cliff_threshold(&line, &adc, sensor);
        CHECK(line_is(thresholds[sensor]));
    }

    /* I,<ms>,<state>,<raw z>,<bias z>,<yaw mdps>,<sample ms>,<samples>,<calibration samples>,<errors> */
    imu_status_t imu = {
        .state = IMU_READY,
        .raw_z = -84,
        .bias_z = 80,
        .yaw_mdps = -1435,
        .sample_ms = 123456,
        .samples = 777,
        .calibration_samples = 208,
        .errors = 3,
    };
    begin();
    report_imu(&line, 4000000000u, &imu);
    CHECK(line_is("I,4000000000,2,-84,80,-1435,123456,777,208,3"));
    imu.state = IMU_FAULT;
    imu.yaw_mdps = 287411;
    begin();
    report_imu(&line, 0, &imu);
    CHECK(line_is("I,0,3,-84,80,287411,123456,777,208,3"));

    /* O,<sequence>,<x mm>,<y mm>,<target x mm>,<target y mm> */
    packet_task_t task = {.sequence = 65535, .x_mm = 1016, .y_mm = 762, .target_x_mm = 1, .target_y_mm = 2};
    begin();
    report_object(&line, &task);
    CHECK(line_is("O,65535,1016,762,1,2"));

    /* U,<debug rx lost>,<debug tx dropped>,<bridge rx errors>,<bridge tx dropped> */
    begin();
    report_uart_counters(&line, 1, 22, 333, 4444);
    CHECK(line_is("U,1,22,333,4444"));
}

static void
test_events_with_a_line(void) {
    /* Step done: a is the commanded speed in 0.1 mm/s. b and c are not part of the event. */
    CHECK(event(DRIVE_EV_STEP_DONE, 600, 77, 88));
    CHECK(line_is("# step done: 60.0 mm/s"));
    CHECK(event(DRIVE_EV_STEP_DONE, -605, 0, 0));
    CHECK(line_is("# step done: -60.5 mm/s"));

    /* Run done: left and right distance in 0.1 mm, then the duration in ms. plot.py reads R as float, float, int. */
    CHECK(event(DRIVE_EV_RUN_DONE, 5003, 4998, 6120));
    CHECK(line_is("R,500.3,499.8,6120"));
    /* A backward run, with one wheel short of a full millimeter. */
    CHECK(event(DRIVE_EV_RUN_DONE, -5003, -4, 6120));
    CHECK(line_is("R,-500.3,-0.4,6120"));
    CHECK(event(DRIVE_EV_RUN_DONE, INT32_MIN, INT32_MAX, INT32_MAX));
    CHECK(line_is("R,-214748364.8,214748364.7,2147483647"));

    /* Run timeout: the same three numbers as a sentence, with the time first. */
    CHECK(event(DRIVE_EV_RUN_TIMEOUT, 1205, 1198, 30000));
    CHECK(line_is("# run TIMEOUT after 30000 ms at 120.5 / 119.8 mm"));
    CHECK(event(DRIVE_EV_RUN_TIMEOUT, -1205, -7, 30000));
    CHECK(line_is("# run TIMEOUT after 30000 ms at -120.5 / -0.7 mm"));
    /* The longest event line there can be still fits. */
    CHECK(event(DRIVE_EV_RUN_TIMEOUT, INT32_MIN, INT32_MIN, INT32_MIN));
    CHECK(line_is("# run TIMEOUT after -2147483648 ms at -214748364.8 / -214748364.8 mm"));

    /* Sweep point: duty, then left and right speed, all plain integers. */
    CHECK(event(DRIVE_EV_SWEEP_POINT, 600, 812, 797));
    CHECK(line_is("W,600,812,797"));
    CHECK_EQ(int_fields('W'), 3);
    CHECK(event(DRIVE_EV_SWEEP_POINT, -600, -812, 797));
    CHECK(line_is("W,-600,-812,797"));

    /* A timed "d" or "v" command ran out. The event fields are ignored. */
    CHECK(event(DRIVE_EV_TIMEOUT, 1, 2, 3));
    CHECK(line_is("# done"));

    /* The stall line names the wheel that stalled: a is 0 for left and 1 for right. */
    CHECK(event(DRIVE_EV_STALL, 0, 0, 0));
    CHECK(line_is("# STALL left wheel: motors stopped"));
    CHECK(event(DRIVE_EV_STALL, 1, 0, 0));
    CHECK(line_is("# STALL right wheel: motors stopped"));

    CHECK(event(DRIVE_EV_LOCKED, 1, 2, 3));
    CHECK(line_is("# LOCKED: motors stopped"));
}

static void
test_events_without_a_line(void) {
    /*
     * These return false and add nothing. commands.c sends a line only when
     * report_event() returns true, and it prints the fit lines itself after
     * SWEEP_DONE.
     */
    CHECK(!event(DRIVE_EV_NONE, 1, 2, 3));
    CHECK_EQ(line.len, 0);
    CHECK(!event(DRIVE_EV_SWEEP_DONE, 1, 2, 3));
    CHECK_EQ(line.len, 0);

    /* A type that does not exist (a corrupted event) is not turned into a line either. */
    CHECK(!event((drive_event_type_t) 99, 1, 2, 3));
    CHECK_EQ(line.len, 0);
    CHECK_EQ(line.overflow, 0);
}

/* ---- F line and the gain hint -------------------------------------------------- */

static void
test_fit(void) {
    fit_result_t fit = {.k_q8 = 358, .deadband = 96, .used = 9};

    /* Slope in Q8, deadband in duty counts, number of points used. */
    begin();
    report_fit(&line, &fit);
    CHECK(line_is("F,358,96,9"));
    CHECK_EQ(int_fields('F'), 3);

    /* A fitted line can cross zero speed at a negative duty. */
    fit.k_q8 = 512;
    fit.deadband = -40;
    fit.used = 3;
    begin();
    report_fit(&line, &fit);
    CHECK(line_is("F,512,-40,3"));

    fit.k_q8 = INT32_MAX;
    fit.deadband = INT16_MIN;
    fit.used = 255;
    begin();
    report_fit(&line, &fit);
    CHECK(line_is("F,2147483647,-32768,255"));
}

static void
fit_hint(int32_t k_q8) {
    /* The deadband and the point count must not change the suggestion. */
    const fit_result_t fit = {.k_q8 = k_q8, .deadband = 123, .used = 7};

    begin();
    report_fit_hint(&line, &fit);
}

static void
test_fit_hint(void) {
    /*
     * The rule in config.h, with loop gain 2.0 and integral time 80 ms:
     *   kp = 2.0 / k        ki = kp / 0.08 s        both printed in Q8
     * The hint is a complete "g" command with feedforward left at 0.
     *
     * k = 358 / 256 = 1.398: kp = 1.4302 -> 366, ki = 366 / 0.08 = 4575
     */
    fit_hint(358);
    CHECK(line_is("# sweep: suggested gains, apply with: g 366 4575 0 0"));

    /* k = 1.0: kp = 2.0 -> 512, ki = 512 / 0.08 = 6400 */
    fit_hint(256);
    CHECK(line_is("# sweep: suggested gains, apply with: g 512 6400 0 0"));

    /* A slow motor, k = 179 / 256 = 0.699: kp = 2.8603 -> 732, ki = 732 / 0.08 = 9150 */
    fit_hint(179);
    CHECK(line_is("# sweep: suggested gains, apply with: g 732 9150 0 0"));

    /*
     * A nearly flat sweep gives huge gains. They stop at 32767, because the
     * "g" command refuses anything that does not fit an int16 and a wrapped
     * value would print as a negative gain.
     *   k = 40 / 256 = 0.156: kp = 12.8 -> 3277, ki = 40962 -> 32767
     */
    fit_hint(40);
    CHECK(line_is("# sweep: suggested gains, apply with: g 3277 32767 0 0"));
    fit_hint(1);
    CHECK(line_is("# sweep: suggested gains, apply with: g 32767 32767 0 0"));
}

static void
test_fit_lines_after_a_sweep(void) {
    fit_points_t points;
    fit_result_t fit;

    /*
     * The way commands.c uses the two functions: fit the sweep points, then
     * print both lines. The points lie on speed = 2 * (duty - 400), so
     * k = 2.0 = 512 in Q8, the deadband is 400, and the three points at or
     * below 400 read zero and are left out: 7 of 10 used.
     *   kp = 2.0 / 2.0 = 1.0 -> 256, ki = 256 / 0.08 = 3200
     */
    fit_clear(&points);
    for (int16_t duty = 120; duty <= 1200; duty = (int16_t) (duty + 120)) {
        fit_add(&points, duty, (int16_t) ((duty > 400) ? 2 * (duty - 400) : 0));
    }
    CHECK(fit_line(&points, 100, &fit));

    begin();
    report_fit(&line, &fit);
    CHECK(line_is("F,512,400,7"));

    begin();
    report_fit_hint(&line, &fit);
    CHECK(line_is("# sweep: suggested gains, apply with: g 256 3200 0 0"));
}

/* ---- A buffer that is too small ---------------------------------------------- */

#define EMITTERS 14u
#define GUARD    8u

/* One call of each report function, with the inputs that give its longest line. */
static void
emit(unsigned which, fmt_t *f) {
    static const drive_event_type_t with_line[7] = {DRIVE_EV_STEP_DONE, DRIVE_EV_RUN_DONE, DRIVE_EV_RUN_TIMEOUT, DRIVE_EV_SWEEP_POINT, DRIVE_EV_TIMEOUT, DRIVE_EV_STALL, DRIVE_EV_LOCKED};
    const drive_status_t st = {.mode = 255,
                               .logging = true,
                               .set_l_x10 = INT16_MIN,
                               .set_r_x10 = INT16_MIN,
                               .spd_l_x10 = INT16_MIN,
                               .spd_r_x10 = INT16_MIN,
                               .duty_l = INT16_MIN,
                               .duty_r = INT16_MIN,
                               .pos_l = INT32_MIN,
                               .pos_r = INT32_MIN};
    const pi_gains_t g = {.kp_q8 = INT16_MIN, .ki_q8 = INT16_MIN, .kff_q8 = INT16_MIN, .ff_offset = INT16_MIN, .out_max = 1200, .rate_hz = 100};
    const fit_result_t fit = {.k_q8 = 1, .deadband = INT16_MIN, .used = 255};
    looptime_t t;

    switch (which) {
    case 0:
        report_config(f);
        break;
    case 1:
        report_telemetry(f, UINT32_MAX, UINT16_MAX, &st);
        break;
    case 2:
        looptime_reset(&t);
        (void) looptime_period(&t, 70000);
        looptime_overrun(&t);
        looptime_exec(&t, 99999);
        report_timing(f, &t, UINT16_MAX);
        break;
    case 3:
        report_encoders(f, &st, UINT16_MAX);
        break;
    case 4:
        report_gains(f, &g);
        break;
    case 5:
        report_fit(f, &fit);
        break;
    case 6:
        report_fit_hint(f, &fit);
        break;
    default: {
        /* a = INT32_MIN is "not the left wheel" for the stall event, which is the longer of its two lines. */
        const drive_event_t ev = {.type = with_line[which - 7u], .a = INT32_MIN, .b = INT32_MIN, .c = INT32_MIN};
        (void) report_event(f, &ev);
        break;
    }
    }
}

static bool
untouched(const char *p, size_t n) {
    for (size_t i = 0; i < n; i++) {
        if (p[i] != '@') {
            return false;
        }
    }
    return true;
}

static void
test_small_buffer(void) {
    /*
     * Each line is first built with full room, then again into every buffer
     * size from zero up to its own length. A buffer that is too small must
     * hold the start of the same line, set the overflow flag and leave the
     * bytes on both sides of it alone. '@' is in none of the lines.
     */
    for (unsigned which = 0; which < EMITTERS; which++) {
        char full[LINE_CAP];
        fmt_t ref;

        fmt_init(&ref, full, (uint16_t) LINE_CAP);
        emit(which, &ref);
        CHECK(ref.len >= 6u); /* the shortest line is "# done" */
        CHECK_EQ(ref.overflow, 0);

        for (uint16_t cap = 0; cap <= ref.len; cap++) {
            char area[GUARD + LINE_CAP + GUARD];
            fmt_t f;

            memset(area, '@', sizeof area);
            fmt_init(&f, area + GUARD, cap);
            emit(which, &f);

            CHECK_EQ(f.len, cap);
            CHECK_EQ(f.overflow, (cap < ref.len) ? 1 : 0);
            CHECK(memcmp(area + GUARD, full, cap) == 0);
            CHECK(untouched(area, GUARD) && untouched(area + GUARD + cap, sizeof area - GUARD - cap));
        }
    }

    /* An event without a line must not report an overflow on a full buffer. */
    char none[1];
    fmt_t f;
    const drive_event_t ev = {.type = DRIVE_EV_SWEEP_DONE, .a = 0, .b = 0, .c = 0};
    fmt_init(&f, none, 0);
    CHECK(!report_event(&f, &ev));
    CHECK_EQ(f.overflow, 0);
}

int
main(void) {
    test_config();
    test_telemetry_text();
    test_telemetry_extremes();
    test_timing();
    test_encoders();
    test_gains();
    test_sensor_and_link_lines();
    test_events_with_a_line();
    test_events_without_a_line();
    test_fit();
    test_fit_hint();
    test_fit_lines_after_a_sweep();
    test_small_buffer();
    return test_result("test_report");
}
