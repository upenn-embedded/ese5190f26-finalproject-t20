/*
 * test_main.c - tests for src/main.c: the start-up order, the main loop and
 * the 10 ms control tick.
 *
 * main.c is included into this file directly, which gives the tests access
 * to its static control_tick() and lets them run the real main() under
 * another name. Everything main.c calls is replaced by the stand-ins below,
 * which only record that they were called. main() never returns on the
 * robot, so the stand-in for tick_take() jumps back to the test once its
 * script of answers runs out.
 *
 * The handler for unexpected interrupts cannot be run here, because it ends
 * in a software reset and an endless loop.
 */
#include <setjmp.h>
#include <string.h>

#define main firmware_main
#include "../src/main.c"
#undef main

#include "test.h"

/* ---- Stand-ins that record what main.c does ------------------------------------------ */

#define MAX_CALLS 200

static const char *calls[MAX_CALLS]; /* names of the functions called, in order */
static uint8_t call_sreg[MAX_CALLS]; /* the interrupt bit at the time of each call */
static int call_count;

static void
note(const char *name) {
    if (call_count < MAX_CALLS) {
        calls[call_count] = name;
        call_sreg[call_count] = SREG & FAKE_SREG_I;
        call_count++;
    }
}

/* Position of a call in the record, or -1. */
static int
call_index(const char *name) {
    for (int i = 0; i < call_count; i++) {
        if (strcmp(calls[i], name) == 0) {
            return i;
        }
    }
    return -1;
}

static int
times_called(const char *name) {
    int n = 0;
    for (int i = 0; i < call_count; i++) {
        n += strcmp(calls[i], name) == 0;
    }
    return n;
}

volatile uint8_t motor_lock_flag;

static drive_status_t status;
static uint32_t now_us;      /* what tick_us() returns next */
static uint32_t us_per_read; /* how far the clock moves on each tick_us() call */
static button_event_t button_answer;
static const char *said;
static uint32_t tick_ms_arg;
static uint16_t tick_period_arg;
static uint8_t banner_flags;
static bool imu_stationary_arg;

static uint8_t take_script[16]; /* what tick_take() answers, one entry per call */
static int take_len, take_pos;
static jmp_buf out_of_main;

void
clock_init(void) {
    note("clock_init");
}
void
motor_init(void) {
    note("motor_init");
}
void
encoder_init(void) {
    note("encoder_init");
}
void
button_init(void) {
    note("button_init");
}
void
uart_init(void) {
    note("uart_init");
}
void
bridge_uart_init(void) {
    note("bridge_uart_init");
}
void
adc_init(void) {
    note("adc_init");
}
void
imu_init(void) {
    note("imu_init");
}
void
tick_init(void) {
    note("tick_init");
}
void
drive_init(void) {
    note("drive_init");
}
void
motor_enable(void) {
    note("motor_enable");
}
void
motor_lock(void) {
    note("motor_lock");
}
void
drive_task(void) {
    note("drive_task");
}
void
commands_poll(void) {
    note("commands_poll");
}
void
commands_poll_bridge(void) {
    note("commands_poll_bridge");
}

void
commands_init(looptime_t *loop_timing) {
    note("commands_init");
    CHECK(loop_timing == &timing); /* the "t" command must report the statistics main.c keeps */
}

void
commands_banner(uint8_t reset_flags) {
    note("commands_banner");
    banner_flags = reset_flags;
}

void
commands_say(const char *text) {
    note("commands_say");
    said = text;
}

void
commands_after_tick(uint32_t start_ms, uint16_t period_us) {
    note("commands_after_tick");
    tick_ms_arg = start_ms;
    tick_period_arg = period_us;
}

const drive_status_t *
drive_status(void) {
    return &status;
}

button_event_t
button_task(void) {
    note("button_task");
    return button_answer;
}

void
imu_task(uint32_t ms, bool stationary) {
    (void) ms;
    note("imu_task");
    imu_stationary_arg = stationary;
}

uint8_t
tick_take(void) {
    if (take_pos >= take_len) {
        longjmp(out_of_main, 1);
    }
    return take_script[take_pos++];
}

uint32_t
tick_us(void) {
    uint32_t t = now_us;
    now_us += us_per_read;
    return t;
}

uint32_t
tick_ms(void) {
    return now_us / 1000u;
}

/* ---- Helpers --------------------------------------------------------------------------- */

static void
bench_reset(void) {
    fake_avr_reset();
    call_count = 0;
    memset(&status, 0, sizeof status);
    now_us = 5000000;
    us_per_read = 0;
    button_answer = BUTTON_NONE;
    said = NULL;
    tick_period_arg = 0xffff;
    motor_lock_flag = 0;
    take_len = take_pos = 0;
    /* main.c's own state, as it is after start-up. */
    looptime_reset(&timing);
    have_last_start = false;
    heartbeat = 0;
}

/* One control tick that starts `since_last_us` after the previous one started. */
static void
tick_after(uint32_t since_last_us, uint8_t pending) {
    now_us += since_last_us;
    uint32_t start = now_us;
    control_tick(pending);
    now_us = start; /* the next gap is measured from this start, whatever the tick itself read */
}

/* ---- Tests ------------------------------------------------------------------------------ */

static void
test_start_up_order(void) {
    bench_reset();
    SREG = 0; /* the chip starts with interrupts off */
    RSTCTRL.RSTFR = 0x12;
    timing.min_us = 0; /* stale values, as if the statistics had never been set up */
    timing.count = 99;
    if (setjmp(out_of_main) == 0) {
        (void) firmware_main();
    }

    /* The clock comes first, because every baud rate and timer period depends on it. */
    CHECK_EQ(call_index("clock_init"), 0);

    /*
     * The motor pins are put in their safe state before anything else can
     * touch the motors, and the ADC (which locks the motors until the cliff
     * sensors are read) is set up before the timer that starts its scans.
     */
    CHECK(call_index("motor_init") < call_index("adc_init"));
    CHECK(call_index("adc_init") < call_index("tick_init"));

    /* No interrupt may run before every driver is set up. */
    static const char *const before_interrupts[] = {"clock_init", "motor_init", "encoder_init", "button_init", "uart_init", "bridge_uart_init", "adc_init", "imu_init", "tick_init", "commands_init"};
    for (size_t i = 0; i < sizeof before_interrupts / sizeof before_interrupts[0]; i++) {
        int at = call_index(before_interrupts[i]);
        CHECK(at >= 0);
        CHECK(at >= 0 && call_sreg[at] == 0);
        CHECK_EQ(times_called(before_interrupts[i]), 1);
    }

    /* Interrupts are on from here: the first encoder latch and the banner both need them. */
    CHECK_EQ(call_sreg[call_index("drive_init")], FAKE_SREG_I);
    CHECK(call_index("commands_init") < call_index("drive_init"));

    /* The driver leaves standby only after the lock is in place, and before the loop starts. */
    CHECK(call_index("adc_init") < call_index("motor_enable"));
    CHECK(call_index("drive_init") < call_index("motor_enable"));
    CHECK(call_index("motor_enable") < call_index("commands_banner"));

    /* The loop statistics start empty. An empty window has its minimum parked at the top. */
    CHECK_EQ(timing.count, 0);
    CHECK_EQ(timing.min_us, UINT16_MAX);

    /* The reason for the last reset is shown once and then cleared by writing it back. */
    CHECK_EQ(banner_flags, 0x12);
    CHECK_EQ(RSTCTRL.RSTFR, 0x12);

    /* LED off (it is active low) and both pins outputs. */
    CHECK_EQ(LED0_PORT.OUTSET, LED0_bm);
    CHECK_EQ(LED0_PORT.DIRSET, LED0_bm);
    CHECK_EQ(TIMING_PORT.OUTCLR, TIMING_bm);
    CHECK_EQ(TIMING_PORT.DIRSET, TIMING_bm);
}

static void
test_main_loop(void) {
    /* Four passes of the loop. Only the third has a control tick waiting. */
    bench_reset();
    take_script[0] = 0;
    take_script[1] = 0;
    take_script[2] = 1;
    take_script[3] = 0;
    take_len = 4;
    if (setjmp(out_of_main) == 0) {
        (void) firmware_main();
    }
    CHECK_EQ(times_called("drive_task"), 1);
    CHECK_EQ(times_called("commands_after_tick"), 1);
    /* Serial input, the bridge and the IMU get one turn on every pass, tick or no tick. */
    CHECK_EQ(times_called("commands_poll"), 4);
    CHECK_EQ(times_called("commands_poll_bridge"), 4);
    CHECK_EQ(times_called("imu_task"), 4);
    /* A waiting tick is served before anything else in that pass. */
    CHECK(call_index("drive_task") < call_index("commands_after_tick"));

    /* The gyro may only calibrate while the robot is idle and both wheels read zero speed. */
    CHECK(imu_stationary_arg);
    static const struct {
        uint8_t mode;
        int16_t left, right;
    } moving[] = {{DRIVE_SPEED, 0, 0}, {DRIVE_IDLE, 3, 0}, {DRIVE_IDLE, 0, -3}};
    for (size_t i = 0; i < sizeof moving / sizeof moving[0]; i++) {
        bench_reset();
        take_script[0] = 0;
        take_len = 1;
        if (setjmp(out_of_main) == 0) {
            /* main() calls drive_init(), which is a stand-in here, so the status set below survives. */
            status.mode = moving[i].mode;
            status.spd_l_x10 = moving[i].left;
            status.spd_r_x10 = moving[i].right;
            (void) firmware_main();
        }
        CHECK_EQ(times_called("imu_task"), 1);
        CHECK(!imu_stationary_arg);
    }
}

static void
test_control_tick_order_and_timing_pin(void) {
    bench_reset();
    control_tick(1);

    /* One edge on PE3 per tick, at the very start. This is what the logic analyzer measures for SRS-01. */
    CHECK_EQ(TIMING_PORT.OUTTGL, TIMING_bm);

    /* Motion first, then the button, then the printing. */
    CHECK_EQ(call_index("drive_task"), 0);
    CHECK(call_index("drive_task") < call_index("button_task"));
    CHECK(call_index("button_task") < call_index("commands_after_tick"));
    CHECK_EQ(times_called("motor_lock"), 0);
    CHECK_EQ(times_called("commands_say"), 0);
}

static void
test_period_measurement(void) {
    bench_reset();
    us_per_read = 180; /* the tick takes 180 us from its first clock read to its last */

    /* The first tick has nothing to measure against. */
    tick_after(0, 1);
    CHECK_EQ(tick_period_arg, 0);
    CHECK_EQ(timing.count, 0);
    CHECK_EQ(tick_ms_arg, 5000);

    tick_after(10000, 1);
    CHECK_EQ(tick_period_arg, 10000);
    tick_after(9990, 1);
    CHECK_EQ(tick_period_arg, 9990);
    tick_after(10020, 1);
    CHECK_EQ(timing.count, 3);
    CHECK_EQ(timing.min_us, 9990);
    CHECK_EQ(timing.max_us, 10020);
    CHECK_EQ(timing.out_of_band, 0);
    CHECK_EQ(timing.overruns, 0);
    CHECK_EQ(timing.exec_max_us, 180);

    /* A tick 12 ms after the last one is outside the SRS-01 band and is counted. */
    tick_after(12000, 1);
    CHECK_EQ(timing.out_of_band, 1);
    CHECK_EQ(tick_period_arg, 12000);

    /* The microsecond clock wrapping does not disturb the measurement. */
    bench_reset();
    now_us = UINT32_MAX - 4000u;
    tick_after(0, 1);
    tick_after(10000, 1); /* the clock is now 5999 past the wrap */
    CHECK_EQ(tick_period_arg, 10000);
    CHECK_EQ(timing.out_of_band, 0);
}

static void
test_missed_ticks(void) {
    /*
     * The speed estimate assumes one encoder sample every 10 ms. If the
     * loop was late and ticks were skipped while the robot is moving, the
     * estimate is wrong, so the motors are locked before the speed loop runs.
     */
    bench_reset();
    status.mode = DRIVE_SPEED;
    control_tick(3);
    CHECK_EQ(times_called("motor_lock"), 1);
    CHECK(call_index("motor_lock") < call_index("drive_task"));
    CHECK_EQ(timing.overruns, 1);

    /* An idle robot has nothing to protect: the overrun is counted and that is all. */
    bench_reset();
    status.mode = DRIVE_IDLE;
    control_tick(2);
    CHECK_EQ(times_called("motor_lock"), 0);
    CHECK_EQ(timing.overruns, 1);

    /* One pending tick is the normal case in every mode. */
    bench_reset();
    status.mode = DRIVE_RUN;
    control_tick(1);
    CHECK_EQ(times_called("motor_lock"), 0);
    CHECK_EQ(timing.overruns, 0);
}

static void
test_stop_button_is_reported(void) {
    bench_reset();
    button_answer = BUTTON_STOPPED;
    control_tick(1);
    CHECK(said != NULL && strcmp(said, "# STOP button") == 0);

    bench_reset();
    control_tick(1);
    CHECK(said == NULL);
}

static void
test_heartbeat(void) {
    /* LED0 changes every 50 ticks, which is once a second for a full blink. */
    int toggles = 0;
    int first = 0;

    bench_reset();
    for (int n = 1; n <= 150; n++) {
        LED0_PORT.OUTTGL = 0;
        control_tick(1);
        /* PB3 is the LED. The timing pin is on another port, so this register only shows the LED. */
        if (LED0_PORT.OUTTGL == LED0_bm) {
            toggles++;
            if (first == 0) {
                first = n;
            }
        }
    }
    CHECK_EQ(first, 50);
    CHECK_EQ(toggles, 3);
}

int
main(void) {
    test_start_up_order();
    test_main_loop();
    test_control_tick_order_and_timing_pin();
    test_period_measurement();
    test_missed_ticks();
    test_stop_button_is_reported();
    test_heartbeat();
    return test_result("test_main");
}
