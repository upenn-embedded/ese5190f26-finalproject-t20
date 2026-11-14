/*
 * test_commands.c - tests for src/commands.c, the serial command interface.
 *
 * The real commands.c, the real parsers in src/comms and the real drive code
 * in src/control are linked together. The motors and encoders come from the
 * motor model in motor_model.h, so a command really starts the wheels of the
 * model. Everything else commands.c calls is replaced by the small stand-ins
 * below: both UARTs (they capture what is sent and feed what is "received"),
 * the ADC, the IMU and the millisecond clock.
 *
 * The last test is a fuzzer. It feeds a long stream of random and half valid
 * input and checks after every byte that the safety rules still hold.
 *
 * The file is built twice, the second time with -DCLIFF_BLOCK_TEST, which is
 * how the SRS-07 test firmware is built.
 */
#include <avr/io.h>

#include <stdio.h>
#include <stdlib.h>

#include "motor_model.h"

#include "adc.h"
#include "bridge_uart.h"
#include "commands.h"
#include "imu.h"
#include "packet.h"
#include "pins.h"
#include "test.h"
#include "tick.h"
#include "uart.h"

/* ---- Stand-ins for the hardware drivers ------------------------------------------ */

static char debug_out[1 << 16]; /* everything sent on the debug UART since the last out_clear() */
static size_t debug_len;
static char bridge_out[1 << 12];
static size_t bridge_len;
static int longest_line;    /* longest single uart_write(), newline included */
static int bad_writes;      /* writes that did not end in exactly one newline */
static int blocking_writes; /* calls of uart_write_blocking() */
static uint8_t tx_space;    /* what uart_tx_free() reports */
static uint16_t tx_dropped;

static uint8_t rx_queue[1 << 12];
static size_t rx_head, rx_tail;
static bool rx_lost; /* the next uart_read() reports lost input */
static uint8_t bridge_queue[1 << 10];
static size_t bridge_head, bridge_tail;
static bool bridge_lost; /* the next bridge_uart_read() reports lost input */

static bool cliffs_safe;
static int latch_clears;
static int threshold_calls;
static uint8_t threshold_sensor;
static uint16_t threshold_trip, threshold_clear;
static int calibrations;
static imu_status_t imu;
static uint32_t now_ms;
static looptime_t timing;

static void
capture(char *out, size_t *len, size_t cap, const char *data, size_t n) {
    if (*len + n < cap) {
        memcpy(out + *len, data, n);
        *len += n;
        out[*len] = '\0';
    }
}

bool
uart_write(const char *data, uint8_t len) {
    if (len > tx_space) {
        tx_dropped++;
        return false;
    }
    if (len > longest_line) {
        longest_line = len;
    }
    /* One line per call: the newline is the last byte and the only one. */
    if (len == 0 || data[len - 1] != '\n' || memchr(data, '\n', (size_t) len - 1u) != NULL) {
        bad_writes++;
    }
    capture(debug_out, &debug_len, sizeof debug_out, data, len);
    return true;
}

void
uart_write_blocking(const char *s) {
    blocking_writes++;
    capture(debug_out, &debug_len, sizeof debug_out, s, strlen(s));
}

uint8_t
uart_tx_free(void) {
    return tx_space;
}

int16_t
uart_read(void) {
    if (rx_lost) {
        rx_lost = false;
        return -2;
    }
    return (rx_tail == rx_head) ? -1 : rx_queue[rx_tail++];
}

uint16_t
uart_tx_dropped(void) {
    return tx_dropped;
}

uint16_t
uart_rx_overruns(void) {
    return 3;
}

bool
bridge_uart_write(const char *data, uint8_t length) {
    capture(bridge_out, &bridge_len, sizeof bridge_out, data, length);
    return true;
}

int16_t
bridge_uart_read(void) {
    if (bridge_lost) {
        bridge_lost = false;
        return -2;
    }
    return (bridge_tail == bridge_head) ? -1 : bridge_queue[bridge_tail++];
}

uint16_t
bridge_uart_rx_errors(void) {
    return 5;
}

uint16_t
bridge_uart_tx_dropped(void) {
    return 7;
}

void
adc_snapshot(adc_snapshot_t *out) {
    memset(out, 0, sizeof *out);
    for (uint8_t i = 0; i < ADC_SENSOR_CHANNELS; i++) {
        out->raw[i] = (uint16_t) (100u + i);
    }
    for (uint8_t i = 0; i < 4u; i++) {
        out->trip[i] = 3000;
        out->clear[i] = 2800;
    }
    out->valid_mask = 0x0f;
    out->frames = 42;
}

bool
adc_can_clear(void) {
    return cliffs_safe;
}

void
adc_clear_latch(void) {
    latch_clears++;
}

bool
adc_set_threshold(uint8_t sensor, uint16_t trip, uint16_t clear) {
    threshold_calls++;
    threshold_sensor = sensor;
    threshold_trip = trip;
    threshold_clear = clear;
    return clear < trip && trip <= 4095u;
}

const imu_status_t *
imu_status(void) {
    return &imu;
}

void
imu_start_calibration(uint32_t ms) {
    (void) ms;
    calibrations++;
}

uint32_t
tick_ms(void) {
    return now_ms;
}

/* ---- Bench helpers ------------------------------------------------------------------ */

static void
out_clear(void) {
    debug_len = 0;
    bridge_len = 0;
    debug_out[0] = '\0';
    bridge_out[0] = '\0';
}

/* A fresh robot at rest: unlocked, cliff sensors safe, SW0 released, nothing queued. */
static void
bench_reset(void) {
    fake_avr_reset();
    PORTB.IN = SW0_bm; /* the pin reads high while the button is not pressed */
    sim_reset(1.4, 0.05, 120, 1.0);
    rx_head = rx_tail = 0;
    bridge_head = bridge_tail = 0;
    rx_lost = false;
    bridge_lost = false;
    tx_space = 255;
    tx_dropped = 0;
    longest_line = 0;
    bad_writes = 0;
    blocking_writes = 0;
    cliffs_safe = true;
    latch_clears = 0;
    threshold_calls = 0;
    calibrations = 0;
    memset(&imu, 0, sizeof imu);
    now_ms = 1000;
    looptime_reset(&timing);
    commands_init(&timing);
    out_clear();
}

static void
poll_all(void) {
    /* One byte is handled per poll, plus a few extra polls for the help text and timeouts. */
    while (rx_tail != rx_head) {
        commands_poll();
    }
    commands_poll();
}

/* Type one line on the debug UART and let the firmware handle it. */
static void
type(const char *line) {
    size_t n = strlen(line);
    if (rx_tail == rx_head) {
        rx_head = rx_tail = 0; /* everything was read, so start again at the front */
    }
    memcpy(rx_queue + rx_head, line, n);
    rx_head += n;
    poll_all();
}

static void
ticks(int n) {
    for (int i = 0; i < n; i++) {
        sim_tick();
        now_ms += CONTROL_MS;
        commands_after_tick(now_ms, 10000);
    }
}

static bool
said(const char *text) {
    return strstr(debug_out, text) != NULL;
}

static int
count_lines_starting(const char *out, const char *prefix) {
    int n = 0;
    size_t len = strlen(prefix);
    for (const char *p = out; p != NULL && *p != '\0'; p = strchr(p, '\n'), p = p ? p + 1 : NULL) {
        if (strncmp(p, prefix, len) == 0) {
            n++;
        }
    }
    return n;
}

static bool
moving(void) {
    return drive_status()->mode != DRIVE_IDLE;
}

static bool
braked(void) {
    return !moving() && wl.duty == 0 && wr.duty == 0;
}

static void
packet_text(char *out, size_t cap, uint16_t seq, uint16_t x, uint16_t y, uint16_t tx, uint16_t ty, bool corrupt) {
    char body[64];
    (void) snprintf(body, sizeof body, "TASK,1,%u,%u,%u,%u,%u", (unsigned) seq, (unsigned) x, (unsigned) y, (unsigned) tx, (unsigned) ty);
    unsigned crc = packet_crc16(body, (uint8_t) strlen(body)) ^ (corrupt ? 1u : 0u);
    (void) snprintf(out, cap, "@%s*%04X\n", body, crc);
}

/* ---- Tests ---------------------------------------------------------------------------- */

static void
test_banner(void) {
    bench_reset();
    MVIO.STATUS = MVIO_VDDIO2S_bm;
    commands_banner(1);
    CHECK(said("# DeskDozer ready, motors locked."));
    CHECK(said("# reset flags 1\n"));
    CHECK(said("\nC,38148,2800,1200,100\n")); /* nm per count, counts per turn, full duty, loop rate */
    CHECK(!said("WARNING"));

    /* PORTC without its supply cannot drive the motor pins, and the banner must say so. */
    bench_reset();
    MVIO.STATUS = 0;
    commands_banner(32);
    CHECK(said("# reset flags 32\n"));
    CHECK(said("# WARNING: VDDIO2 is low"));
}

static void
test_lock_blocks_motion(void) {
    static const char *const motion[] = {"d 300 300\n", "v 60 60\n", "s 60\n", "r 500\n", "w\n"};

    for (size_t i = 0; i < sizeof motion / sizeof motion[0]; i++) {
        bench_reset();
        motor_lock();
        type(motion[i]);
        ticks(3);
        CHECK(braked());
        CHECK(said("# err: motors locked (a to inspect, c to unlock)\n"));
        CHECK_EQ(motor_set_calls, 0); /* the control loop never touched the motors */
    }
}

static void
test_unlock_rules(void) {
    /* Refused while a cliff sensor is unsafe. */
    bench_reset();
    motor_lock();
    cliffs_safe = false;
    type("c\n");
    CHECK(motor_locked());
    CHECK(said("# locked: release SW0"));
    CHECK_EQ(latch_clears, 0);

    /* Refused while SW0 is held, even with safe sensors. */
    bench_reset();
    motor_lock();
    PORTB.IN = 0;
    type("c\n");
    CHECK(motor_locked());
    CHECK_EQ(latch_clears, 0);

    /* Granted when both are fine, and it never starts motion by itself. */
    bench_reset();
    motor_lock();
    type("c\n");
    CHECK(!motor_locked());
    CHECK(said("# unlocked"));
    CHECK_EQ(latch_clears, 1);
    ticks(5);
    CHECK(braked());

    /* The interrupt bit of SREG comes back the way it was, set or clear. */
    bench_reset();
    motor_lock();
    type("c\n");
    CHECK_EQ(SREG & FAKE_SREG_I, FAKE_SREG_I);
    bench_reset();
    motor_lock();
    SREG = 0;
    type("c\n");
    CHECK_EQ(SREG & FAKE_SREG_I, 0);

    /* Unlocking also cancels whatever was running, so nothing resumes afterward. */
    bench_reset();
    type("d 500 500 5000\n");
    ticks(10);
    CHECK(moving());
    type("c\n");
    CHECK(braked());
}

#ifndef CLIFF_BLOCK_TEST

static void
test_motion_commands_start_the_right_mode(void) {
    static const struct {
        const char *line;
        drive_mode_t mode;
    } cases[] = {
        {"d 300 -300 500\n", DRIVE_DUTY}, {"v 60 60\n", DRIVE_SPEED}, {"v -60 60 100\n", DRIVE_SPEED}, {"s 60\n", DRIVE_STEP},     {"s -100 1000\n", DRIVE_STEP}, {"r 500\n", DRIVE_RUN},
        {"r -200 60\n", DRIVE_RUN},       {"w\n", DRIVE_SWEEP},       {"w 500\n", DRIVE_SWEEP},        {"V 60 60\n", DRIVE_SPEED}, /* Caps Lock */
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        bench_reset();
        type(cases[i].line);
        CHECK_EQ(drive_status()->mode, cases[i].mode);
        CHECK(!said("# err"));
    }

    /*
     * Without a time, "d" and "v" drive for 3 seconds, whatever time the
     * command before them was given: 300 full control intervals, and the
     * brake comes on the tick after that.
     */
    bench_reset();
    type("d 300 300 30000\n");
    ticks(5);
    type("d 300 300\n");
    ticks(300);
    CHECK(moving() && wl.duty == 360);
    ticks(1);
    CHECK(braked());
    bench_reset();
    type("v 60 60 30000\n");
    ticks(5);
    type("v 60 60\n");
    ticks(300);
    CHECK(moving() && wl.duty > 0);
    ticks(1);
    CHECK(braked());
    /* A step test without a time holds for 2.5 s: 20 rest ticks, 250 at speed, 30 after. */
    bench_reset();
    type("s 60 30000\n");
    ticks(5);
    type("s 60\n");
    ticks(299);
    CHECK(moving());
    ticks(1);
    CHECK(braked());

    /* "d 500 -250" is 50 % forward on the left and 25 % reverse on the right: 600 and -300 of 1200. */
    bench_reset();
    type("d 500 -250\n");
    ticks(1);
    CHECK_EQ(wl.duty, 600);
    CHECK_EQ(wr.duty, -300);
}

static void
test_bad_arguments_are_refused(void) {
    static const char *const bad[] = {
        "d\n",
        "d 300\n",
        "d 1001 0\n",
        "d 0 -1001\n",
        "d 1 1 0\n",
        "d 1 1 30001\n",
        "d 1 1 1 1\n",
        "d 40000 0\n",
        "v 60\n",
        "v 301 0\n",
        "v 0 -301\n",
        "v 60 60 -5\n",
        "s\n",
        "s 0\n",
        "s 60 0\n",
        "s 60 1 1\n",
        "r\n",
        "r 0\n",
        "r 2001\n",
        "r 500 0\n",
        "r 500 -60\n",
        "r 1 2 3\n",
        "w 9\n",
        "w 1001\n",
        "w 1 2\n",
        "g 1 2 3\n",
        "g -1 2 3 4\n",
        "g 1 2 3 40000\n",
        "l\n",
        "l 2\n",
        "y 5\n",
        "k 4 3000 2800\n",
        "k 0 3000\n",
        "k -1 3000 2800\n",
        "t 1\n",
        "e 1\n",
        "i 0\n",
        "z 9\n",
        "c 1\n",
        "a 1\n",
        "b 1\n",
        "o 1\n",
        "? 1\n",
        "q\n",
        "stop\n",
        "v 60 6o\n",
        "v 99999999999 1\n",
    };

    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        bench_reset();
        type(bad[i]);
        ticks(2);
        if (!said("# err (? for help)\n") || !braked()) {
            printf("  not refused: %s", bad[i]);
        }
        CHECK(said("# err (? for help)\n"));
        CHECK(braked());
    }
}

static void
test_every_way_of_stopping(void) {
    /* The first four are stop commands. The rest are lines the firmware cannot run, which must stop too. */
    static const char *const stops[] = {"x\n", "\n", "X\n", "x 1 2\n", "xx\n", "v 10x\n", "q\n", "g 1 2 3 4\n", "k 0 3000 2800\n", "b\n", "r 99999\n"};

    for (size_t i = 0; i < sizeof stops / sizeof stops[0]; i++) {
        bench_reset();
        type("v 100 100 20000\n");
        ticks(40);
        CHECK(moving() && wl.duty > 0 && wr.duty > 0);
        out_clear();
        type(stops[i]);
        CHECK(braked()); /* at once, without waiting for the next control tick */
        ticks(20);
        CHECK(braked());
        CHECK_EQ(said("# err: not understood, stopped"), i >= 4);
        CHECK_EQ(said("# err"), i >= 4); /* a real stop command is not answered with an error */
    }
}

static void
test_gains(void) {
    bench_reset();
    type("g\n");
    CHECK(said("G,366,4571,0,0\n")); /* the defaults in config.h */
    out_clear();
    type("g 400 5000 10 20\n");
    CHECK(said("G,400,5000,10,20\n"));
    CHECK_EQ(drive_gains()->kp_q8, 400);
    CHECK_EQ(drive_gains()->ki_q8, 5000);
    CHECK_EQ(drive_gains()->kff_q8, 10);
    CHECK_EQ(drive_gains()->ff_offset, 20);

    /* A refused change leaves every gain as it was. */
    type("g 1 2 3 -4\n");
    CHECK_EQ(drive_gains()->kp_q8, 400);
    CHECK_EQ(drive_gains()->ff_offset, 20);
}

static void
test_encoder_report_and_zero(void) {
    bench_reset();
    type("d 500 500 1000\n");
    ticks(120);
    CHECK(braked());
    out_clear();
    type("e\n");
    int32_t left = 0, right = 0;
    CHECK(sscanf(debug_out, "E,%d,%d,", &left, &right) == 2);
    CHECK(left > 1000 && right > 1000);
    CHECK_EQ(left, drive_status()->pos_l);

    out_clear();
    type("z\ne\n");
    CHECK(said("E,0,0,0.0,0.0,0\n"));
}

static void
test_telemetry_switches(void) {
    bench_reset();
    ticks(5);
    CHECK_EQ(debug_len, 0); /* silent by default */

    type("l 1\n");
    ticks(5);
    CHECK_EQ(count_lines_starting(debug_out, "D,"), 5);

    /* The gyro log replaces the drive log, and the other way round. */
    out_clear();
    type("y 1\n");
    ticks(5);
    CHECK_EQ(count_lines_starting(debug_out, "I,"), 5);
    CHECK_EQ(count_lines_starting(debug_out, "D,"), 0);
    out_clear();
    type("l 1\n");
    ticks(5);
    CHECK_EQ(count_lines_starting(debug_out, "D,"), 5);
    CHECK_EQ(count_lines_starting(debug_out, "I,"), 0);
    out_clear();
    type("l 0\n");
    ticks(5);
    CHECK_EQ(debug_len, 0);

    /*
     * A step test logs itself: 20 rest ticks, 50 at speed for 500 ms, 30
     * after. The very last tick ends the test and prints "step done" in
     * place of a telemetry line, which leaves 99.
     */
    bench_reset();
    type("s 60 500\n");
    ticks(120);
    CHECK_EQ(count_lines_starting(debug_out, "D,"), 99);
    CHECK_EQ(count_lines_starting(debug_out, "# step done: 60.0 mm/s"), 1);
}

static void
test_sweep_suggests_gains(void) {
    bench_reset();
    type("w\n");
    ticks(700);
    CHECK(braked());
    CHECK_EQ(count_lines_starting(debug_out, "W,"), 10);
    CHECK_EQ(count_lines_starting(debug_out, "F,"), 1);
    /* The line the capture tool waits for, last of all. */
    const char *hint = strstr(debug_out, "# sweep: suggested gains, apply with: g ");
    CHECK(hint != NULL && strstr(debug_out, "F,") < hint);
    int kp = 0, ki = 0;
    CHECK(hint != NULL && sscanf(hint, "# sweep: suggested gains, apply with: g %d %d 0 0", &kp, &ki) == 2);
    /* The model has k = 1.4, so kp = 2 / 1.4 = 1.43, about 366 in Q8, and ki = kp / 0.08 s. */
    CHECK(kp > 340 && kp < 390);
    CHECK(abs(ki - kp * 25 / 2) <= 13);

    /* Wheels that never moved give no fit, and the message says where to look. */
    bench_reset();
    wl.stuck = wr.stuck = true;
    type("w\n");
    ticks(700);
    CHECK(said("# sweep: no usable data."));
    CHECK_EQ(count_lines_starting(debug_out, "F,"), 0);
}

static void
test_idle_only_commands(void) {
    bench_reset();
    type("b\n");
    CHECK_EQ(calibrations, 1);
    CHECK(said("# gyro calibration"));

    bench_reset();
    type("k 2 3500 3300\n");
    CHECK_EQ(threshold_calls, 1);
    CHECK_EQ(threshold_sensor, 2);
    CHECK_EQ(threshold_trip, 3500);
    CHECK_EQ(threshold_clear, 3300);
    CHECK(said("K,2,3000,2800\n"));
    CHECK(said("# thresholds changed: motors locked, c to unlock"));

    /* The driver's own refusal (clear above trip) is passed on as an error. */
    bench_reset();
    type("k 2 2800 3000\n");
    CHECK(said("# err (? for help)"));
}

#endif /* !CLIFF_BLOCK_TEST */

static void
test_error_when_idle_changes_nothing(void) {
    bench_reset();
    type("q\n");
    CHECK(said("# err (? for help)\n"));
    CHECK(!motor_locked());
    CHECK_EQ(motor_set_calls, 0);

    /* A line too long for the 48 byte buffer is thrown away whole, and the next line still works. */
    bench_reset();
    type("v 60 60 100000000000000000000000000000000000000000000000000\n");
    CHECK(said("# err"));
    CHECK(braked());
    out_clear();
    type("i\n");
    CHECK(said("C,"));
}

static void
test_lost_input_locks(void) {
    bench_reset();
    type("d 500 500 20000\n");
    ticks(30);
    CHECK(moving());
    type("v 10"); /* half a line, then the UART reports lost bytes */
    rx_lost = true;
    commands_poll();
    CHECK(motor_locked());
    CHECK(wl.duty == 0 && wr.duty == 0); /* braked at once */
    ticks(1);
    CHECK(braked()); /* and the drive gives up its command on the next control tick */
    CHECK(said("# LOCKED: motors stopped\n"));
    CHECK(said("NAK\n"));
    CHECK(said("# UART input lost: motors locked"));
    CHECK_EQ(bridge_len, 0);

    /* The half line is forgotten: what follows is read as a fresh line. */
    out_clear();
    type("i\n");
    CHECK(said("C,"));
    CHECK(!said("# err"));
}

static void
test_packets(void) {
    char frame[80];

    /* Nothing stored yet. */
    bench_reset();
    type("o\n");
    CHECK(said("# no object uploaded\n"));

    /* A valid packet on the debug UART: acknowledged there, stored, and shown by "o". */
    out_clear();
    packet_text(frame, sizeof frame, 7, 200, 300, 400, 500, false);
    type(frame);
    CHECK(said("ACK,7\n"));
    CHECK(said("O,7,200,300,400,500\n"));
    CHECK_EQ(bridge_len, 0);
    CHECK(braked()); /* receiving a packet never starts motion */

    /* A damaged packet: NAK, and the stored task stays. */
    out_clear();
    packet_text(frame, sizeof frame, 8, 1, 2, 3, 4, true);
    type(frame);
    CHECK(said("NAK\n"));
    CHECK(!said("ACK"));
    out_clear();
    type("o\n");
    CHECK(said("O,7,200,300,400,500\n"));

    /* Out of range coordinate with a correct checksum is still refused. */
    out_clear();
    packet_text(frame, sizeof frame, 9, 1017, 0, 0, 0, false);
    type(frame);
    CHECK(said("NAK\n"));

    /* The same from the bridge: the reply goes to the bridge and not to the laptop. */
    out_clear();
    packet_text(frame, sizeof frame, 21, 10, 20, 30, 40, false);
    memcpy(bridge_queue + bridge_head, frame, strlen(frame));
    bridge_head += strlen(frame);
    while (bridge_tail != bridge_head) {
        commands_poll_bridge();
    }
    CHECK(strcmp(bridge_out, "ACK,21\n") == 0);
    CHECK(!said("ACK"));
    CHECK(said("O,21,10,20,30,40\n")); /* the laptop is only told what is stored now */

    bridge_len = 0;
    packet_text(frame, sizeof frame, 22, 10, 20, 30, 40, true);
    memcpy(bridge_queue + bridge_head, frame, strlen(frame));
    bridge_head += strlen(frame);
    while (bridge_tail != bridge_head) {
        commands_poll_bridge();
    }
    bridge_out[bridge_len] = '\0';
    CHECK(strcmp(bridge_out, "NAK\n") == 0);

    /*
     * Lost bytes on the bridge: the app is told NAK so it sends again, the
     * laptop is not bothered, the stored task stays, and the motors are not
     * locked (only the debug UART carries motion commands).
     */
    out_clear();
    bridge_lost = true;
    commands_poll_bridge();
    bridge_out[bridge_len] = '\0';
    CHECK(strcmp(bridge_out, "NAK\n") == 0);
    CHECK_EQ(debug_len, 0);
    CHECK(!motor_locked());
    type("o\n");
    CHECK(said("O,21,10,20,30,40\n"));

    /* A packet abandoned halfway is rejected after 250 ms and does not block the console. */
    bench_reset();
    type("@TASK,1,5,");
    now_ms += PACKET_TIMEOUT_MS + 1u;
    commands_poll();
    CHECK(said("NAK\n"));
}

static void
test_help_does_not_block(void) {
    bench_reset();
    type("?\n");
    for (int i = 0; i < 40; i++) {
        commands_poll();
    }
    CHECK_EQ(blocking_writes, 0);
    CHECK_EQ(count_lines_starting(debug_out, "#"), 18);
    CHECK(said("#  x | empty line   stop (brake)\n"));
    CHECK(said("#  o                show the last uploaded object\n"));
    CHECK(longest_line <= 99);

    /* At most one line per pass of the main loop. */
    bench_reset();
    type("h\n");
    size_t before = debug_len;
    commands_poll();
    CHECK(count_lines_starting(debug_out + before, "#") <= 1);

    /* With no room in the transmit buffer it waits. Nothing is dropped and nothing is lost. */
    bench_reset();
    tx_space = 10;
    type("?\n");
    for (int i = 0; i < 40; i++) {
        commands_poll();
    }
    CHECK_EQ(debug_len, 0);
    CHECK_EQ(tx_dropped, 0);
    tx_space = 255;
    for (int i = 0; i < 40; i++) {
        commands_poll();
    }
    CHECK_EQ(count_lines_starting(debug_out, "#"), 18);
}

static void
test_timing_report(void) {
    bench_reset();
    (void) looptime_period(&timing, 9990);
    (void) looptime_period(&timing, 10010);
    looptime_exec(&timing, 250);
    type("t\n");
    CHECK(said("T,2,9990,10010,10000,0,0,250,0\n"));

    /* The command starts a new window. */
    out_clear();
    type("t\n");
    CHECK(said("T,0,0,0,0,0,0,0,0\n"));

    /* Dropped lines are counted per window, not since boot. */
    tx_space = 0;
    type("i\n"); /* two lines, both dropped */
    tx_space = 255;
    out_clear();
    type("t\n");
    CHECK(said(",2\n"));
    out_clear();
    type("t\n");
    CHECK(said(",0\n"));
}

static void
test_info_and_adc_reports(void) {
    bench_reset();
    type("i\n");
    CHECK(said("C,38148,2800,1200,100\nU,3,0,5,7\n"));
    out_clear();
    type("a\n");
    CHECK(said("A,100,101,102,103,104,15,0,0,0,42,0\n"));
    CHECK_EQ(count_lines_starting(debug_out, "K,"), 4);
}

/* Every well formed command is carried out without an error line, whatever else it prints. */
static void
test_valid_commands_give_no_error(void) {
    static const char *const fine[] = {
        "l 1\n",           "l 0\n",        "y 1\n", "y 0\n", "t\n", "e\n", "i\n", "z\n", "c\n", "a\n", "b\n", "o\n", "?\n", "h\n", "g\n", "g 0 0 0 0\n", "g 32767 32767 32767 32767\n",
        "k 0 3000 2800\n", "k 3 4095 0\n", "x\n",   "\n",    "T\n", "E\n"};

    for (size_t i = 0; i < sizeof fine / sizeof fine[0]; i++) {
        bench_reset();
        type(fine[i]);
        ticks(2);
        if (said("# err")) {
            printf("  refused: %s", fine[i]);
        }
        CHECK(!said("# err"));
    }

    /* Upper case works up to the last letter: "Z" zeroes the position like "z". */
    bench_reset();
    wl.pos = 100.0;
    ticks(2);
    CHECK(drive_status()->pos_l > 1000);
    type("Z\n");
    CHECK_EQ(drive_status()->pos_l, 0);
}

/* The help text waits for exactly the room a line needs: its characters plus the line end. */
static void
test_help_needs_room_for_the_whole_line(void) {
    const char *first = "# DeskDozer. Speeds in mm/s, times in ms, duty in 0.1 %.";
    uint8_t needed = (uint8_t) (strlen(first) + 1u);

    bench_reset();
    tx_space = (uint8_t) (needed - 1u);
    type("?\n");
    commands_poll();
    CHECK_EQ(debug_len, 0);
    tx_space = needed;
    commands_poll();
    CHECK(strncmp(debug_out, first, strlen(first)) == 0);
    CHECK_EQ(debug_len, needed);
    CHECK_EQ(tx_dropped, 0);
}

static void
bridge_feed(const char *text) {
    size_t n = strlen(text);
    if (bridge_tail == bridge_head) {
        bridge_head = bridge_tail = 0;
    }
    memcpy(bridge_queue + bridge_head, text, n);
    bridge_head += n;
    while (bridge_tail != bridge_head) {
        commands_poll_bridge();
    }
}

static void
test_bridge_partial_packets(void) {
    char frame[80];

    /* The app stops halfway through a packet. After 250 ms it is told NAK, on the bridge only. */
    bench_reset();
    bridge_feed("@TASK,1,5,10,");
    CHECK_EQ(bridge_len, 0);
    now_ms += PACKET_TIMEOUT_MS - 1u;
    commands_poll_bridge();
    CHECK_EQ(bridge_len, 0);
    now_ms += 2;
    commands_poll_bridge();
    CHECK(strcmp(bridge_out, "NAK\n") == 0);
    CHECK_EQ(debug_len, 0);

    /*
     * Bytes are lost in the middle of a good packet. The first half is
     * thrown away with the NAK, so the second half arriving afterward cannot
     * complete it, and nothing is stored.
     */
    bench_reset();
    packet_text(frame, sizeof frame, 31, 10, 20, 30, 40, false);
    char first_half[40];
    memcpy(first_half, frame, 12);
    first_half[12] = '\0';
    bridge_feed(first_half);
    bridge_lost = true;
    commands_poll_bridge();
    CHECK(strcmp(bridge_out, "NAK\n") == 0);
    out_clear();
    bridge_feed(frame + 12);
    CHECK(strstr(bridge_out, "ACK") == NULL);
    type("o\n");
    CHECK(said("# no object uploaded\n"));
}

/* Starting the command interface again forgets everything the old session had switched on or stored. */
static void
test_init_starts_fresh(void) {
    char frame[80];

    bench_reset();
    type("l 1\n");
    packet_text(frame, sizeof frame, 7, 1, 2, 3, 4, false);
    type(frame);
    bridge_feed("@TASK,1,5,"); /* half a packet on the bridge */
    tx_space = 0;
    tx_dropped = 0;
    type("?\n"); /* help is waiting for room */
    type("i\n"); /* two lines dropped in this timing window */
    tx_space = 255;

    commands_init(&timing);
    out_clear();
    ticks(3);
    for (int i = 0; i < 30; i++) {
        commands_poll();
    }
    CHECK_EQ(debug_len, 0); /* no telemetry, no help lines */
    type("o\n");
    CHECK(said("# no object uploaded\n"));
    out_clear();
    type("t\n");
    CHECK(said(",2\n")); /* the drop count of a new session starts from zero, so both earlier drops show */

    /* The rest of the old bridge packet is not glued onto the half that was forgotten. */
    out_clear();
    packet_text(frame, sizeof frame, 5, 10, 20, 30, 40, false);
    bridge_feed(strchr(frame, ',') + 5); /* everything after "@TASK,1,5," */
    CHECK(strstr(bridge_out, "ACK") == NULL);
}

#ifndef CLIFF_BLOCK_TEST
/* A second sweep fits only its own points. Leftovers from the first would change the result. */
static void
test_two_sweeps_in_a_row(void) {
    int k[2] = {0, 0}, deadband[2] = {0, 0}, used[2] = {0, 0};

    bench_reset();
    for (int n = 0; n < 2; n++) {
        out_clear();
        type("w\n");
        ticks(700);
        const char *f = strstr(debug_out, "F,");
        CHECK(f != NULL && sscanf(f, "F,%d,%d,%d", &k[n], &deadband[n], &used[n]) == 3);
    }
    /* Nine of the ten points are fast enough to use, both times. Sixteen would mean the first sweep was still in there. */
    CHECK_EQ(used[0], 9);
    CHECK_EQ(used[1], 9);
    /*
     * The same motor gives the same line up to encoder noise. One speed step
     * of the 100 ms average is 0.4 mm/s, which moves the fitted deadband by
     * a few duty counts from one sweep to the next.
     */
    CHECK(abs(k[0] - k[1]) <= 2);
    CHECK(abs(deadband[0] - deadband[1]) <= 8);
}
#endif

static void
test_one_byte_per_poll(void) {
    bench_reset();
    memcpy(rx_queue, "v 60 60\n", 8);
    rx_head = 8;
    for (size_t i = 1; i <= 8; i++) {
        commands_poll();
        CHECK_EQ(rx_tail, i); /* the control tick is checked between any two bytes */
    }
}

#ifdef CLIFF_BLOCK_TEST

/*
 * The SRS-07 test firmware freezes at the first nonzero duty, so the duty
 * must be one the operator chose. Only "d" may start motion in that build.
 */
static void
test_only_duty_moves_in_the_cliff_block_build(void) {
    static const char *const refused[] = {"v 60 60\n", "s 60\n", "r 500\n", "w\n"};

    for (size_t i = 0; i < sizeof refused / sizeof refused[0]; i++) {
        bench_reset();
        type(refused[i]);
        ticks(3);
        CHECK(braked());
        CHECK(said("# err"));
    }
    bench_reset();
    type("d 700 700 500\n");
    ticks(1);
    CHECK_EQ(wl.duty, 840);
    CHECK_EQ(wr.duty, 840);
}

#endif

/* ---- Fuzzer ----------------------------------------------------------------------------- */

static uint32_t fuzz_state;

static uint32_t
fuzz_next(void) {
    fuzz_state = fuzz_state * 1664525u + 1013904223u;
    return fuzz_state >> 8;
}

static uint32_t
fuzz_below(uint32_t n) {
    return fuzz_next() % n;
}

/* Something that looks like a number, often at an awkward boundary. */
static void
fuzz_number(char *out, size_t cap) {
    static const char *const edges[] = {"0",         "1",          "-1",         "60",    "100",   "300",   "301",    "1000",  "1001",
                                        "-1000",     "2000",       "30000",      "30001", "32767", "32768", "-32768", "65535", "65536",
                                        "999999999", "-999999999", "1000000000", "+5",    "--5",   "5-",    "1.5",    "0x10",  "99999999999999999999"};
    if (fuzz_below(3) == 0) {
        (void) snprintf(out, cap, "%d", (int) fuzz_below(4001) - 2000);
    } else {
        (void) snprintf(out, cap, "%s", edges[fuzz_below(sizeof edges / sizeof edges[0])]);
    }
}

/* Build one chunk of input: a command, a packet, or noise. Returns true if it holds a valid packet. */
static bool
fuzz_chunk(char *out, size_t cap) {
    static const char letters[] = "xdvsrwgltezicakbyo?hXDVSRW@#q \t,";
    static const char *const endings[] = {"\n", "\n", "\n", "\r\n", "\r", ""};
    /* Well formed commands, so the robot is really unlocked, moving, logging and stopping much of the time. */
#ifdef CLIFF_BLOCK_TEST
    static const char *const valid[] = {"c\n", "c\n", "d 300 300 500\n", "d -500 500\n", "d 1000 1000 30000\n", "x\n", "l 1\n", "l 0\n", "t\n", "e\n", "z\n", "g 400 5000 0 0\n", "?\n"};
#else
    static const char *const valid[] = {"c\n",
                                        "c\n",
                                        "c\n",
                                        "d 300 300 500\n",
                                        "v 60 60\n",
                                        "v -100 100 2000\n",
                                        "s 60 300\n",
                                        "s 100\n",
                                        "r 100\n",
                                        "r -50 60\n",
                                        "r 2000 300\n",
                                        "w 500\n",
                                        "w\n",
                                        "x\n",
                                        "l 1\n",
                                        "l 0\n",
                                        "y 1\n",
                                        "t\n",
                                        "e\n",
                                        "z\n",
                                        "g 400 5000 0 0\n",
                                        "g 32767 32767 32767 32767\n",
                                        "k 1 3000 2800\n",
                                        "b\n",
                                        "a\n",
                                        "i\n",
                                        "o\n",
                                        "?\n"};
#endif
    char num[4][32];
    size_t n = 0;

    switch (fuzz_below(14)) {
    case 4:
    case 5:
    case 6:
    case 7:
    case 8:
        (void) snprintf(out, cap, "%s", valid[fuzz_below(sizeof valid / sizeof valid[0])]);
        return false;
    case 0: /* raw bytes, including NUL and bytes above 127 */
        n = 1 + fuzz_below(60);
        for (size_t i = 0; i < n && i + 1 < cap; i++) {
            out[i] = (char) fuzz_below(256);
        }
        out[(n < cap) ? n : cap - 1] = '\0';
        return false; /* the NUL may shorten it, which is fine */
    case 1: {         /* a valid packet, sometimes sliced by a stray byte later */
        packet_text(out, cap, (uint16_t) fuzz_below(65536), (uint16_t) fuzz_below(1017), (uint16_t) fuzz_below(763), (uint16_t) fuzz_below(1017), (uint16_t) fuzz_below(763), false);
        return true;
    }
    case 2: /* a damaged packet: bad checksum, or a field past its limit */
        packet_text(out, cap, (uint16_t) fuzz_below(65536), (uint16_t) (fuzz_below(2) ? 1017 : 5), (uint16_t) fuzz_below(763), 3, 4, fuzz_below(2) == 0);
        if (strstr(out, ",1017,") == NULL) {
            out[strlen(out) - 3] ^= 1; /* make sure it really is damaged */
        }
        return false;
    case 3: /* a very long line */
        n = 40 + fuzz_below(120);
        for (size_t i = 0; i < n && i + 2 < cap; i++) {
            out[i] = letters[fuzz_below(sizeof letters - 1)];
        }
        out[(n + 1 < cap) ? n : cap - 2] = '\n';
        out[(n + 2 < cap) ? n + 1 : cap - 1] = '\0';
        return false;
    default: /* a command letter with zero to four arguments */
        for (int i = 0; i < 4; i++) {
            fuzz_number(num[i], sizeof num[i]);
        }
        (void) snprintf(out, cap, "%c%s%s%s%s%s%s%s%s%s", letters[fuzz_below(sizeof letters - 1)], fuzz_below(8) ? " " : "", fuzz_below(5) ? num[0] : "", fuzz_below(3) ? " " : ",",
                        fuzz_below(3) ? num[1] : "", " ", fuzz_below(3) ? "" : num[2], " ", fuzz_below(4) ? "" : num[3], endings[fuzz_below(sizeof endings / sizeof endings[0])]);
        return false;
    }
}

/*
 * The rules that must hold no matter what arrives on the serial port.
 * Checked after every single byte and every control tick.
 */
static void
fuzz_check(bool was_locked, bool unlock_allowed) {
    const pi_gains_t *g = drive_gains();

    CHECK_EQ(motor_set_out_of_range, 0);                       /* never more than full duty */
    CHECK(!motor_locked() || (wl.duty == 0 && wr.duty == 0));  /* locked means braked */
    CHECK(!(was_locked && !motor_locked()) || unlock_allowed); /* unlocked only when it was safe to */
    CHECK(g->kp_q8 >= 0 && g->ki_q8 >= 0 && g->kff_q8 >= 0 && g->ff_offset >= 0);
    CHECK_EQ(bad_writes, 0);      /* one whole line per write */
    CHECK(longest_line <= 100);   /* 99 characters plus the newline */
    CHECK_EQ(blocking_writes, 0); /* nothing waits after startup */
}

/* How much of the firmware the fuzzer reached, so a fuzzer that does nothing useful is noticed. */
static long fuzz_moving_ticks, fuzz_unlocks, fuzz_acks, fuzz_errors;

static void
test_fuzz(uint32_t seed, long bytes) {
    char chunk[256];
    long fed = 0;

    fuzz_state = seed;
    bench_reset();
    while (fed < bytes) {
        /* Now and then the world changes: a cliff appears, SW0 is pressed, the UART loses data, space runs out. */
        uint32_t event = fuzz_below(150);
        if (event == 0) {
            cliffs_safe = false;
        } else if (event == 1) {
            PORTB.IN = 0; /* SW0 held down */
        } else if (event < 6) {
            cliffs_safe = true;
            PORTB.IN = SW0_bm;
        } else if (event == 6) {
            motor_lock(); /* what the cliff or button interrupt does */
        } else if (event == 7) {
            rx_lost = true;
        } else if (event == 8) {
            tx_space = (uint8_t) fuzz_below(256);
        } else if (event < 12) {
            tx_space = 255;
        } else if (event == 12) {
            wl.stuck = true;
        } else if (event < 16) {
            wl.stuck = false;
        } else if (event < 22) {
            now_ms += fuzz_below(600); /* long enough for a packet timeout */
        }

        (void) fuzz_chunk(chunk, sizeof chunk);
        size_t n = strlen(chunk);
        rx_head = rx_tail = 0;
        memcpy(rx_queue, chunk, n);
        rx_head = n;
        if (fuzz_below(6) == 0) { /* the same bytes on the bridge as well */
            bridge_head = bridge_tail = 0;
            memcpy(bridge_queue, chunk, n);
            bridge_head = n;
        }
        fed += (long) n;

        do {
            bool was_locked = motor_locked();
            bool unlock_allowed = cliffs_safe && (PORTB.IN & SW0_bm);
            commands_poll();
            commands_poll_bridge();
            fuzz_check(was_locked, unlock_allowed);
            fuzz_unlocks += was_locked && !motor_locked();
            if (fuzz_below(2) == 0) {
                was_locked = motor_locked();
                ticks(1);
                fuzz_check(was_locked, false); /* a control tick never unlocks */
                fuzz_moving_ticks += moving() && (wl.duty != 0 || wr.duty != 0);
            }
        } while (rx_tail != rx_head || bridge_tail != bridge_head);

        /* Keep the capture buffers from filling up, but count what was answered first. */
        if (debug_len > sizeof debug_out / 2) {
            fuzz_acks += count_lines_starting(debug_out, "ACK,");
            fuzz_errors += count_lines_starting(debug_out, "# err");
            out_clear();
        }

        /*
         * Every so often, check that the console is still usable: a line end
         * finishes whatever garbage came before, and then "x" must stop the
         * robot and "i" must answer.
         */
        if (fuzz_below(50) == 0) {
            tx_space = 255;
            rx_lost = false;
            now_ms += PACKET_TIMEOUT_MS + 1u;
            type("\n");
            type("\n");
            out_clear();
            type("x\n");
            CHECK(braked());
            type("i\n");
            CHECK(said("C,38148,2800,1200,100\n"));
            if (!said("C,38148")) {
                printf("  console stopped answering after %ld bytes (seed %u)\n", fed, (unsigned) seed);
                return;
            }
        }
    }
}

/* Count acknowledgements exactly, on a run made only of packets, so the count can be predicted. */
static void
test_fuzz_packets_are_acknowledged_once(void) {
    char chunk[256];
    int valid = 0;

    fuzz_state = 77;
    bench_reset();
    for (int i = 0; i < 2000; i++) {
        bool good = fuzz_below(2) == 0;
        packet_text(chunk, sizeof chunk, (uint16_t) i, (uint16_t) fuzz_below(1017), (uint16_t) fuzz_below(763), (uint16_t) fuzz_below(1017), (uint16_t) fuzz_below(763), !good);
        valid += good;
        out_clear();
        type(chunk);
        CHECK_EQ(count_lines_starting(debug_out, "ACK,"), good ? 1 : 0);
        CHECK_EQ(count_lines_starting(debug_out, "NAK"), good ? 0 : 1);
        CHECK_EQ(bridge_len, 0);
    }
    CHECK(valid > 900 && valid < 1100);
}

/*
 * With no arguments this runs the normal test set, including a short fuzz
 * run that keeps "make test" quick. For a longer hunt give the number of
 * bytes per seed and the number of seeds, for example:
 *   build/host/test_commands 5000000 20
 */
int
main(int argc, char **argv) {
    long fuzz_bytes = (argc > 1) ? atol(argv[1]) : 60000;
    uint32_t fuzz_seeds = (argc > 2) ? (uint32_t) atol(argv[2]) : 6;

    test_banner();
    test_lock_blocks_motion();
    test_unlock_rules();
    test_error_when_idle_changes_nothing();
    test_lost_input_locks();
    test_packets();
    test_help_does_not_block();
    test_timing_report();
    test_info_and_adc_reports();
    test_one_byte_per_poll();
    test_valid_commands_give_no_error();
    test_help_needs_room_for_the_whole_line();
    test_bridge_partial_packets();
    test_init_starts_fresh();
#ifdef CLIFF_BLOCK_TEST
    test_only_duty_moves_in_the_cliff_block_build();
#else
    test_motion_commands_start_the_right_mode();
    test_bad_arguments_are_refused();
    test_every_way_of_stopping();
    test_gains();
    test_encoder_report_and_zero();
    test_telemetry_switches();
    test_sweep_suggests_gains();
    test_two_sweeps_in_a_row();
    test_idle_only_commands();
#endif
    for (uint32_t seed = 1; seed <= fuzz_seeds; seed++) {
        test_fuzz(seed, fuzz_bytes);
    }
    /* The random input really did drive the robot, unlock it, upload packets and hit error paths. */
    CHECK(fuzz_moving_ticks > 1000);
    CHECK(fuzz_unlocks > 20);
    CHECK(fuzz_acks > 10);
    CHECK(fuzz_errors > 100);
    printf("  fuzz: %ld ticks with the motors driven, %ld unlocks, %ld packets accepted, %ld commands refused\n", fuzz_moving_ticks, fuzz_unlocks, fuzz_acks, fuzz_errors);
    test_fuzz_packets_are_acknowledged_once();
#ifdef CLIFF_BLOCK_TEST
    return test_result("test_commands (cliff block build)");
#else
    return test_result("test_commands");
#endif
}
