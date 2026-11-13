#include "commands.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "adc.h"
#include "bridge_uart.h"
#include "config.h"
#include "console.h"
#include "drive.h"
#include "encoder.h"
#include "fit.h"
#include "fmt.h"
#include "imu.h"
#include "motor.h"
#include "pins.h"
#include "report.h"
#include "tick.h"
#include "uart.h"

#define LINE_MAX 100u

static looptime_t *timing;
static uint16_t dropped_at_reset; /* uart_tx_dropped() when the timing window started */
static bool log_on;
static bool gyro_log_on;
static console_t console;
static packet_parser_t bridge_parser;
static packet_task_t stored_task;
static bool task_valid;
static fit_points_t sweep_points;

/* ---- Output helpers ---------------------------------------------------------- */

static char out_buf[LINE_MAX];
static fmt_t out;

static void
out_begin(void) {
    fmt_init(&out, out_buf, LINE_MAX - 1u); /* keep one byte for the newline */
}

static void
out_send(void) {
    out_buf[out.len] = '\n';
    (void) uart_write(out_buf, (uint8_t) (out.len + 1u));
}

void
commands_say(const char *text) {
    out_begin();
    fmt_str(&out, text);
    out_send();
}

static void
field_u16(uint16_t value) {
    fmt_ch(&out, ',');
    fmt_u16(&out, value);
}

/* ---- Help ---------------------------------------------------------------------- */

/*
 * The help text is sent one line per pass of the main loop, and only when
 * the line fits in the transmit buffer. Sending it all at once would block
 * the loop for about 60 ms and make the control task miss several ticks.
 */
static const char *const help_lines[] = {
    "# DeskDozer. Speeds in mm/s, times in ms, duty in 0.1 %.",
    "#  x | empty line   stop (brake)",
    "#  c                unlock the motors (cliffs safe, SW0 released)",
    "#  a                ADC readings and cliff thresholds",
    "#  k N trip clear   thresholds of cliff sensor N (0..3), ADC counts",
    "#  d L R [ms]       fixed duty with no feedback, -1000..1000",
    "#  v L R [ms]       wheel speeds with the PI loop",
    "#  s V [ms]         SRS-02 step test from rest to V, logged",
    "#  r MM [V]         straight run of MM mm, logged",
    "#  w [max]          duty sweep, then suggests gains",
    "#  g [kp ki kff off] show or set the PI gains (Q8)",
    "#  l 0|1            telemetry off or on",
    "#  t                loop timing report (SRS-01), then reset it",
    "#  e                encoder counts since z    z  zero the position",
    "#  i                configuration and UART counters",
    "#  b                restart the gyro calibration (robot at rest)",
    "#  y 0|1            100 Hz gyro log (replaces the drive log)",
    "#  o                show the last uploaded object",
};
#define HELP_COUNT ((uint8_t) (sizeof help_lines / sizeof help_lines[0]))

static uint8_t help_next = HELP_COUNT; /* index of the next line to send, HELP_COUNT when idle */

static void
help_pump(void) {
    if (help_next >= HELP_COUNT) {
        return;
    }
    const char *text = help_lines[help_next];
    uint8_t len = 0;
    while (text[len] != '\0') {
        len++;
    }
    if (uart_tx_free() < (uint8_t) (len + 1u)) {
        return; /* try again on a later pass */
    }
    commands_say(text);
    help_next++;
}

/* ---- Reports that need hardware state -------------------------------------------- */

static void
send_object(void) {
    if (!task_valid) {
        commands_say("# no object uploaded");
        return;
    }
    out_begin();
    fmt_str(&out, "O");
    field_u16(stored_task.sequence);
    field_u16(stored_task.x_mm);
    field_u16(stored_task.y_mm);
    field_u16(stored_task.target_x_mm);
    field_u16(stored_task.target_y_mm);
    out_send();
}

/* Answer a packet on the UART it came from, and store the task if it was valid. */
static void
packet_reply(bool from_bridge, packet_result_t result, const packet_task_t *task) {
    if (result == PACKET_NONE) {
        return;
    }
    out_begin();
    if (result == PACKET_ACCEPT) {
        stored_task = *task;
        task_valid = true;
        fmt_str(&out, "ACK,");
        fmt_u16(&out, task->sequence);
    } else {
        fmt_str(&out, "NAK");
    }
    out_buf[out.len] = '\n';
    if (from_bridge) {
        (void) bridge_uart_write(out_buf, (uint8_t) (out.len + 1u));
    } else {
        (void) uart_write(out_buf, (uint8_t) (out.len + 1u));
    }
    if (result == PACKET_ACCEPT) {
        send_object();
    }
}

/* A,<raw x5>,<valid>,<unsafe>,<latched>,<age ms>,<frames>,<locked> and one K line per cliff sensor */
static void
send_adc(void) {
    adc_snapshot_t sample;

    adc_snapshot(&sample);
    out_begin();
    fmt_str(&out, "A");
    for (uint8_t i = 0; i < ADC_SENSOR_CHANNELS; ++i) {
        field_u16(sample.raw[i]);
    }
    field_u16(sample.valid_mask);
    field_u16(sample.unsafe_mask);
    field_u16(sample.latched_mask);
    field_u16(sample.age_ms);
    field_u16(sample.frames);
    field_u16(motor_locked());
    out_send();
    for (uint8_t i = 0; i < 4u; ++i) {
        out_begin();
        fmt_str(&out, "K");
        field_u16(i);
        field_u16(sample.trip[i]);
        field_u16(sample.clear[i]);
        out_send();
    }
}

/* I,<ms>,<state>,<raw z>,<bias z>,<yaw mdps>,<sample ms>,<samples>,<calibration samples>,<errors> */
static void
send_imu(uint32_t now_ms) {
    const imu_status_t *st = imu_status();

    out_begin();
    fmt_str(&out, "I,");
    fmt_u32(&out, now_ms);
    field_u16((uint16_t) st->state);
    fmt_ch(&out, ',');
    fmt_i16(&out, st->raw_z);
    fmt_ch(&out, ',');
    fmt_i16(&out, st->bias_z);
    fmt_ch(&out, ',');
    fmt_i32(&out, st->yaw_mdps);
    fmt_ch(&out, ',');
    fmt_u32(&out, st->sample_ms);
    field_u16(st->samples);
    field_u16(st->calibration_samples);
    field_u16(st->errors);
    out_send();
}

static void
send_fit(void) {
    fit_result_t fit;

    if (!fit_line(&sweep_points, SWEEP_MIN_SPEED_X10, &fit)) {
        commands_say("# sweep: no usable data. Check motor power, STBY and the encoder wiring.");
        return;
    }
    out_begin();
    report_fit(&out, &fit);
    out_send();
    out_begin();
    report_fit_hint(&out, &fit);
    out_send();
}

/*
 * Unlock the motors, but only if every cliff sensor reads safe and SW0 is
 * released. The check and the unlock happen with interrupts off, so a cliff
 * that trips in between is not lost: its interrupt runs right after and
 * locks the motors again.
 */
static void
clear_lock(void) {
    drive_stop();
    uint8_t sreg = SREG;
    cli();
    bool safe = adc_can_clear() && (SW0_PORT.IN & SW0_bm);
    if (safe) {
        adc_clear_latch();
        motor_unlock();
    }
    SREG = sreg;
    commands_say(safe ? "# unlocked; waiting for a motion command" : "# locked: release SW0 and check all four cliff sensors (a)");
}

/* ---- Commands ------------------------------------------------------------------ */

static bool
fits_i16(int32_t v) {
    return v >= INT16_MIN && v <= INT16_MAX;
}

static bool
fits_u16(int32_t v) {
    return v >= 0 && v <= (int32_t) UINT16_MAX;
}

/* Reads an optional duration argument. Returns false if it is out of range. */
static bool
optional_ms(const cmd_t *c, uint8_t index, uint16_t fallback, uint16_t *ms) {
    *ms = fallback;
    if (c->argc <= index) {
        return true;
    }
    if (!fits_u16(c->argv[index])) {
        return false;
    }
    *ms = (uint16_t) c->argv[index];
    return true;
}

/* The commands that start motion. Returns false if the arguments or the drive refuse. */
static bool
run_motion_command(char letter, const cmd_t *c) {
    const int32_t *a = c->argv;
    uint16_t ms;

#ifdef CLIFF_BLOCK_TEST
    /*
     * This build freezes the main loop at the first nonzero duty, so the
     * duty must be one the operator chose. A PI loop would be frozen at
     * whatever its first step happened to output.
     */
    if (letter != 'd') {
        return false;
    }
#endif

    switch (letter) {
    case 'd':
    case 'v':
        if (c->argc < 2u || c->argc > 3u || !fits_i16(a[0]) || !fits_i16(a[1]) || !optional_ms(c, 2, DEFAULT_CMD_MS, &ms)) {
            return false;
        }
        if (letter == 'd') {
            return drive_cmd_duty((int16_t) a[0], (int16_t) a[1], ms);
        }
        return drive_cmd_speed((int16_t) a[0], (int16_t) a[1], ms);
    case 's':
        if (c->argc < 1u || c->argc > 2u || !fits_i16(a[0]) || !optional_ms(c, 1, STEP_HOLD_MS, &ms)) {
            return false;
        }
        return drive_cmd_step((int16_t) a[0], ms);
    case 'r':
        if (c->argc < 1u || c->argc > 2u || !fits_i16(a[0]) || (c->argc == 2u && !fits_i16(a[1]))) {
            return false;
        }
        return drive_cmd_run((int16_t) a[0], (c->argc == 2u) ? (int16_t) a[1] : CRUISE_SPEED_MM_S);
    case 'w':
        if (c->argc > 1u || (c->argc == 1u && !fits_i16(a[0]))) {
            return false;
        }
        fit_clear(&sweep_points);
        return drive_cmd_sweep((c->argc == 1u) ? (int16_t) a[0] : 1000);
    default:
        return false;
    }
}

static bool
set_gains(const cmd_t *c) {
    /* Changing gains under a running loop would jolt it. */
    if (c->argc != 4u || drive_status()->mode != DRIVE_IDLE) {
        return false;
    }
    for (uint8_t i = 0; i < 4u; i++) {
        if (c->argv[i] < 0 || c->argv[i] > INT16_MAX) {
            return false;
        }
    }
    pi_gains_t *g = drive_gains();
    g->kp_q8 = (int16_t) c->argv[0];
    g->ki_q8 = (int16_t) c->argv[1];
    g->kff_q8 = (int16_t) c->argv[2];
    g->ff_offset = (int16_t) c->argv[3];
    return true;
}

static bool
on_off(const cmd_t *c, bool *flag, bool *other) {
    if (c->argc != 1u || (c->argv[0] != 0 && c->argv[0] != 1)) {
        return false;
    }
    *flag = (c->argv[0] == 1);
    if (*flag) {
        *other = false; /* the drive log and the gyro log share the link, so only one runs */
    }
    return true;
}

/* Returns false if the command or its arguments are not valid. */
static bool
run_command(const cmd_t *c) {
    const int32_t *a = c->argv;
    char letter = c->letter;

    if (letter >= 'A' && letter <= 'Z') {
        letter = (char) (letter - 'A' + 'a'); /* Caps Lock must not turn "x" into an error */
    }

    switch (letter) {
    case 0: /* empty line: the quickest way to stop from a keyboard */
    case 'x':
        drive_stop(); /* whatever else is on the line, stop */
        return true;
    case 'd':
    case 'v':
    case 's':
    case 'r':
    case 'w':
        return run_motion_command(letter, c);
    case 'g':
        if (c->argc != 0u && !set_gains(c)) {
            return false;
        }
        out_begin();
        report_gains(&out, drive_gains());
        out_send();
        return true;
    case 'l':
        return on_off(c, &log_on, &gyro_log_on);
    case 'y':
        return on_off(c, &gyro_log_on, &log_on);
    case 'k':
        if (c->argc != 3u || drive_status()->mode != DRIVE_IDLE || a[0] < 0 || a[0] > 3 || !fits_u16(a[1]) || !fits_u16(a[2])) {
            return false;
        }
        if (!adc_set_threshold((uint8_t) a[0], (uint16_t) a[1], (uint16_t) a[2])) {
            return false;
        }
        send_adc();
        commands_say("# thresholds changed: motors locked, c to unlock");
        return true;
    default:
        break;
    }

    /* Everything below takes no arguments. */
    if (c->argc != 0u) {
        return false;
    }
    switch (letter) {
    case 't': {
        uint16_t dropped = uart_tx_dropped();
        out_begin();
        report_timing(&out, timing, (uint16_t) (dropped - dropped_at_reset));
        out_send();
        looptime_reset(timing);
        dropped_at_reset = dropped;
        return true;
    }
    case 'e':
        out_begin();
        report_encoders(&out, drive_status(), encoder_error_count());
        out_send();
        return true;
    case 'i':
        out_begin();
        report_config(&out);
        out_send();
        /* U,<debug rx overruns>,<debug tx dropped>,<bridge rx errors>,<bridge tx dropped> */
        out_begin();
        fmt_str(&out, "U");
        field_u16(uart_rx_overruns());
        field_u16(uart_tx_dropped());
        field_u16(bridge_uart_rx_errors());
        field_u16(bridge_uart_tx_dropped());
        out_send();
        return true;
    case 'z':
        drive_zero_position();
        return true;
    case 'c':
        clear_lock();
        return true;
    case 'a':
        send_adc();
        return true;
    case 'b':
        if (drive_status()->mode != DRIVE_IDLE) {
            return false;
        }
        imu_start_calibration(tick_ms());
        commands_say("# gyro calibration: keep robot stationary for 2 s");
        return true;
    case 'o':
        send_object();
        return true;
    case '?':
    case 'h':
        help_next = 0;
        return true;
    default:
        return false;
    }
}

/*
 * A line that could not be run. If the robot is moving, stop it: the line
 * may have been a mistyped stop. Then say why, because "locked" and "typo"
 * need different reactions from the person at the keyboard.
 */
static void
command_failed(void) {
    bool was_moving = drive_status()->mode != DRIVE_IDLE;

    if (was_moving) {
        drive_stop();
    }
    if (motor_locked()) {
        commands_say("# err: motors locked (a to inspect, c to unlock)");
    } else if (was_moving) {
        commands_say("# err: not understood, stopped (? for help)");
    } else {
        commands_say("# err (? for help)");
    }
}

/* ---- Called from the main loop --------------------------------------------------- */

void
commands_init(looptime_t *loop_timing) {
    timing = loop_timing;
    dropped_at_reset = 0;
    log_on = false;
    gyro_log_on = false;
    task_valid = false;
    help_next = HELP_COUNT;
    console_init(&console);
    packet_init(&bridge_parser);
    fit_clear(&sweep_points);
}

/* Sends the line in out_buf and waits for room, so nothing is dropped. Startup only. */
static void
out_send_blocking(void) {
    out_buf[out.len] = '\n';
    out_buf[out.len + 1u] = '\0';
    uart_write_blocking(out_buf);
}

void
commands_banner(uint8_t reset_flags) {
    uart_write_blocking("\n# DeskDozer ready, motors locked. a to inspect cliffs, c to unlock. ? for help.\n");
#ifdef CLIFF_BLOCK_TEST
    uart_write_blocking("# CLIFF_BLOCK_TEST build: the main loop freezes at the first nonzero duty.\n"
                        "# Only d works here. Unplug USB or flash again to recover.\n");
#endif
    /*
     * Why the chip last reset: 1 power on, 2 brownout detector, 4 reset pin,
     * 8 watchdog, 16 software, 32 UPDI (after flashing). The brownout
     * detector is off with the factory fuses, so a sagging supply shows up
     * as an unexpected restart with flag 1, not as flag 2.
     */
    fmt_init(&out, out_buf, LINE_MAX - 2u); /* room for the newline and the terminator */
    fmt_str(&out, "# reset flags ");
    fmt_u16(&out, reset_flags);
    out_send_blocking();

    fmt_init(&out, out_buf, LINE_MAX - 2u);
    report_config(&out);
    out_send_blocking();

    /* PORTC carries every motor signal and is powered from VDDIO2. Say so if that supply is missing. */
    if (!(MVIO.STATUS & MVIO_VDDIO2S_bm)) {
        uart_write_blocking("# WARNING: VDDIO2 is low, PORTC (motor pins) is not driven.\n");
    }
}

void
commands_poll(void) {
    help_pump();

    /*
     * One received byte per pass of the main loop. The loop checks for a
     * control tick between bytes, so a long line cannot delay the tick by
     * more than one byte's work plus, at the end, one command.
     */
    int16_t c = uart_read();
    uint32_t now_ms = tick_ms();

    if (c == -2) {
        /* Bytes were lost or damaged. Whatever was being typed is unknown, so stop and lock. */
        console_init(&console);
        motor_lock();
        packet_reply(false, PACKET_REJECT, &console.task);
        commands_say("# UART input lost: motors locked, resend a complete line");
        return;
    }

    console_result_t result = (c < 0) ? console_expire(&console, now_ms) : console_feed(&console, (char) c, now_ms);

    if (result == CONSOLE_TASK) {
        packet_reply(false, PACKET_ACCEPT, &console.task);
    } else if (result == CONSOLE_NAK) {
        packet_reply(false, PACKET_REJECT, &console.task);
    } else if (result == CONSOLE_ERROR || (result == CONSOLE_COMMAND && !run_command(&console.command))) {
        command_failed();
    }
}

void
commands_poll_bridge(void) {
    int16_t byte = bridge_uart_read();
    packet_task_t task;
    packet_result_t result;

    if (byte == -2) {
        packet_init(&bridge_parser);
        result = PACKET_REJECT;
    } else if (byte < 0) {
        result = packet_expire(&bridge_parser, tick_ms());
    } else {
        result = packet_feed(&bridge_parser, (char) byte, tick_ms(), &task);
    }
    packet_reply(true, result, &task);
}

void
commands_after_tick(uint32_t start_ms, uint16_t period_us) {
    drive_event_t ev;

    while (drive_poll_event(&ev)) {
        if (ev.type == DRIVE_EV_SWEEP_POINT) {
            fit_add(&sweep_points, (int16_t) ev.a, (int16_t) ((ev.b + ev.c) / 2));
        }
        out_begin();
        if (report_event(&out, &ev)) {
            out_send();
        }
        if (ev.type == DRIVE_EV_SWEEP_DONE) {
            send_fit();
        }
    }

    if (gyro_log_on) {
        send_imu(start_ms);
    } else if (log_on || drive_status()->logging) {
        out_begin();
        report_telemetry(&out, start_ms, period_us, drive_status());
        out_send();
    }
}
