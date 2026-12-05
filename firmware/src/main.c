/*
 * DeskDozer AVR128DB48 firmware entry point.
 * setup() starts the drivers and the 100 Hz TCB0 tick. main() runs the WAITING, SEEKING and PUSHING state machine.
 * Helpers are defined before use: timebase, math helpers, odometry, controllers, target geometry, then the per-waypoint loops.
 */
#include <processor/processor.h>

#include <avr/interrupt.h>
#include <avr/io.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <util/atomic.h>

#include <constants.h>
#include <debug_uart/debug_uart.h>
#include <display/lcd.h>
#include <motor/motor.h>
#include <robot/path.h>
#include <robot/state.h>
#include <uart/protocol.h>
#include <uart/uart.h>

// XC8's math.h defines M_PI only when _XOPEN_SOURCE, _GNU_SOURCE or _BSD_SOURCE is set.
#define M_PI            3.14159265358979323846
#define CONTROL_RATE_HZ 100UL

// 100 Hz timebase
static volatile uint16_t time_cs;

ISR(TCB0_INT_vect) {
    TCB0.INTFLAGS = TCB_CAPT_bm;   // clear interrupt flag
    time_cs++;
}

static uint16_t
read_time_cs(void) {
    uint16_t time_cs_snapshot;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        time_cs_snapshot = time_cs;
    }
    return time_cs_snapshot;
}

// Math helpers
typedef struct WheelSpeeds {
    double V_l;   // Left wheel target speed in cm/s.
    double V_r;   // Right wheel target speed in cm/s.
} WheelSpeeds;

static double
wrap_angle(double angle) {
    double wrapped = fmod(angle, 2.0 * M_PI);
    if (wrapped > M_PI)
        wrapped -= 2.0 * M_PI;
    if (wrapped < -M_PI)
        wrapped += 2.0 * M_PI;
    return wrapped;
}

static WheelSpeeds
wheel_speeds(double v, double omega) {
    return (WheelSpeeds){v + omega * WHEEL_CENTER_SPACING_CM / 2.0, v - omega * WHEEL_CENTER_SPACING_CM / 2.0};
}

static double
clamp_value(double value, double lo, double hi) {
    if (value < lo)
        return lo;
    if (value > hi)
        return hi;
    return value;
}

// Odometry
double
interrupt_to_distance(int32_t count) {
    double revs = (double) count / (double) INTERRUPTS_PER_WHEEL_ROTATION;
    double distance_travelled = revs * (2 * M_PI * WHEEL_RADIUS_CM);
    return distance_travelled;
}

void
update_state(double D_l, double D_r) {
    double D_c = (D_l + D_r) / 2;   // distance travelled by center
    // Positive heading is clockwise in the board's X-right, Y-down frame.
    double D_heading = (D_l - D_r) / WHEEL_CENTER_SPACING_CM;
    double midpoint_heading = currentState.heading_rad + D_heading / 2.0;

    // State Update
    currentState.location.x_cm += (D_c * cos(midpoint_heading));
    currentState.location.y_cm += (D_c * sin(midpoint_heading));
    currentState.heading_rad = wrap_angle(currentState.heading_rad + D_heading);
}

// Controllers
static WheelSpeeds
seek_to_target(GoToCommand target, bool reverse, bool *aligning) {
    const double dx = target.xCm - currentState.location.x_cm;
    const double dy = target.yCm - currentState.location.y_cm;
    const double distance = sqrt(dx * dx + dy * dy);
    // Keep the original tighter tolerance for object capture.
    const double tolerance = target.eventType == EVENT_CAPTURE ? LOCATION_TOLERANCE_CM : SEEK_NAV_TOLERANCE_CM;
    if (distance <= tolerance)
        return wheel_speeds(0.0, 0.0);

    const double heading = atan2(dy, dx) + (reverse ? M_PI : 0.0);
    const double error = wrap_angle(heading - currentState.heading_rad);
    const double abs_error = fabs(error);
    const double half_track = WHEEL_CENTER_SPACING_CM / 2.0;
    // Reserve steering headroom above the existing wheel-speed floor.
    const double min_speed = fmin(SEEK_MAX_SPEED_CM_S, SEEK_MIN_WHEEL_SPEED_CM_S + STEERING_MAX_OMEGA_RAD_S * half_track);

    // Hysteresis: do not bounce between rotating and translating at one threshold.
    if (*aligning) {
        if (abs_error <= HEADING_TOLERANCE_RADS)
            *aligning = false;
    } else if (abs_error >= ALIGN_ENTER_RAD) {
        *aligning = true;
    }

    if (*aligning) {
        const double turn_speed = clamp_value(HEADING_KP * abs_error * half_track, min_speed, SEEK_MAX_SPEED_CM_S);
        return wheel_speeds(0.0, copysign(turn_speed / half_track, error));
    }

    // Configuration B: translate with a small, bounded heading correction.
    const double speed = clamp_value(SEEK_Kp * distance, min_speed, SEEK_MAX_SPEED_CM_S);
    const double v = reverse ? -speed : speed;
    // Limit angular speed, and keep both wheels moving in the travel direction.
    const double max_delta = fmax(0.0, fmin(STEERING_MAX_OMEGA_RAD_S * half_track, fmin(0.35 * speed, speed - SEEK_MIN_WHEEL_SPEED_CM_S)));
    // Subtract the deadband so correction starts smoothly at its boundary.
    const double steering_error = copysign(fmax(0.0, abs_error - STEERING_DEADBAND_RAD), error);
    const double delta = clamp_value(HEADING_KP * steering_error * half_track, -max_delta, max_delta);
    WheelSpeeds result = wheel_speeds(v, delta / half_track);
    const double peak = fmax(fabs(result.V_l), fabs(result.V_r));
    if (peak > SEEK_MAX_SPEED_CM_S) {
        const double scale = SEEK_MAX_SPEED_CM_S / peak;
        result.V_l *= scale;
        result.V_r *= scale;
    }
    return result;
}

static WheelSpeeds
push_to_target(GoToCommand target, bool *aligning) {
    const double dx = target.xCm - currentState.location.x_cm;
    const double dy = target.yCm - currentState.location.y_cm;
    const double distance = sqrt(dx * dx + dy * dy);
    if (distance <= LOCATION_TOLERANCE_CM)
        return wheel_speeds(0.0, 0.0);

    const double error = wrap_angle(atan2(dy, dx) - currentState.heading_rad);
    const double abs_error = fabs(error);
    const double half_track = WHEEL_CENTER_SPACING_CM / 2.0;
    const double min_speed = fmin(PUSH_MAX_SPEED_CM_S, SEEK_MIN_WHEEL_SPEED_CM_S + STEERING_MAX_OMEGA_RAD_S * half_track);

    if (*aligning) {
        if (abs_error <= HEADING_TOLERANCE_RADS)
            *aligning = false;
    } else if (abs_error >= ALIGN_ENTER_RAD) {
        *aligning = true;
    }

    if (*aligning) {
        const double omega = copysign(clamp_value(PUSH_Kp * abs_error, PUSH_MIN_OMEGA_RAD_S, PUSH_MAX_OMEGA_RAD_S), error);
        return wheel_speeds(0.0, omega);
    }

    const double speed = clamp_value(PUSH_Kp * distance, min_speed, PUSH_MAX_SPEED_CM_S);
    const double max_delta = fmax(0.0, fmin(STEERING_MAX_OMEGA_RAD_S * half_track, fmin(0.35 * speed, speed - SEEK_MIN_WHEEL_SPEED_CM_S)));
    const double steering_error = copysign(fmax(0.0, abs_error - STEERING_DEADBAND_RAD), error);
    const double delta = clamp_value(HEADING_KP * steering_error * half_track, -max_delta, max_delta);
    WheelSpeeds result = wheel_speeds(speed, delta / half_track);
    const double peak = fmax(result.V_l, result.V_r);
    if (peak > PUSH_MAX_SPEED_CM_S) {
        const double scale = PUSH_MAX_SPEED_CM_S / peak;
        result.V_l *= scale;
        result.V_r *= scale;
    }
    return result;
}

// Target geometry
static bool
choose_reverse(GoToCommand target) {
    if (currentState.currentOp == PUSHING || target.eventType == EVENT_CAPTURE)
        return false;
    double dx = target.xCm - currentState.location.x_cm;
    double dy = target.yCm - currentState.location.y_cm;
    // XC8's hypot() returned zero for nonzero displacements on this AVR.
    if (sqrt(dx * dx + dy * dy) <= LOCATION_TOLERANCE_CM)
        return false;
    double bearing = atan2(dy, dx);
    return fabs(wrap_angle(bearing + M_PI - currentState.heading_rad)) < fabs(wrap_angle(bearing - currentState.heading_rad));
}

static PathPoint
telemetry_goal(GoToCommand target, bool reverse) {
    double dx = target.xCm - currentState.location.x_cm;
    double dy = target.yCm - currentState.location.y_cm;
    float heading = sqrt(dx * dx + dy * dy) > LOCATION_TOLERANCE_CM ? (float) wrap_angle(atan2(dy, dx) + (reverse ? M_PI : 0.0)) : currentState.heading_rad;
    return (PathPoint){target.xCm, target.yCm, heading};
}

// Per-waypoint loops
static bool
run_seek_command(GoToCommand command, uint16_t index, bool reverse, uint16_t *telemetry_sequence) {
    PathPoint goal = telemetry_goal(command, reverse);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
    uint16_t previous_time_cs = read_time_cs();
    const uint16_t started_cs = previous_time_cs;
    uint16_t stall_start_cs = previous_time_cs;
    uint16_t last_telemetry_cs = previous_time_cs;
    uint32_t movement_ticks = 0;
    bool aligning = true;   // Reset explicitly for every waypoint.
    bool reached = false;
    while (1) {
        uint16_t current_time_cs;
        do {
            current_time_cs = read_time_cs();
        } while (current_time_cs == previous_time_cs);
        previous_time_cs = current_time_cs;

        int32_t left_count, right_count;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            left_count = interrupts_since_last_rotation[0];
            right_count = interrupts_since_last_rotation[1];
            interrupts_since_last_rotation[0] = 0;
            interrupts_since_last_rotation[1] = 0;
        }
        update_state(interrupt_to_distance(left_count), interrupt_to_distance(right_count));
        movement_ticks += (uint32_t) fabs((double) left_count) + (uint32_t) fabs((double) right_count);

        WheelSpeeds speeds = seek_to_target(command, reverse, &aligning);
        if (speeds.V_l == 0.0 && speeds.V_r == 0.0) {
            reached = true;
            break;
        }
        if ((uint16_t) (current_time_cs - started_cs) >= SEEK_TIMEOUT_CS) {
            break;
        }
        if ((uint16_t) (current_time_cs - stall_start_cs) >= SEEK_STALL_WINDOW_CS) {
            if (movement_ticks < SEEK_STALL_MIN_TICKS)
                break;
            movement_ticks = 0;
            stall_start_cs = current_time_cs;
        }

        set_left_motor_speed(speeds.V_l);
        set_right_motor_speed(speeds.V_r);
        if ((uint16_t) (current_time_cs - last_telemetry_cs) >= 20U) {
            last_telemetry_cs = current_time_cs;
            goal = telemetry_goal(command, reverse);
            uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
        }
    }
    // Stop before reporting success or a fault. Do not continue a failed path.
    set_left_motor_speed(0.0);
    set_right_motor_speed(0.0);
    if (!reached) {
        printf("SEEK aborted: timeout or insufficient encoder motion\n");
    }
    goal = telemetry_goal(command, reverse);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
    return reached;
}

static void
run_push_command(GoToCommand command, uint16_t index, uint16_t *telemetry_sequence) {
    PathPoint goal = telemetry_goal(command, false);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
    uint16_t previous_time_cs = read_time_cs();
    bool aligning = true;

    while (1) {
        uint16_t current_time_cs;
        do {
            current_time_cs = read_time_cs();
        } while (current_time_cs == previous_time_cs);
        previous_time_cs = current_time_cs;

        int32_t left_count, right_count;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            left_count = interrupts_since_last_rotation[0];
            right_count = interrupts_since_last_rotation[1];
            interrupts_since_last_rotation[0] = 0;
            interrupts_since_last_rotation[1] = 0;
        }
        update_state(interrupt_to_distance(left_count), interrupt_to_distance(right_count));

        WheelSpeeds speeds = push_to_target(command, &aligning);
        set_left_motor_speed(speeds.V_l);
        set_right_motor_speed(speeds.V_r);
        if (current_time_cs % 20 == 0) {
            goal = telemetry_goal(command, false);
            uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
        }
        if (speeds.V_l == 0.0 && speeds.V_r == 0.0)
            break;
    }
    goal = telemetry_goal(command, false);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
}

// Setup and state machine
void
setup(void) {
    debug_uart_init();
    initialise_UART();
    init_motor_encoder();
    init_motor_driver();
    set_left_motor_duty(0, 0);
    set_right_motor_duty(0, 0);
    TCB0.CTRLB = TCB_CNTMODE_INT_gc;   // interrupt mode
    TCB0.CCMP = (uint16_t) (F_CPU / CONTROL_RATE_HZ - 1UL);
    TCB0.CNT = 0;                 // set count to 0
    TCB0.INTCTRL = TCB_CAPT_bm;   // enable compare interrupt
    TCB0.CTRLA = TCB_ENABLE_bm;   // enable timer
    sei();                        // for motor readings
}

int
main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();
    lcd_init();
    uint16_t telemetry_sequence = 0;
    uint16_t next_command = 0;

    while (1) {
        lcd_show_state(currentState.currentOp);
        if (currentState.currentOp == WAITING) {
            receivePath();
            next_command = 0;
            currentState.currentOp = getPathLength() ? SEEKING : WAITING;
            uart_publish_pose(&currentState, telemetry_sequence++, NULL, 0);
        } else if (currentState.currentOp == SEEKING) {
            GoToCommand command;
            if (!getPathPoint(next_command, &command)) {
                currentState.currentOp = WAITING;
                continue;
            }
            bool reverse = choose_reverse(command);
            if (!run_seek_command(command, next_command, reverse, &telemetry_sequence)) {
                next_command = getPathLength();
                currentState.currentOp = WAITING;
                uart_publish_pose(&currentState, telemetry_sequence++, NULL, 0);
                continue;
            }
            next_command++;
            if (command.eventType == EVENT_CAPTURE)
                currentState.currentOp = PUSHING;
            if (next_command >= getPathLength())
                currentState.currentOp = WAITING;
        } else if (currentState.currentOp == PUSHING) {
            GoToCommand command;
            if (!getPathPoint(next_command, &command)) {
                currentState.currentOp = WAITING;
                continue;
            }
            run_push_command(command, next_command, &telemetry_sequence);
            next_command++;
            if (command.eventType == EVENT_RELEASE)
                currentState.currentOp = SEEKING;
            if (next_command >= getPathLength())
                currentState.currentOp = WAITING;
        }
        if (currentState.currentOp == WAITING) {
            uart_publish_pose(&currentState, telemetry_sequence++, NULL, 0);
        }
    }
}
