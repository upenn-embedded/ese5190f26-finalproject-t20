/* LED0 stays on until the expected UART path is received, then blinks. */
#include <processor/processor.h>
#include <avr/io.h>
#include <util/delay.h>
#include <uart/uart.h>
#include <debug_uart/debug_uart.h>
#include <stdio.h>
#include <robot/state.h>
#include <uart/protocol.h>
#include <robot/path.h>
#include <sensors/motor/motor.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>
#include <stdbool.h>
#include <constants.h>

#define M_PI 3.14159265358979323846
#define CONTROL_RATE_HZ 100UL

static volatile uint16_t time_cs;

ISR(TCB0_INT_vect) {
    TCB0.INTFLAGS = TCB_CAPT_bm; //clear interrupt flag
    time_cs++;
}

static uint16_t read_time_cs(void) {
    uint16_t time_cs_snapshot;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        time_cs_snapshot = time_cs;
    }
    return time_cs_snapshot;
}

void setup(void) {
    debug_uart_init();
    initialise_UART();
    init_motor_encoder();
    init_motor_driver();
    set_left_motor_duty(0, 0);
    set_right_motor_duty(0, 0);
    TCB0.CTRLB = TCB_CNTMODE_INT_gc; //interrupt mode
    TCB0.CCMP = (uint16_t)(F_CPU / CONTROL_RATE_HZ - 1UL);
    TCB0.CNT = 0; //set count to 0
    TCB0.INTCTRL = TCB_CAPT_bm; //enable compare interrupt
    TCB0.CTRLA = TCB_ENABLE_bm; //enable timer
    sei(); // for motor readings
}

double interrupt_to_distance(int32_t count);
typedef struct WheelSpeeds {
    double V_l; // Left wheel target speed in cm/s.
    double V_r; // Right wheel target speed in cm/s.
} WheelSpeeds;

void update_state(double D_l, double D_r);
WheelSpeeds seek_to_target(GoToCommand target, bool reverse, double dt_seconds);
WheelSpeeds push_to_target(GoToCommand target);

static double wrap_angle(double angle) {
    double wrapped = fmod(angle, 2.0 * M_PI);
    if (wrapped > M_PI) wrapped -= 2.0 * M_PI;
    if (wrapped < -M_PI) wrapped += 2.0 * M_PI;
    return wrapped;
}

static bool choose_reverse(GoToCommand target) {
    if (currentState.currentOp == PUSHING || target.eventType == EVENT_CAPTURE) return false;
    double dx = target.xCm - currentState.location.x_cm;
    double dy = target.yCm - currentState.location.y_cm;
    // XC8's hypot() returned zero for nonzero displacements on this AVR.
    if (sqrt(dx * dx + dy * dy) <= LOCATION_TOLERANCE_CM) return false;
    double bearing = atan2(dy, dx);
    return fabs(wrap_angle(bearing + M_PI - currentState.heading_rad)) <
           fabs(wrap_angle(bearing - currentState.heading_rad));
}

static PathPoint telemetry_goal(GoToCommand target, bool reverse) {
    double dx = target.xCm - currentState.location.x_cm;
    double dy = target.yCm - currentState.location.y_cm;
    float heading = sqrt(dx * dx + dy * dy) > LOCATION_TOLERANCE_CM ?
        (float)wrap_angle(atan2(dy, dx) + (reverse ? M_PI : 0.0)) :
        currentState.heading_rad;
    return (PathPoint){target.xCm, target.yCm, heading};
}

static void run_seek_command(GoToCommand command, uint16_t index, bool reverse,
                             uint16_t *telemetry_sequence) {
    PathPoint goal = telemetry_goal(command, reverse);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
    uint16_t previous_time_cs = read_time_cs();

    while (1) {
        uint16_t current_time_cs;
        do {
            current_time_cs = read_time_cs();
        } while (current_time_cs == previous_time_cs);
        double dt_seconds = (uint16_t)(current_time_cs - previous_time_cs) * 0.01;
        previous_time_cs = current_time_cs;

        int32_t left_count, right_count;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            left_count = interrupts_since_last_rotation[0];
            right_count = interrupts_since_last_rotation[1];
            interrupts_since_last_rotation[0] = 0;
            interrupts_since_last_rotation[1] = 0;
        }
        update_state(interrupt_to_distance(left_count), interrupt_to_distance(right_count));

        WheelSpeeds speeds = seek_to_target(command, reverse, dt_seconds);
        set_left_motor_speed(speeds.V_l);
        set_right_motor_speed(speeds.V_r);

        if (current_time_cs % 20 == 0) {
            goal = telemetry_goal(command, reverse);
            uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
        }
        if (speeds.V_l == 0.0 && speeds.V_r == 0.0) break;
    }
    goal = telemetry_goal(command, reverse);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
}

static void run_push_command(GoToCommand command, uint16_t index,
                             uint16_t *telemetry_sequence) {
    PathPoint goal = telemetry_goal(command, false);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
    uint16_t previous_time_cs = read_time_cs();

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

        WheelSpeeds speeds = push_to_target(command);
        set_left_motor_speed(speeds.V_l);
        set_right_motor_speed(speeds.V_r);
        if (current_time_cs % 20 == 0) {
            goal = telemetry_goal(command, false);
            uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
        }
        if (speeds.V_l == 0.0 && speeds.V_r == 0.0) break;
    }
    goal = telemetry_goal(command, false);
    uart_publish_pose(&currentState, (*telemetry_sequence)++, &goal, index);
}

int main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();
    uint16_t telemetry_sequence = 0;
    uint16_t next_command = 0;

    while (1) {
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
            run_seek_command(command, next_command, reverse, &telemetry_sequence);
            next_command++;
            if (command.eventType == EVENT_CAPTURE) currentState.currentOp = PUSHING;
            if (next_command >= getPathLength()) currentState.currentOp = WAITING;
        } else if (currentState.currentOp == PUSHING) {
            GoToCommand command;
            if (!getPathPoint(next_command, &command)) {
                currentState.currentOp = WAITING;
                continue;
            }
            run_push_command(command, next_command, &telemetry_sequence);
            next_command++;
            if (command.eventType == EVENT_RELEASE) currentState.currentOp = SEEKING;
            if (next_command >= getPathLength()) currentState.currentOp = WAITING;
        }
        if (currentState.currentOp == WAITING) {
            uart_publish_pose(&currentState, telemetry_sequence++, NULL, 0);
        }
    }
}


double interrupt_to_distance(int32_t count){
    double revs = (double)count / (double)INTERRUPTS_PER_WHEEL_ROTATION;
    double distance_travelled = revs * (2 * M_PI * WHEEL_RADIUS_CM);
    return distance_travelled;
}

void update_state(double D_l, double D_r){
    double D_c = (D_l + D_r) / 2; //distance travelled by center
    // Positive heading is clockwise in the board's X-right, Y-down frame.
    double D_heading = (D_l - D_r) / WHEEL_CENTER_SPACING_CM;
    double midpoint_heading = currentState.heading_rad + D_heading / 2.0;

    //State Update
    currentState.location.x_cm += (D_c * cos(midpoint_heading));
    currentState.location.y_cm += (D_c * sin(midpoint_heading));
    currentState.heading_rad = wrap_angle(currentState.heading_rad + D_heading);
}

static WheelSpeeds wheel_speeds(double v, double omega) {
    return (WheelSpeeds){
        v + omega * WHEEL_CENTER_SPACING_CM / 2.0,
        v - omega * WHEEL_CENTER_SPACING_CM / 2.0
    };
}

WheelSpeeds seek_to_target(GoToCommand target, bool reverse, double dt_seconds){
    static double I_distance = 0.0, I_heading = 0.0;
    static float previous_x, previous_y;
    static bool initialized = false;
    if (!initialized || target.xCm != previous_x || target.yCm != previous_y) {
        I_distance = I_heading = 0.0;
        previous_x = target.xCm;
        previous_y = target.yCm;
        initialized = true;
    }
    double dx = target.xCm - currentState.location.x_cm;
    double dy = target.yCm - currentState.location.y_cm;
    double distance = sqrt(dx * dx + dy * dy);
    if (distance <= LOCATION_TOLERANCE_CM) {
        I_distance = I_heading = 0.0;
        return wheel_speeds(0.0, 0.0);
    }
    double heading = atan2(dy, dx) + (reverse ? M_PI : 0.0);
    double error = wrap_angle(heading - currentState.heading_rad);
    double v = 0.0, omega = 0.0;
    if (fabs(error) > HEADING_TOLERANCE_RADS) {
        I_distance = 0.0;
        I_heading += error * dt_seconds;
        omega = SEEK_Kp * error + SEEK_Ki * I_heading;
        if (fabs(omega) < SEEK_MIN_OMEGA_RAD_S) omega = copysign(SEEK_MIN_OMEGA_RAD_S, error);
        if (fabs(omega) > SEEK_MAX_OMEGA_RAD_S) omega = copysign(SEEK_MAX_OMEGA_RAD_S, omega);
    } else {
        I_heading = 0.0;
        I_distance += distance * dt_seconds;
        v = SEEK_Kp * distance + SEEK_Ki * I_distance;
        if (v < SEEK_MIN_WHEEL_SPEED_CM_S) v = SEEK_MIN_WHEEL_SPEED_CM_S;
        if (v > WHEEL_TOP_SPEED_CM_S) v = WHEEL_TOP_SPEED_CM_S;
        if (reverse) v = -v;
    }
    return wheel_speeds(v, omega);
}
WheelSpeeds push_to_target(GoToCommand target){
    double dx = target.xCm - currentState.location.x_cm;
    double dy = target.yCm - currentState.location.y_cm;
    double distance = sqrt(dx * dx + dy * dy);
    if (distance <= LOCATION_TOLERANCE_CM) return wheel_speeds(0.0, 0.0);
    double error = wrap_angle(atan2(dy, dx) - currentState.heading_rad);
    double v = 0.0, omega = 0.0;
    if (fabs(error) > HEADING_TOLERANCE_RADS) {
        omega = PUSH_Kp * error;
        if (fabs(omega) < PUSH_MIN_OMEGA_RAD_S) omega = copysign(PUSH_MIN_OMEGA_RAD_S, error);
        if (fabs(omega) > PUSH_MAX_OMEGA_RAD_S) omega = copysign(PUSH_MAX_OMEGA_RAD_S, omega);
    } else {
        v = PUSH_Kp * distance;
        if (v < SEEK_MIN_WHEEL_SPEED_CM_S) v = SEEK_MIN_WHEEL_SPEED_CM_S;
        if (v > PUSH_MAX_SPEED_CM_S) v = PUSH_MAX_SPEED_CM_S;
    }
    return wheel_speeds(v, omega);
}
