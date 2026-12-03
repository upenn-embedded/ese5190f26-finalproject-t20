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

WheelSpeeds seek_apply_pid(double D_l, double D_r, PathPoint goal, double dt_seconds);

static double wrap_angle(double angle) {
    double wrapped = fmod(angle, 2.0 * M_PI);
    if (wrapped > M_PI) wrapped -= 2.0 * M_PI;
    if (wrapped < -M_PI) wrapped += 2.0 * M_PI;
    return wrapped;
}

int main(void) {
    /* Run directly from the default 4 MHz oscillator (no /6 prescaler). */
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    setup();
    
    int32_t left_interrupt_count;
    int32_t right_interrupt_count;
    uint16_t telemetry_sequence = 0;

    while (1) {
        if (currentState.currentOp == WAITING) {
             receivePath();
            currentState.currentOp = SEEKING;
            PathPoint firstGoal;
            if (getPathPoint(0, &firstGoal)) {
                uart_publish_pose(&currentState, telemetry_sequence++, &firstGoal, 0);
            } else {
                uart_publish_pose(&currentState, telemetry_sequence++, NULL, 0);
            }
        } else if(currentState.currentOp == SEEKING) {
            // make it GO

            for(int i=0;i<getPathLength();i++){
                PathPoint currentGoal;
                if (!getPathPoint(i, &currentGoal)) break;
                uart_publish_pose(&currentState, telemetry_sequence++, &currentGoal, (uint16_t)i);

                WheelSpeeds speeds = {0.f, 0.f};
                uint16_t previous_time_cs = read_time_cs();

                do{
                    //reads time elapsed since last control signal
                    uint16_t current_time_cs;
                    do {
                        current_time_cs = read_time_cs();
                    } while (current_time_cs == previous_time_cs);
                    uint16_t elapsed_time_cs =
                        (uint16_t)(current_time_cs - previous_time_cs);
                    previous_time_cs = current_time_cs;

                    double elapsed_seconds = (double)elapsed_time_cs * 0.01;

                    //take feedback
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
                    {
                            left_interrupt_count = interrupts_since_last_rotation[0];
                            right_interrupt_count = interrupts_since_last_rotation[1];

                            //consume interrupts
                            interrupts_since_last_rotation[0] = 0; 
                            interrupts_since_last_rotation[1] = 0;

                    }

                    double D_l = interrupt_to_distance(left_interrupt_count);
                    double D_r = interrupt_to_distance(right_interrupt_count);

                    speeds = seek_apply_pid(
                        D_l, D_r, currentGoal, elapsed_seconds
                    );

                    set_left_motor_speed(speeds.V_l);
                    set_right_motor_speed(speeds.V_r);
                    if (current_time_cs % 20 == 0) {
                        uart_publish_pose(&currentState, telemetry_sequence++, &currentGoal, (uint16_t)i);
                    }
                    
                }while(!(speeds.V_l == 0.f && speeds.V_r == 0.f ));
                uart_publish_pose(&currentState, telemetry_sequence++, &currentGoal, (uint16_t)i);
            }

            currentState.currentOp = WAITING;
            uart_publish_pose(&currentState, telemetry_sequence++, NULL, 0);
            
        }else if(currentState.currentOp  == PUSHING){
            //TO BE CONTINUED....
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

WheelSpeeds seek_apply_pid(double D_l, double D_r, PathPoint goal, double dt_seconds){
    static bool initialized = false;
    static PathPoint previous_goal;
    static double travel_heading = 0.0;
    static double I_distance = 0.0;
    static double I_heading = 0.0;
    static double E_forward_prev = 0.0;
    static double E_heading_prev = 0.0;

    update_state(D_l, D_r);

    WheelSpeeds speeds = {0.0, 0.0};
    if (dt_seconds <= 0.0) return speeds;

    double dx = goal.xCm - currentState.location.x_cm;
    double dy = goal.yCm - currentState.location.y_cm;
    double E_distance = sqrt(dx * dx + dy * dy);
    if (!initialized || goal.xCm != previous_goal.xCm ||
        goal.yCm != previous_goal.yCm || goal.headingRad != previous_goal.headingRad) {
        // Lock the travel bearing once per waypoint. Re-aiming at the moving
        // target every control tick bends an otherwise straight segment.
        travel_heading = atan2(dy, dx);
        I_distance = 0.0;
        I_heading = 0.0;
        E_forward_prev = E_distance;
        E_heading_prev = wrap_angle(travel_heading - currentState.heading_rad);
        previous_goal = goal;
        initialized = true;
    }

    // Use progress along the locked bearing for the straight segment. If
    // lateral wheel slip leaves the robot beside the point, Euclidean distance
    // alone would make it drive past the waypoint indefinitely.
    double E_forward = dx * cos(travel_heading) + dy * sin(travel_heading);

    if (E_forward <= LOCATION_TOLERANCE_CM && E_distance > LOCATION_TOLERANCE_CM) {
        // The straight segment has reached the waypoint's projection, but
        // wheel slip left lateral error. Start one more turn-and-drive segment
        // instead of continuing past the target or declaring it reached.
        travel_heading = atan2(dy, dx);
        E_forward = E_distance;
        I_distance = 0.0;
        I_heading = 0.0;
        E_forward_prev = E_forward;
        E_heading_prev = wrap_angle(travel_heading - currentState.heading_rad);
    }

    bool needs_travel = E_distance > LOCATION_TOLERANCE_CM;
    double target_heading = needs_travel ? travel_heading : goal.headingRad;
    double E_heading = wrap_angle(target_heading - currentState.heading_rad);
    double v = 0.0;
    double omega = 0.0;

    if (fabs(E_heading) > HEADING_TOLERANCE_RADS) {
        // Prioritize heading: rotate in place, then resume the straight drive.
        I_distance = 0.0;
        I_heading += E_heading * dt_seconds;
        double derivative = wrap_angle(E_heading - E_heading_prev) / dt_seconds;
        omega = SEEK_Kp * E_heading + SEEK_Ki * I_heading + SEEK_Kd * derivative;
        // The proportional command becomes too small to overcome motor
        // friction near the heading tolerance. Keep both wheels moving until
        // the turn is complete. The same wheel-speed floor applies to travel.
        const double minimum_omega = SEEK_MIN_WHEEL_SPEED_CM_S /
                                     (WHEEL_CENTER_SPACING_CM / 2.0);
        if (fabs(omega) < minimum_omega) {
            omega = copysign(minimum_omega, E_heading);
        }
    } else if (needs_travel) {
        I_heading = 0.0;
        I_distance += E_forward * dt_seconds;
        double derivative = (E_forward - E_forward_prev) / dt_seconds;
        v = SEEK_Kp * E_forward + SEEK_Ki * I_distance + SEEK_Kd * derivative;
        if (v < SEEK_MIN_WHEEL_SPEED_CM_S) {
            v = SEEK_MIN_WHEEL_SPEED_CM_S;
        }
        // A small correction holds the fixed bearing against wheel mismatch.
        omega = SEEK_Kp * E_heading;
    } else {
        I_distance = 0.0;
        I_heading = 0.0;
    }

    E_forward_prev = E_forward;
    E_heading_prev = E_heading;

    // In this coordinate system, a positive omega turns clockwise, so the
    // left wheel must move faster than the right wheel.
    speeds.V_l = v + omega * WHEEL_CENTER_SPACING_CM / 2.0;
    speeds.V_r = v - omega * WHEEL_CENTER_SPACING_CM / 2.0;
    return speeds;
}
