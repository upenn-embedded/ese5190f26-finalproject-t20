/* Robot geometry and motion tuning. The app copies the start pose and LOCATION_TOLERANCE_CM, so keep them in sync. */
#ifndef ROBOT_CONSTANTS_H
#define ROBOT_CONSTANTS_H

// Start pose of the robot center in cm and rad
#define ROBOT_CENTROID_START_X 30.f
#define ROBOT_CENTROID_START_Y 32.f
#define ROBOT_START_HEADING    0.f

// Wheel geometry
#define WHEEL_DIAMETER_CM       6.5
#define WHEEL_RADIUS_CM         (WHEEL_DIAMETER_CM / 2.0)
#define WHEEL_CENTER_SPACING_CM 20.0
#define WHEEL_TOP_SPEED_CM_S    20   // approximate loaded speed at full PWM, cm/s

// Arrival tolerances, minimum wheel speed and turn rate bounds
#define LOCATION_TOLERANCE_CM     0.5
#define HEADING_TOLERANCE_RADS    0.1
#define SEEK_MIN_WHEEL_SPEED_CM_S 2.0
#define SEEK_MIN_OMEGA_RAD_S      (2.0 * SEEK_MIN_WHEEL_SPEED_CM_S / WHEEL_CENTER_SPACING_CM)
#define SEEK_MAX_OMEGA_RAD_S      (2.0 * WHEEL_TOP_SPEED_CM_S / WHEEL_CENTER_SPACING_CM)

// Alignment, steering and seek controller limits. Verify minimum reliable speed on the robot.
#define ALIGN_ENTER_RAD          0.26
#define STEERING_DEADBAND_RAD    0.035   // 2 degrees
#define STEERING_MAX_OMEGA_RAD_S 0.08
#define SEEK_Kp                  0.4
#define HEADING_KP               0.8
#define SEEK_MAX_SPEED_CM_S      4.0
#define SEEK_NAV_TOLERANCE_CM    1.0
#define SEEK_TIMEOUT_CS          4500U
#define SEEK_STALL_WINDOW_CS     150U
#define SEEK_STALL_MIN_TICKS     20U

// Push controller
#define PUSH_Kp                  0.5
#define PUSH_MAX_SPEED_CM_S      7.0
#define PUSH_MAX_TURN_SPEED_CM_S 3.0
#define PUSH_MIN_OMEGA_RAD_S     (2.0 * SEEK_MIN_WHEEL_SPEED_CM_S / WHEEL_CENTER_SPACING_CM)
#define PUSH_MAX_OMEGA_RAD_S     (2.0 * PUSH_MAX_TURN_SPEED_CM_S / WHEEL_CENTER_SPACING_CM)

#endif
