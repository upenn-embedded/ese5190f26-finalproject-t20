#ifndef ROBOT_CONSTANTS_H
#define ROBOT_CONSTANTS_H

#define ROBOT_CENTROID_START_X 35.f
#define ROBOT_CENTROID_START_Y 35.f
#define ROBOT_START_HEADING 0.f

#define WHEEL_DIAMETER_CM 6.5
#define WHEEL_RADIUS_CM (WHEEL_DIAMETER_CM / 2.0)
#define WHEEL_CENTER_SPACING_CM 22.0
#define WHEEL_TOP_SPEED_CM_S 20 // approximate loaded speed at full PWM, cm/s

#define LOCATION_TOLERANCE_CM 1
#define HEADING_TOLERANCE_RADS 0.2

#define SEEK_Kp 0.5
#define SEEK_Ki 0.0
#define SEEK_Kd 0.0

#define PUSH_Kp 0.5
#define PUSH_Ki 0.0
#define PUSH_Kd 0.0

#endif
