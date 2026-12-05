/* The single global robot state, starting at the pose in constants.h. */
#include <constants.h>
#include <robot/state.h>

RobotState currentState = {WAITING, {ROBOT_CENTROID_START_X, ROBOT_CENTROID_START_Y}, ROBOT_START_HEADING};
