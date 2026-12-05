#include <robot/state.h>
#include <constants.h>

RobotState currentState = {
    WAITING,
    {ROBOT_CENTROID_START_X, ROBOT_CENTROID_START_Y},
    ROBOT_START_HEADING
};
