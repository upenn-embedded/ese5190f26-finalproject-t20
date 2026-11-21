#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

typedef struct Coord{
    float x_cm;
    float y_cm;
} Coord;

typedef enum RobotOp {
    WAITING,
    SEEKING,
    PUSHING
} RobotOp;

typedef struct RobotState{
    RobotOp currentOp;
    Coord location;
    float heading_rad;
} RobotState;

extern RobotState currentState = {
    WAITING,
    {0.f, 0.f},
    0.f
};

#endif
