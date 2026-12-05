// All sizes are in cm.

export const TABLE_LENGTH = 120;
export const TABLE_WIDTH = 100;

export const ROBOT_LENGTH = 20;
export const ROBOT_WIDTH = 24;

// The robot can turn in place at this start without crossing the table edge.
// Its center starts at (30, 32), matching ROBOT_CENTROID_START_X and ROBOT_CENTROID_START_Y in
// firmware/src/constants.h.
export const ROBOT_START_TOP_LEFT_X_CM = 20;
export const ROBOT_START_TOP_LEFT_Y_CM = 20;

export const CELL_SIDE = 1;

export const PLANNER_POSITION_STEP_CM = 1;
export const PLANNER_TURN_STEP_DEG = 15;
export const PLANNER_GOAL_TOLERANCE_CM = 1;
export const PLANNER_COLLISION_STEP_CM = 0.25;
export const PLANNER_COLLISION_TURN_STEP_DEG = 3;
export const PLANNER_MAX_EXPANSIONS = 60000;

export const SAFE_OFFSET = 0;
