/*
 * follow.h - drives the robot through a route, along a straight line, or
 * turns it in place, from the odometry pose.
 *
 * Pure C with no hardware access, and it never calls drive.h: each tick it
 * takes the pose and returns two wheel setpoints in 0.1 mm/s, which the
 * caller hands to drive_track_set(). The mission decides what the drive
 * does, and the host tests can run the follower against a simulated robot.
 *
 * The primitives:
 *   follow_route  through a list of points. For each point, turn in place
 *                 to face it when the robot faces more than a few degrees
 *                 away, then drive to it. At the end, turn to a final
 *                 heading if one was given.
 *   follow_turn   turn in place to an absolute heading.
 *   follow_line   straight along a line, forward or backing up, until the
 *                 robot center passes the perpendicular through a point.
 *                 The approach, the push and the retreat use it.
 *
 * A turn in place follows a trapezoidal profile on the heading. Driving
 * ramps the speed up, cruises, and slows to FOLLOW_MIN_SPEED_MM_S near the
 * end. Steering aims at a point FOLLOW_LOOKAHEAD_MM ahead on the line (pure
 * pursuit), which corrects heading and sideways errors together. Starting a
 * new primitive while driving keeps the current speed, so the mission can go
 * from the approach to the push without stopping.
 *
 * Units: poses in micrometers and microdegrees (geom.h), points in mm,
 * speeds in mm/s at the calls, wheel setpoints in 0.1 mm/s.
 *
 * Cost: every follow_tick() makes at most one trig_atan2(), two trig_sin() or
 * trig_cos() calls and one trig_isqrt(). Integer arithmetic only.
 */
#ifndef FOLLOW_H
#define FOLLOW_H

#include <stdbool.h>
#include <stdint.h>

#include "geom.h"

typedef enum { FOLLOW_IDLE = 0, FOLLOW_BUSY, FOLLOW_DONE, FOLLOW_FAILED } follow_status_t;

/*
 * Why a primitive failed. A call with bad arguments returns false and changes
 * nothing, so FOLLOW_ERR_ARGS is never the result of a call. follow_tick()
 * only reports it for a follow_t it cannot continue from (one the calls never
 * leave behind, so a damaged or uninitialized one), and callers may use it to
 * report a refused call with the same codes.
 */
typedef enum { FOLLOW_ERR_NONE = 0, FOLLOW_ERR_ARGS, FOLLOW_ERR_TIMEOUT, FOLLOW_ERR_OFF_LINE } follow_error_t;

#define FOLLOW_MAX_POINTS 16u

/* The state of the follower. Read it only through the functions below. */
typedef struct {
    uint8_t status; /* follow_status_t */
    uint8_t error;  /* follow_error_t */
    uint8_t kind;   /* what was asked for: a route, a turn or a line */
    uint8_t phase;  /* turning in place or driving */

    /* A route */
    point_mm_t pts[FOLLOW_MAX_POINTS];
    uint8_t n;          /* points in the route */
    uint8_t next;       /* the point being driven to */
    bool has_heading;   /* turn to final_udeg at the end */
    int32_t final_udeg; /* the heading at the end of the route */
    int16_t speed_x10;  /* the driving speed asked for */

    /* The turn in place */
    int32_t turn_udeg; /* the heading being turned to */
    int8_t turn_dir;   /* +1 counterclockwise, -1 clockwise */

    /* The line being driven */
    bool have_line;    /* the fields below describe a line */
    bool line_checked; /* fail with FOLLOW_ERR_OFF_LINE when the robot gets too far to the side */
    int32_t line_udeg; /* the way the robot faces on the line, also when backing up */
    int16_t dir_x;     /* the direction of travel, Q14 */
    int16_t dir_y;     /*   (opposite to line_udeg when backing up) */
    int32_t line_x_um; /* a point on the line */
    int32_t line_y_um; /*   */
    int32_t end_x_um;  /* the drive ends where the robot passes */
    int32_t end_y_um;  /*   the perpendicular through this point */

    /* Motion */
    int16_t v_x10;       /* driving: forward speed of the center last commanded, never negative */
    int16_t w_x10;       /* turning: wheel speed last commanded, never negative */
    int8_t moving;       /* +1 driving forward, -1 backing up, 0 not driving */
    bool have_prev;      /* prev_rem_um is from the previous tick of this turn or drive */
    int32_t prev_rem_um; /* distance (or a wheel's arc, turning) still to go on the previous tick */
    int16_t out_l_x10;   /* the setpoints of the last follow_tick() */
    int16_t out_r_x10;   /*   */
    uint16_t ticks_left; /* until the current motion times out */
} follow_t;

void follow_init(follow_t *f);

/*
 * Drive through pts[0..n-1] at speed_mm_s. pts[0] is skipped when it is
 * within FOLLOW_POS_TOL_MM of the pose (the planner puts the start first),
 * and so is any later point that is already that close when its leg begins.
 * At the end, turn to final_heading_udeg if has_heading. Returns false and
 * changes nothing for n == 0, n > FOLLOW_MAX_POINTS, or a speed <= 0 or above
 * MAX_SPEED_MM_S.
 */
bool follow_route(follow_t *f, const pose_t *pose, const point_mm_t *pts, uint8_t n, bool has_heading, int32_t final_heading_udeg, int16_t speed_mm_s);

/* Turn in place to an absolute heading, the shorter way round. */
bool follow_turn(follow_t *f, const pose_t *pose, int32_t heading_udeg);

/*
 * Straight along the line that runs through the pose with direction
 * heading_udeg, until the robot center passes the perpendicular through to.
 * reverse backs up, with the robot still facing heading_udeg. Fails with
 * FOLLOW_ERR_OFF_LINE once the robot is more than 50 mm to the side of the
 * line, since a push must not wander. Returns false and changes nothing for
 * a speed <= 0 or above MAX_SPEED_MM_S.
 */
bool follow_line(follow_t *f, const pose_t *pose, point_mm_t to, int32_t heading_udeg, int16_t speed_mm_s, bool reverse);

/*
 * One control tick. Writes the wheel setpoints for drive_track_set() and
 * returns the status. Zero setpoints unless BUSY, and zero on the tick a
 * primitive finishes or fails. Every primitive times out after about twice
 * its expected time plus 3 s (FOLLOW_FAILED, FOLLOW_ERR_TIMEOUT).
 */
follow_status_t follow_tick(follow_t *f, const pose_t *pose, int16_t *set_l_x10, int16_t *set_r_x10);

/* Back to IDLE. The next tick outputs zero. */
void follow_cancel(follow_t *f);

follow_status_t follow_status(const follow_t *f);
follow_error_t follow_error(const follow_t *f);

/*
 * Distance in mm left along the current line to the perpendicular through
 * its end, negative once passed. The current line is the one of follow_line()
 * or of the route leg being driven, and it stays after the drive is done.
 * 0 when there is none: after follow_init() or follow_cancel(), and while
 * turning in place.
 */
int32_t follow_along_mm(const follow_t *f, const pose_t *pose);

#endif
