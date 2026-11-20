/*
 * push_plan.h - the push planner: which side to push a block from, either
 * as one straight push or as two at a right angle, and where the robot has
 * to stand for each push.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * The mission calls push_plan() when a run starts and again after a block
 * has moved. It only does geometry on a fixed set of three candidates, with
 * no search and no grid. Whether the robot can actually drive to a staging
 * point is decided later by A*: the mission tries the candidates in the
 * order returned until one is reachable.
 *
 *   PUSH_DIRECT     one straight push from the block to the target
 *   PUSH_X_THEN_Y   along x to (target x, block y), then along y to the target
 *   PUSH_Y_THEN_X   along y to (block x, target y), then along x to the target
 *
 * An L whose shorter leg is under PUSH_MIN_MM is the same as DIRECT, so it
 * is left out. A push along an axis gets an exact heading (0, 90, 180 or
 * -90 degrees), so its points need no rounding.
 *
 * A push segment is one straight slide of the block from `from` to `to`,
 * with the robot behind it facing the push direction. The robot points of a
 * segment all lie on the push line ("behind" means against the push):
 *
 *   staging   STAGING_DIST_MM behind `from`: the robot lines up here
 *   contact   CONTACT_DIST_MM behind `from`: the blade first touches the block
 *   finish    CONTACT_DIST_MM behind `to`: the block has reached `to`
 *   retreat   RETREAT_MM behind finish: the robot backs off to here
 *
 * A segment is feasible when
 *   - all four robot points are at least EDGE_CLEARANCE_MM inside every edge
 *     of the board,
 *   - the robot's sweep, the push line from the farther back of staging and
 *     retreat up to finish, keeps OBSTACLE_RADIUS_MM from every other object,
 *   - the block's own path from `from` to `to` keeps its center
 *     BLOCK_EDGE_MARGIN_MM inside every edge and 2 * OBJECT_RADIUS_MM +
 *     BLOCK_GAP_MM from every other object.
 * A candidate is feasible when all of its segments are. The pushed block is
 * never an obstacle to itself. Before the second push of an L it simply sits
 * at the corner.
 *
 * Cost, in millimeters of travel: the drive from the robot to the first
 * staging point, plus the length of every segment, plus REPOSITION_COST_MM
 * and the drive from the first retreat point to the second staging point
 * for a second segment. Each distance is a straight line, rounded down.
 *
 * Time on the AVR at 24 MHz, measured in the MPLAB X simulator: 0.22 ms
 * for a single push along an axis, 1.3 ms when all three candidates are
 * tried on an empty mat, and 2.16 ms for the slowest layout with three other
 * objects that a search found: a long diagonal push that needs all six
 * exact disk tests, while both L shapes fail only in their second segment.
 * Counting the slowest path through every call gives 2.5 ms at most.
 * geom_bearing() alone takes 0.3 ms. This is more than the 0.4 ms a step
 * between two control ticks may take (SRS-01), so call push_plan() in the
 * main-loop pass right after control_tick(), never at an arbitrary moment
 * between ticks.
 *
 * Units: the board frame of README 5.1 in whole millimeters, headings in
 * microdegrees (see geom.h and trig.h).
 */
#ifndef PUSH_PLAN_H
#define PUSH_PLAN_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"
#include "geom.h"

#define PUSH_MAX_SEGMENTS   MISSION_MAX_SEGMENTS /* 2 */
#define PUSH_MAX_CANDIDATES 3u
#define PUSH_MAX_OTHERS     MISSION_MAX_OBSTACLES

#if PUSH_MAX_SEGMENTS < 2
#error "The L-shaped candidates need two push segments"
#endif

typedef enum { PUSH_DIRECT = 0, PUSH_X_THEN_Y, PUSH_Y_THEN_X } push_kind_t;

typedef struct {
    point_mm_t from;      /* block center when this push starts */
    point_mm_t to;        /* block center when it ends */
    int32_t heading_udeg; /* push direction; the robot faces this way */
    point_mm_t staging;   /* robot center when lined up: STAGING_DIST_MM behind `from` */
    point_mm_t contact;   /* robot center when the blade first touches: CONTACT_DIST_MM behind `from` */
    point_mm_t finish;    /* robot center when the block reaches `to`: CONTACT_DIST_MM behind `to` */
    point_mm_t retreat;   /* robot center after backing off RETREAT_MM from `finish` */
    int16_t length_mm;    /* |to - from|, rounded down */
} push_segment_t;

typedef struct {
    push_segment_t seg[PUSH_MAX_SEGMENTS];
    uint8_t count; /* 1 or 2 */
    uint8_t kind;  /* push_kind_t */
    int32_t cost_mm;
} push_plan_t;

typedef struct {
    point_mm_t others[PUSH_MAX_OTHERS]; /* centers of the objects that are not being pushed */
    uint8_t other_count;
} push_world_t;

typedef enum { PUSH_OK = 0, PUSH_ALREADY_THERE, PUSH_TARGET_OFF_BOARD, PUSH_BLOCK_OFF_BOARD, PUSH_NO_SIDE } push_result_t;

/*
 * Plan how to push the block at `block` to `target`. `robot` is where the
 * robot is now, and only goes into the cost. Every feasible candidate is
 * written to out[0 .. *count - 1], cheapest first. Equal costs keep the
 * order DIRECT, X_THEN_Y, Y_THEN_X.
 *
 * *count is set to 0 first, and the checks run in this order:
 *   PUSH_BLOCK_OFF_BOARD    the block is not on the board
 *   PUSH_TARGET_OFF_BOARD   the target is closer than BLOCK_EDGE_MARGIN_MM to an edge
 *   PUSH_ALREADY_THERE      the block is closer than PUSH_MIN_MM to the target
 *   PUSH_NO_SIDE            no candidate is feasible, and *count stays 0
 *   PUSH_OK                 *count is 1 to PUSH_MAX_CANDIDATES
 *
 * w may be NULL when there are no other objects. Only the first
 * PUSH_MAX_OTHERS entries of w->others are ever read. Coordinates of the
 * robot and of the other objects beyond +/-16000 mm are pulled in to that
 * limit first, which keeps the arithmetic in range. Objects that far away
 * change nothing.
 */
push_result_t push_plan(const push_world_t *w, point_mm_t robot, point_mm_t block, point_mm_t target, push_plan_t out[PUSH_MAX_CANDIDATES], uint8_t *count);

#endif
