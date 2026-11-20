/*
 * astar.h - the route planner: incremental A* over the occupancy grid (SRS-05).
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * A request asks for a route for the robot center from start to goal, in
 * whole millimeters in the board frame. The answer is a list of waypoints
 * joined by straight lines that each pass grid_segment_free(), or NO PATH
 * when the graph below holds no route at all.
 *
 * The graph, which test/test_plan.c and tools/check_plan.py rebuild on
 * their own:
 *   1. start and goal must be free points (grid_point_free()), else the
 *      answer is BAD START or BAD GOAL, decided in plan_start().
 *   2. If the straight line from start to goal is free, it is the route.
 *   3. Otherwise the nodes are the start, the goal and the free cells. A
 *      cell connects to each of its 8 neighbors that is free when the line
 *      between the two centers is free, and for a diagonal move both cells
 *      it passes between must be free too (no corner cutting). The start
 *      connects to the center of each free cell among its own cell and that
 *      cell's 8 neighbors when the line to that center is free, and so does
 *      the goal. A robot that has just backed away from a block may stand
 *      in a blocked cell, and a staging pose may sit next to a block.
 *   4. Costs are lengths in mm rounded up: 50 for a straight move, 71 for a
 *      diagonal one, and the rounded-up length of every start and goal link.
 *      The heuristic is the distance to the goal rounded down. It never
 *      overestimates and is consistent, so the search returns a cheapest
 *      route and expands every cell at most once. Ties go to the cell with
 *      the larger cost so far, then to the lower cell number.
 *
 * The route found is then smoothed with greedy line of sight: from an
 * anchor (first the start) the line is extended along the grid route while
 * it stays free, and the last point it reached becomes a waypoint and the
 * next anchor. So every waypoint between the first and the last is the
 * center of a free cell. A smoothed route needing more than
 * PLAN_MAX_WAYPOINTS points ends with NO PATH. That never happens on this
 * board: the worst case in the tests is printed by test_plan.
 *
 * Use:
 *   plan_start(&plan, &grid, start, goal);
 *   then once per pass of the main loop: plan_step(&plan, PLAN_STEP_EXPANSIONS)
 *   until it returns something other than PLAN_RUNNING.
 * The grid must not change while a plan runs, because the plan keeps a
 * pointer to it.
 *
 * Unit of work. The planner works in small steps and charges each step a
 * number of units, where one unit is at most about 50 us on the AVR at
 * 24 MHz (1200 cycles). A step that clears a part of the tables, follows a
 * stretch of the path or adds the goal costs 1 unit. Popping the next cell
 * to expand, or looking at one neighbor of that cell, costs 2. A step that
 * tests a line against the disks costs 4: the straight line, a start or
 * goal link, a neighbor of a cell close to a disk, and each line of sight
 * while smoothing. plan_step(p, budget) stops before a step that would
 * take it past budget units, but always does at least one step. So it
 * never expands more than budget cells, and plan_step(p,
 * PLAN_STEP_EXPANSIONS) takes at most about 0.2 ms.
 *
 * Measured in the MPLAB simulator (test layouts of firmware/test/test_plan.c
 * and random ones, real constants): the longest single step took 3635
 * cycles (0.15 ms, a line of sight), the longest plan_step(p,
 * PLAN_STEP_EXPANSIONS) call 0.15 ms, and the longest request 394 calls
 * and 18.6 ms of work in total, far inside the 2 s of SRS-05.
 */
#ifndef ASTAR_H
#define ASTAR_H

#include <stdbool.h>
#include <stdint.h>

#include "geom.h"
#include "grid.h"

typedef enum { PLAN_IDLE = 0, PLAN_RUNNING, PLAN_FOUND, PLAN_NO_PATH, PLAN_BAD_START, PLAN_BAD_GOAL } plan_status_t;

#define PLAN_MAX_WAYPOINTS 16u

typedef struct {
    /* The request. */
    const grid_t *grid;
    point_mm_t start;
    point_mm_t goal;

    /* Search state. Only astar.c writes these. */
    uint8_t phase; /* what the next step does */
    uint16_t next; /* position inside the phase */
    uint8_t start_col, start_row, goal_col, goal_row;
    uint16_t cur; /* the cell being expanded, or 0xffff between expansions */
    uint8_t cur_col, cur_row;
    uint8_t cur_dir;                    /* its next neighbor to look at */
    bool cur_near;                      /* its center is so close to a disk that its moves need a line test */
    int32_t near_limit[GRID_MAX_DISKS]; /* radius^2 + 2 * GRID_CELL_MM^2 for each disk: a cell center closer than that (squared) is near it */
    uint16_t goal_cost;                 /* cheapest way into the goal found so far, 0xffff if none */
    uint16_t goal_from;                 /* the cell that way comes from */
    uint8_t goal_link[9];               /* cost of the link into the goal from each cell around it, 0xff if none */
    uint16_t path_len;                  /* cells in the raw path */
    uint16_t anchor;                    /* smoothing: index of the current anchor point */
    uint16_t reach;                     /* smoothing: the farthest point seen from the anchor so far */
    uint16_t g[GRID_CELLS];             /* cost from the start in mm, for cells that have been reached */
    uint16_t f[GRID_CELLS];             /* g plus the heuristic, for open cells */
    uint8_t node[GRID_CELLS];           /* open and closed flags, and how the cell was reached */
    union {
        uint16_t tree[GRID_CELLS]; /* during the search: tree[i] is the best open cell below tree node i */
        uint16_t path[GRID_CELLS]; /* after it: the raw path as (row << 8) | col, path[0] next to the goal */
    } work;

    /* The answer. */
    point_mm_t waypoints[PLAN_MAX_WAYPOINTS]; /* the route: [0] is the start point, the last is the goal */
    uint8_t waypoint_count;
    uint16_t expanded;  /* cells expanded so far */
    uint16_t length_mm; /* length of the smoothed route, each segment rounded to the nearest mm */
    uint16_t cost_mm;   /* cost of the raw route under rule 4, the cheapest possible; 0 for a straight route */
    uint8_t status;     /* plan_status_t */
} plan_t;

/* Begin a request. Checks rule 1 at once, so the status is already final for a bad start or goal. */
void plan_start(plan_t *p, const grid_t *g, point_mm_t start, point_mm_t goal);

/* A bounded amount of work (see the unit of work above), then returns the status. A budget of 0 counts as 1. */
plan_status_t plan_step(plan_t *p, uint16_t budget);

/* plan_step() until the plan is finished, for the tests and for callers that can wait. */
plan_status_t plan_run(plan_t *p);

#endif
