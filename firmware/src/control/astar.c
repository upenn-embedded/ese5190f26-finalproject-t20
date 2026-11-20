#include "astar.h"

#include "trig.h"

#define NONE    0xffffu /* no cell, in cur, goal_from and the tree */
#define INF     0xffffu /* no cost yet, in goal_cost */
#define NO_LINK 0xffu   /* in goal_link */

/* Move costs, rule 4: lengths rounded up. */
#define STRAIGHT_COST GRID_CELL_MM
#define DIAGONAL_COST 71
#if DIAGONAL_COST * DIAGONAL_COST < 2 * GRID_CELL_MM * GRID_CELL_MM || (DIAGONAL_COST - 1) * (DIAGONAL_COST - 1) >= 2 * GRID_CELL_MM * GRID_CELL_MM
#error "DIAGONAL_COST must be the diagonal of a cell rounded up"
#endif

/*
 * node[] holds how a cell was reached in its low four bits (one of the
 * directions below, or FROM_START) and two flags. A cell is open while it
 * waits in the tree and closed once it has been expanded.
 */
#define NODE_FROM   0x0fu
#define FROM_START  8u
#define NODE_OPEN   0x10u
#define NODE_CLOSED 0x20u

/* The 8 neighbors: the four straight moves first, then the four diagonal ones. */
#define DIRS 8u
static const int8_t dir_col[DIRS] = {1, 0, -1, 0, 1, -1, -1, 1};
static const int8_t dir_row[DIRS] = {0, 1, 0, -1, 1, 1, -1, -1};

static bool
is_diagonal(uint8_t dir) {
    return dir >= 4u;
}

/*
 * When a cell's center is this far outside every disk, in the sense
 * |center - disk center|^2 - radius^2 >= NEAR_ROOM, no move to the center
 * of a free neighbor can touch a disk, so the move needs no line test:
 * both ends are free points, so both lie in the edge band, which is convex.
 * Against a disk, the closest point of the move is either an end, which is
 * clear, or a point inside the move. By Pythagoras the squared distance of
 * that point from the disk center is |center - disk center|^2 minus the
 * squared distance along the move, which is less than the squared length
 * of the move. A move is at most a diagonal, 2 * 50^2 = 5000 mm^2 long
 * squared, so the distance stays above the radius. test_plan.c checks this
 * on every free cell of thousands of layouts.
 */
#define NEAR_ROOM ((int32_t) 2 * GRID_CELL_MM * GRID_CELL_MM)

/*
 * Work, in the units described in astar.h: each step is charged at least
 * its longest time on the AVR, rounded up to whole units of 1200 cycles
 * (50 us at 24 MHz). Longest times measured in the MPLAB simulator, in
 * cycles: clearing 907, tracing 881, adding the goal 915; a pop 1866, a
 * neighbor 1913; the straight line 3567, a start link 3398, a goal link
 * 2656, a neighbor near a disk 3143, a line of sight 3635. The slowest line
 * test of all (four disks that each need the 64 bit test) is 3790 cycles,
 * which with a square root for the length still fits in 4 units.
 */
#define WORK_LIGHT   1u  /* clearing a chunk of the tables, following a chunk of the path, adding the goal */
#define WORK_SEARCH  2u  /* popping a cell, or looking at a neighbor without a line test */
#define WORK_SEGMENT 4u  /* anything that tests a line against the disks */
#define CLEAR_CHUNK  84u /* cells cleared per step */
#define TRACE_CHUNK  8u  /* path cells followed per step */

/* An upper bound on the steps of any plan, so plan_run() can never loop forever. */
#define MAX_STEPS (64u + 11u * GRID_CELLS)

enum {
    PHASE_CHECK = 0,   /* the straight line from start to goal (rule 2) */
    PHASE_CLEAR,       /* reset the cell tables */
    PHASE_GOAL_LINKS,  /* the links into the goal from the cells around it */
    PHASE_START_LINKS, /* the links from the start to the cells around it */
    PHASE_SEARCH,      /* A* */
    PHASE_TRACE,       /* follow the cells back from the goal to the start */
    PHASE_SMOOTH,      /* greedy line of sight along the raw path */
    PHASE_DONE,
};

static uint16_t
cell_index(uint8_t col, uint8_t row) {
    return (uint16_t) ((uint16_t) row * GRID_COLS + col);
}

/* The column and row of a cell. A loop of at most GRID_ROWS - 1 subtractions is quicker than the AVR's software division. */
static void
split_cell(uint16_t cell, uint8_t *col, uint8_t *row) {
    uint8_t r = 0;

    while (cell >= GRID_COLS && r < GRID_ROWS) {
        cell = (uint16_t) (cell - GRID_COLS);
        r++;
    }
    *col = (uint8_t) cell;
    *row = r;
}

/*
 * Squared distance between two points of the board or cell centers
 * (0..1025 mm), so the differences fit in 16 bits and the products are
 * the cheap 16 x 16 bit kind on the AVR.
 */
static uint32_t
dist2(point_mm_t a, point_mm_t b) {
    int16_t dx = (int16_t) (a.x_mm - b.x_mm);
    int16_t dy = (int16_t) (a.y_mm - b.y_mm);
    return (uint32_t) ((int32_t) dx * dx + (int32_t) dy * dy);
}

/* The distance rounded up, the cost of a start or goal link (rule 4). */
static uint16_t
ceil_dist(point_mm_t a, point_mm_t b) {
    uint32_t d2 = dist2(a, b);
    uint16_t r = trig_isqrt(d2);
    if ((uint32_t) r * r < d2) {
        r++;
    }
    return r;
}

/* The distance rounded to the nearest mm: floor(sqrt(4 d2)) is floor(2 d), and half of that plus one half rounds d. */
static uint16_t
round_dist(point_mm_t a, point_mm_t b) {
    return (uint16_t) ((trig_isqrt(4u * dist2(a, b)) + 1u) / 2u);
}

/* The heuristic, rule 4: the distance to the goal rounded down. */
static uint16_t
heuristic(const plan_t *p, point_mm_t c) {
    return trig_isqrt(dist2(c, p->goal));
}

static void
finish(plan_t *p, plan_status_t status) {
    p->status = (uint8_t) status;
    p->phase = PHASE_DONE;
}

/* ---- The open set ----------------------------------------------------------
 *
 * A winner tree over all cells: leaf GRID_CELLS + c stands for cell c, node
 * i has the children 2i and 2i + 1, and work.tree[i] is the best open cell
 * among the leaves below node i, or NONE. The root is node 1. Unlike a heap
 * it needs no table of positions, because a cell's leaf is always at the
 * same place, and starting it empty is just filling it with NONE.
 */

/* a comes out of the open set before b: lower f, then higher g (closer to the goal), then the lower cell number. */
static bool
better(const plan_t *p, uint16_t a, uint16_t b) {
    if (a == NONE) {
        return false;
    }
    if (b == NONE) {
        return true;
    }
    if (p->f[a] != p->f[b]) {
        return p->f[a] < p->f[b];
    }
    if (p->g[a] != p->g[b]) {
        return p->g[a] > p->g[b];
    }
    return a < b;
}

/* The best open cell below tree position pos, which is a node or a leaf. */
static uint16_t
best_below(const plan_t *p, uint16_t pos) {
    if (pos < GRID_CELLS) {
        return p->work.tree[pos];
    }
    uint16_t cell = (uint16_t) (pos - GRID_CELLS);
    return ((p->node[cell] & NODE_OPEN) != 0u) ? cell : NONE;
}

/*
 * A cell just opened, or its f went down. Carry it up the tree for as long
 * as it wins. Where it does not win, the cells above are better still.
 */
static void
tree_raise(plan_t *p, uint16_t cell) {
    for (uint16_t pos = (uint16_t) ((GRID_CELLS + cell) >> 1); pos != 0u; pos >>= 1) {
        uint16_t holder = p->work.tree[pos];
        if (holder != cell && !better(p, cell, holder)) {
            return;
        }
        p->work.tree[pos] = cell;
    }
}

/*
 * A cell left the open set. It was the best of all, so every node above it
 * is worked out again. Going up, one child of each node is the one just
 * worked out, so only the other child (the sibling, pos ^ 1) is looked up.
 */
static void
tree_drop(plan_t *p, uint16_t cell) {
    uint16_t best = NONE; /* the best open cell below pos: none, since cell itself has left */

    for (uint16_t pos = (uint16_t) (GRID_CELLS + cell); pos > 1u; pos >>= 1) {
        uint16_t other = best_below(p, (uint16_t) (pos ^ 1u));
        if (better(p, other, best)) {
            best = other;
        }
        p->work.tree[pos >> 1] = best;
    }
}

/* A cell reached for the first time. from is a direction or FROM_START. */
static void
open_cell(plan_t *p, uint16_t cell, point_mm_t center, uint16_t g, uint8_t from) {
    p->g[cell] = g;
    p->f[cell] = (uint16_t) (g + heuristic(p, center));
    p->node[cell] = (uint8_t) (NODE_OPEN | from);
    tree_raise(p, cell);
}

/* An open cell reached more cheaply. Its heuristic is f - g, so it needs no square root again. */
static void
improve_cell(plan_t *p, uint16_t cell, uint16_t g, uint8_t from) {
    uint16_t h = (uint16_t) (p->f[cell] - p->g[cell]);
    p->g[cell] = g;
    p->f[cell] = (uint16_t) (g + h);
    p->node[cell] = (uint8_t) (NODE_OPEN | from);
    tree_raise(p, cell);
}

/*
 * True if the center a of the cell being expanded is close enough to a disk
 * that its moves need a line test: |a - disk center|^2 - radius^2 < NEAR_ROOM,
 * with radius^2 + NEAR_ROOM worked out once in plan_start().
 */
static bool
near_a_disk(const plan_t *p, point_mm_t a) {
    const grid_t *g = p->grid;

    for (uint8_t i = 0; i < g->disk_count; i++) {
        int16_t dx = (int16_t) (a.x_mm - g->disks[i].x_mm);
        int16_t dy = (int16_t) (a.y_mm - g->disks[i].y_mm);
        if ((int32_t) dx * dx + (int32_t) dy * dy < p->near_limit[i]) {
            return true;
        }
    }
    return false;
}

/* Cell k (0..8) of the 3 x 3 block centered on (col, row), row by row. Off the grid it comes out as 255, which no grid call accepts. */
static void
block_cell(uint8_t col, uint8_t row, uint8_t k, uint8_t *c, uint8_t *r) {
    *c = (uint8_t) (col + (int8_t) (k % 3u) - 1);
    *r = (uint8_t) (row + (int8_t) (k / 3u) - 1);
}

/* ---- The phases, one step at a time ---------------------------------------- */

static void
step_check(plan_t *p) {
    if (grid_segment_free(p->grid, p->start, p->goal)) {
        p->waypoints[0] = p->start;
        p->waypoints[1] = p->goal;
        p->waypoint_count = 2;
        p->length_mm = round_dist(p->start, p->goal);
        finish(p, PLAN_FOUND);
        return;
    }
    p->phase = PHASE_CLEAR;
    p->next = 0;
}

static void
step_clear(plan_t *p) {
    uint16_t end = (uint16_t) (p->next + CLEAR_CHUNK);
    if (end > GRID_CELLS) {
        end = GRID_CELLS;
    }
    for (uint16_t i = p->next; i < end; i++) {
        p->node[i] = 0;
        p->work.tree[i] = NONE;
    }
    p->next = end;
    if (end == GRID_CELLS) {
        p->phase = PHASE_GOAL_LINKS;
        p->next = 0;
    }
}

static void
step_goal_link(plan_t *p) {
    uint8_t k = (uint8_t) p->next;
    uint8_t col, row;

    block_cell(p->goal_col, p->goal_row, k, &col, &row);
    p->goal_link[k] = NO_LINK;
    if (grid_cell_free(p->grid, col, row)) {
        point_mm_t c = grid_center(col, row);
        if (grid_segment_free(p->grid, c, p->goal)) {
            p->goal_link[k] = (uint8_t) ceil_dist(c, p->goal); /* at most 107: the goal is within 75 mm of the center on each axis */
        }
    }
    if (++p->next == 9u) {
        p->phase = PHASE_START_LINKS;
        p->next = 0;
    }
}

static void
step_start_link(plan_t *p) {
    uint8_t col, row;

    block_cell(p->start_col, p->start_row, (uint8_t) p->next, &col, &row);
    if (grid_cell_free(p->grid, col, row)) {
        point_mm_t c = grid_center(col, row);
        if (grid_segment_free(p->grid, p->start, c)) {
            open_cell(p, cell_index(col, row), c, ceil_dist(p->start, c), FROM_START); /* each cell of the block comes up once */
        }
    }
    if (++p->next == 9u) {
        p->phase = PHASE_SEARCH;
        p->cur = NONE;
    }
}

/* The search is over: the route into the goal is cheaper than anything left open. */
static void
start_trace(plan_t *p) {
    p->cost_mm = p->goal_cost;
    p->cur = p->goal_from;
    split_cell(p->goal_from, &p->cur_col, &p->cur_row);
    p->path_len = 0;
    p->phase = PHASE_TRACE;
}

/* Take the best open cell out of the tree and get ready to look at its neighbors. */
static void
step_pop(plan_t *p) {
    uint16_t best = p->work.tree[1];

    /*
     * The goal counts as open with f = goal_cost, because its heuristic is 0.
     * It wins a tie, which ends the search as early as possible.
     */
    if (p->goal_cost != INF && (best == NONE || p->goal_cost <= p->f[best])) {
        start_trace(p);
        return;
    }
    if (best == NONE) {
        finish(p, PLAN_NO_PATH);
        return;
    }

    p->node[best] = (uint8_t) ((p->node[best] & NODE_FROM) | NODE_CLOSED);
    tree_drop(p, best);
    p->expanded++;

    p->cur = best;
    split_cell(best, &p->cur_col, &p->cur_row);
    p->cur_dir = 0;
    p->cur_near = near_a_disk(p, grid_center(p->cur_col, p->cur_row));

    /* The link into the goal, if this cell has one. */
    int16_t dc = (int16_t) (p->cur_col - p->goal_col);
    int16_t dr = (int16_t) (p->cur_row - p->goal_row);
    if (dc >= -1 && dc <= 1 && dr >= -1 && dr <= 1) {
        uint8_t link = p->goal_link[(dr + 1) * 3 + (dc + 1)];
        if (link != NO_LINK && (uint16_t) (p->g[best] + link) < p->goal_cost) {
            p->goal_cost = (uint16_t) (p->g[best] + link);
            p->goal_from = best;
        }
    }
}

/* Look at the next neighbor of the cell being expanded (rule 3). */
static void
step_neighbor(plan_t *p) {
    const grid_t *g = p->grid;
    uint8_t dir = p->cur_dir;
    uint8_t col = (uint8_t) (p->cur_col + dir_col[dir]); /* 255 off the grid */
    uint8_t row = (uint8_t) (p->cur_row + dir_row[dir]);

    p->cur_dir++;
    if (p->cur_dir == DIRS) {
        p->cur = NONE; /* the expansion ends with this step */
    }

    if (!grid_cell_free(g, col, row)) {
        return;
    }
    uint16_t cell = cell_index(col, row);
    if ((p->node[cell] & NODE_CLOSED) != 0u) {
        return; /* with a consistent heuristic a closed cell already has its lowest cost */
    }
    if (is_diagonal(dir) && (!grid_cell_free(g, col, p->cur_row) || !grid_cell_free(g, p->cur_col, row))) {
        return; /* no corner cutting */
    }
    point_mm_t b = grid_center(col, row);
    if (p->cur_near && !grid_segment_free(g, grid_center(p->cur_col, p->cur_row), b)) {
        return;
    }

    uint16_t parent = cell_index(p->cur_col, p->cur_row);
    uint16_t cost = (uint16_t) (p->g[parent] + (is_diagonal(dir) ? DIAGONAL_COST : STRAIGHT_COST));
    if ((p->node[cell] & NODE_OPEN) == 0u) {
        open_cell(p, cell, b, cost, dir);
    } else if (cost < p->g[cell]) {
        improve_cell(p, cell, cost, dir);
    }
}

/* Store the next few cells of the raw path, walking from the goal back toward the start. */
static void
step_trace(plan_t *p) {
    for (uint8_t i = 0; i < TRACE_CHUNK; i++) {
        uint8_t from = (uint8_t) (p->node[p->cur] & NODE_FROM);

        /* The parents form a tree rooted at the start, so neither test can fail. They keep a broken table from running away. */
        if (p->path_len >= GRID_CELLS || (from != FROM_START && from >= DIRS)) {
            finish(p, PLAN_NO_PATH);
            return;
        }
        p->work.path[p->path_len++] = (uint16_t) (((uint16_t) p->cur_row << 8) | p->cur_col);

        if (from == FROM_START) {
            p->waypoints[0] = p->start;
            p->waypoint_count = 1;
            p->length_mm = 0;
            p->anchor = 0;
            p->reach = 1;
            p->phase = PHASE_SMOOTH;
            return;
        }
        p->cur_col = (uint8_t) (p->cur_col - dir_col[from]);
        p->cur_row = (uint8_t) (p->cur_row - dir_row[from]);
        p->cur = cell_index(p->cur_col, p->cur_row);
    }
}

/* Point k of the raw route: 0 is the start, 1 to path_len the cell centers from the start end, path_len + 1 the goal. */
static point_mm_t
raw_point(const plan_t *p, uint16_t k) {
    if (k == 0u) {
        return p->start;
    }
    if (k > p->path_len) {
        return p->goal;
    }
    uint16_t packed = p->work.path[p->path_len - k];
    return grid_center((uint8_t) (packed & 0xffu), (uint8_t) (packed >> 8));
}

static void
add_waypoint(plan_t *p, point_mm_t w) {
    p->length_mm = (uint16_t) (p->length_mm + round_dist(p->waypoints[p->waypoint_count - 1u], w));
    p->waypoints[p->waypoint_count++] = w;
}

/*
 * One step of the greedy line of sight. The line from point anchor to point
 * reach is known to be free. Try one point further. If that line is
 * blocked, reach becomes a waypoint and the new anchor, and the raw path
 * itself is free from there to the next point.
 */
static void
step_smooth(plan_t *p) {
    uint16_t last = (uint16_t) (p->path_len + 1u);

    if (p->reach == last) {
        add_waypoint(p, p->goal);
        finish(p, PLAN_FOUND);
        return;
    }
    if (grid_segment_free(p->grid, raw_point(p, p->anchor), raw_point(p, (uint16_t) (p->reach + 1u)))) {
        p->reach++;
        return;
    }
    if (p->waypoint_count >= PLAN_MAX_WAYPOINTS - 1u) {
        finish(p, PLAN_NO_PATH); /* no room left for this waypoint and the goal */
        return;
    }
    add_waypoint(p, raw_point(p, p->reach));
    p->anchor = p->reach;
    p->reach++;
}

/* What the next step costs, so plan_step() can stop before it overruns. */
static uint16_t
step_cost(const plan_t *p) {
    switch (p->phase) {
    case PHASE_CHECK:
    case PHASE_GOAL_LINKS:
    case PHASE_START_LINKS:
        return WORK_SEGMENT;
    case PHASE_SEARCH:
        return (p->cur != NONE && p->cur_near) ? WORK_SEGMENT : WORK_SEARCH;
    case PHASE_SMOOTH:
        return (p->reach == p->path_len + 1u) ? WORK_LIGHT : WORK_SEGMENT;
    default:
        return WORK_LIGHT;
    }
}

static void
do_step(plan_t *p) {
    switch (p->phase) {
    case PHASE_CHECK:
        step_check(p);
        break;
    case PHASE_CLEAR:
        step_clear(p);
        break;
    case PHASE_GOAL_LINKS:
        step_goal_link(p);
        break;
    case PHASE_START_LINKS:
        step_start_link(p);
        break;
    case PHASE_SEARCH:
        if (p->cur == NONE) {
            step_pop(p);
        } else {
            step_neighbor(p);
        }
        break;
    case PHASE_TRACE:
        step_trace(p);
        break;
    case PHASE_SMOOTH:
        step_smooth(p);
        break;
    default:
        finish(p, PLAN_NO_PATH); /* a running plan is never in any other phase */
        break;
    }
}

/* ---- Public calls ---------------------------------------------------------- */

void
plan_start(plan_t *p, const grid_t *g, point_mm_t start, point_mm_t goal) {
    p->grid = g;
    p->start = start;
    p->goal = goal;
    p->phase = PHASE_CHECK;
    p->next = 0;
    p->cur = NONE;
    p->goal_cost = INF;
    p->goal_from = NONE;
    p->path_len = 0;
    p->waypoint_count = 0;
    p->expanded = 0;
    p->length_mm = 0;
    p->cost_mm = 0;
    p->status = PLAN_RUNNING;
    for (uint8_t i = 0; i < g->disk_count; i++) {
        p->near_limit[i] = (int32_t) g->disks[i].r_mm * g->disks[i].r_mm + NEAR_ROOM;
    }

    /* A free point lies on the board, so grid_cell_of() cannot fail for it. */
    if (!grid_point_free(g, start) || !grid_cell_of(start, &p->start_col, &p->start_row)) {
        finish(p, PLAN_BAD_START);
        return;
    }
    if (!grid_point_free(g, goal) || !grid_cell_of(goal, &p->goal_col, &p->goal_row)) {
        finish(p, PLAN_BAD_GOAL);
        return;
    }
}

plan_status_t
plan_step(plan_t *p, uint16_t budget) {
    uint32_t spent = 0;

    if (budget == 0u) {
        budget = 1u;
    }
    while (p->status == PLAN_RUNNING) {
        uint16_t cost = step_cost(p);
        if (spent != 0u && spent + cost > budget) {
            break;
        }
        spent += cost;
        do_step(p);
    }
    return (plan_status_t) p->status;
}

plan_status_t
plan_run(plan_t *p) {
    /* One step per call, so the count below bounds the steps. MAX_STEPS is more than any plan can take. */
    for (uint16_t i = 0; i < MAX_STEPS && p->status == PLAN_RUNNING; i++) {
        (void) plan_step(p, 1u);
    }
    if (p->status == PLAN_RUNNING) {
        finish(p, PLAN_NO_PATH);
    }
    return (plan_status_t) p->status;
}
