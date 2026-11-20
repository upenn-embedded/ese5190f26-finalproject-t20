/*
 * test_plan.c - the occupancy grid and the incremental A* route planner on
 * the laptop. This is the simulation evidence for SRS-05.
 *
 * The planner is compared with a reference written here: a plain Dijkstra
 * search in double precision over the same graph (rules 3 and 4 of
 * astar.h), which tests every move with grid_segment_free() and so does not
 * share the planner's shortcuts. The grid's exact tests are compared with
 * geom.c and with floating point.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "astar.h"
#include "config.h"
#include "geom.h"
#include "grid.h"
#include "test.h"
#include "trig.h"

/* A small fixed pseudo-random sequence, so every run checks the same cases. */
static uint32_t rng_state = 20261120u;

static uint32_t
rng(void) {
    rng_state = rng_state * 1103515245u + 12345u;
    return rng_state >> 1;
}

static int32_t
rng_range(int32_t lo, int32_t hi) {
    return lo + (int32_t) (rng() % (uint32_t) (hi - lo + 1));
}

static point_mm_t
pt(int32_t x, int32_t y) {
    return geom_point((int16_t) x, (int16_t) y);
}

static bool
same_point(point_mm_t a, point_mm_t b) {
    return a.x_mm == b.x_mm && a.y_mm == b.y_mm;
}

static double
length(point_mm_t a, point_mm_t b) {
    return sqrt((double) geom_dist2(a, b));
}

/* ---- The plain definitions the grid must match ------------------------------------ */

static bool
geom_point_free(const grid_t *g, point_mm_t p) {
    if (!geom_point_inside_board(p, g->edge_mm)) {
        return false;
    }
    for (uint8_t i = 0; i < g->disk_count; i++) {
        if (!geom_point_clear_of_disk(p, &g->disks[i])) {
            return false;
        }
    }
    return true;
}

static bool
geom_segment_free(const grid_t *g, point_mm_t a, point_mm_t b) {
    if (!geom_segment_inside_board(a, b, g->edge_mm)) {
        return false;
    }
    for (uint8_t i = 0; i < g->disk_count; i++) {
        if (!geom_segment_clear_of_disk(a, b, &g->disks[i])) {
            return false;
        }
    }
    return true;
}

/* Squared distance from p to the segment a-b in floating point, as in test_geom.c. */
static double
float_dist2_segment(point_mm_t p, point_mm_t a, point_mm_t b) {
    double abx = b.x_mm - a.x_mm, aby = b.y_mm - a.y_mm;
    double apx = p.x_mm - a.x_mm, apy = p.y_mm - a.y_mm;
    double len2 = abx * abx + aby * aby;
    double t = (len2 > 0.0) ? (apx * abx + apy * aby) / len2 : 0.0;
    t = (t < 0.0) ? 0.0 : (t > 1.0) ? 1.0 : t;
    double dx = a.x_mm + t * abx - p.x_mm, dy = a.y_mm + t * aby - p.y_mm;
    return dx * dx + dy * dy;
}

/* A route segment checked once more in floating point, independent of grid.c and geom.c. */
static bool
float_segment_free(const grid_t *g, point_mm_t a, point_mm_t b) {
    if (!geom_point_inside_board(a, g->edge_mm) || !geom_point_inside_board(b, g->edge_mm)) {
        return false;
    }
    for (uint8_t i = 0; i < g->disk_count; i++) {
        const disk_t *d = &g->disks[i];
        double r2 = (double) d->r_mm * d->r_mm;
        if (float_dist2_segment(pt(d->x_mm, d->y_mm), a, b) < r2 - 1e-6 * (r2 + 1.0)) {
            return false;
        }
    }
    return true;
}

/* ---- Grid ------------------------------------------------------------------ */

static int
free_cells(const grid_t *g) {
    int n = 0;
    for (uint8_t row = 0; row < GRID_ROWS; row++) {
        for (uint8_t col = 0; col < GRID_COLS; col++) {
            n += grid_cell_free(g, col, row) ? 1 : 0;
        }
    }
    return n;
}

/* Every bit says exactly whether the cell's center is a free point, and the row masks agree with the bits. */
static void
check_bits(const grid_t *g) {
    for (uint8_t row = 0; row < GRID_ROWS; row++) {
        uint32_t want = 0;
        for (uint8_t col = 0; col < GRID_COLS; col++) {
            bool cell_free = grid_cell_free(g, col, row);
            CHECK_EQ(cell_free, geom_point_free(g, grid_center(col, row)));
            if (!cell_free) {
                want |= (uint32_t) 1u << col;
            }
        }
        CHECK_EQ(grid_row_mask(g, row), want);
    }
}

static void
test_grid_cells(void) {
    grid_t g;
    uint8_t col = 99, row = 99;

    CHECK_EQ(GRID_COLS, 21);
    CHECK_EQ(GRID_ROWS, 16);
    CHECK_EQ(GRID_CELLS, 336);
    CHECK_EQ(GRID_MAX_DISKS, 4);

    CHECK(same_point(grid_center(0, 0), pt(25, 25)));
    CHECK(same_point(grid_center(20, 15), pt(1025, 775))); /* the last column and row stick out past the board */
    CHECK(same_point(grid_center(3, 11), pt(175, 575)));

    /* grid_cell_of() at the cell and board boundaries. */
    CHECK(grid_cell_of(pt(0, 0), &col, &row) && col == 0 && row == 0);
    CHECK(grid_cell_of(pt(49, 49), &col, &row) && col == 0 && row == 0);
    CHECK(grid_cell_of(pt(50, 99), &col, &row) && col == 1 && row == 1);
    CHECK(grid_cell_of(pt(999, 750), &col, &row) && col == 19 && row == 15);
    CHECK(grid_cell_of(pt(GEOM_BOARD_X_MM, GEOM_BOARD_Y_MM), &col, &row) && col == 20 && row == 15);
    col = 77;
    row = 88;
    CHECK(!grid_cell_of(pt(-1, 0), &col, &row));
    CHECK(!grid_cell_of(pt(0, -1), &col, &row));
    CHECK(!grid_cell_of(pt(GEOM_BOARD_X_MM + 1, 0), &col, &row));
    CHECK(!grid_cell_of(pt(0, GEOM_BOARD_Y_MM + 1), &col, &row));
    CHECK(!grid_cell_of(pt(INT16_MIN, INT16_MAX), &col, &row));
    CHECK(col == 77 && row == 88); /* left alone */

    /* The real edge band: centers from 160 to 856 in x and 160 to 602 in y, so columns 3 to 16 and rows 3 to 11. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK_EQ(g.edge_mm, EDGE_CLEARANCE_MM);
    CHECK_EQ(g.disk_count, 0);
    CHECK_EQ(free_cells(&g), 14 * 9);
    for (uint8_t r = 0; r < GRID_ROWS; r++) {
        for (uint8_t c = 0; c < GRID_COLS; c++) {
            CHECK_EQ(grid_cell_free(&g, c, r), c >= 3 && c <= 16 && r >= 3 && r <= 11);
        }
    }
    CHECK_EQ(grid_row_mask(&g, 0), 0x1fffffu);
    CHECK_EQ(grid_row_mask(&g, 2), 0x1fffffu);
    CHECK_EQ(grid_row_mask(&g, 3), 0x1e0007u); /* columns 0 to 2 and 17 to 20 */
    CHECK_EQ(grid_row_mask(&g, 11), 0x1e0007u);
    CHECK_EQ(grid_row_mask(&g, 12), 0x1fffffu);
    CHECK_EQ(grid_row_mask(&g, 16), 0x1fffffu); /* outside the grid: all blocked */
    CHECK_EQ(grid_row_mask(&g, 255), 0x1fffffu);
    CHECK(!grid_cell_free(&g, 21, 5));
    CHECK(!grid_cell_free(&g, 5, 16));
    CHECK(!grid_cell_free(&g, 255, 255));
    check_bits(&g);

    /* No margin: only the cells whose center lies off the board are blocked. */
    grid_init(&g, 0);
    CHECK_EQ(free_cells(&g), 20 * 15);
    CHECK(grid_cell_free(&g, 19, 14));
    CHECK(!grid_cell_free(&g, 20, 0));
    CHECK(!grid_cell_free(&g, 0, 15));
    CHECK_EQ(grid_row_mask(&g, 0), 0x100000u);
    CHECK_EQ(grid_row_mask(&g, 15), 0x1fffffu);

    /* A negative margin counts as none. */
    grid_init(&g, -40);
    CHECK_EQ(g.edge_mm, 0);
    CHECK_EQ(free_cells(&g), 20 * 15);

    /* Every margin agrees with geom_point_inside_board() on every center. */
    for (int16_t edge = -3; edge <= 420; edge++) {
        grid_init(&g, edge);
        for (uint8_t r = 0; r < GRID_ROWS; r++) {
            for (uint8_t c = 0; c < GRID_COLS; c++) {
                CHECK_EQ(grid_cell_free(&g, c, r), geom_point_inside_board(grid_center(c, r), (int16_t) ((edge < 0) ? 0 : edge)));
            }
        }
    }
    grid_init(&g, 400); /* wider than half the board: nothing is free */
    CHECK_EQ(free_cells(&g), 0);
}

static void
test_grid_disks(void) {
    grid_t g, before;

    /* A disk blocks the cells whose center lies strictly inside it. Touching is free. */
    grid_init(&g, 0);
    CHECK(grid_add_disk(&g, 525, 375, 50)); /* the center of cell (10, 7) */
    CHECK(!grid_cell_free(&g, 10, 7));
    CHECK(grid_cell_free(&g, 9, 7)); /* exactly 50 away */
    CHECK(grid_cell_free(&g, 11, 7));
    CHECK(grid_cell_free(&g, 10, 6));
    CHECK(grid_cell_free(&g, 10, 8));
    CHECK(grid_cell_free(&g, 11, 8));
    CHECK(grid_add_disk(&g, 225, 225, 51)); /* the center of cell (4, 4), one millimeter more */
    CHECK(!grid_cell_free(&g, 4, 4));
    CHECK(!grid_cell_free(&g, 3, 4));
    CHECK(!grid_cell_free(&g, 4, 5));
    CHECK(grid_cell_free(&g, 5, 5)); /* the diagonal is 70.7 away */
    CHECK_EQ(g.disk_count, 2);
    check_bits(&g);

    /* Full, and out of range: refused, and nothing changes. */
    CHECK(grid_add_disk(&g, -GRID_COORD_LIMIT_MM, GRID_COORD_LIMIT_MM, GRID_COORD_LIMIT_MM)); /* the extremes are fine */
    CHECK(grid_add_disk(&g, 700, 500, 0));                                                    /* a radius of 0 blocks nothing */
    CHECK_EQ(g.disk_count, GRID_MAX_DISKS);
    before = g;
    CHECK(!grid_add_disk(&g, 500, 400, 100));
    CHECK_EQ(memcmp(&before, &g, sizeof g), 0);

    grid_init(&g, EDGE_CLEARANCE_MM);
    before = g;
    CHECK(!grid_add_disk(&g, GRID_COORD_LIMIT_MM + 1, 0, 10));
    CHECK(!grid_add_disk(&g, 0, -GRID_COORD_LIMIT_MM - 1, 10));
    CHECK(!grid_add_disk(&g, 500, 400, -1));
    CHECK(!grid_add_disk(&g, 500, 400, GRID_COORD_LIMIT_MM + 1));
    CHECK(!grid_add_disk(&g, INT16_MIN, INT16_MAX, INT16_MAX));
    CHECK_EQ(memcmp(&before, &g, sizeof g), 0);

    /* Exact point tests at the band and at a disk, with the real numbers. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_add_disk(&g, 500, 380, OBSTACLE_RADIUS_MM));
    CHECK(grid_point_free(&g, pt(160, 300)));
    CHECK(!grid_point_free(&g, pt(159, 300)));
    CHECK(grid_point_free(&g, pt(856, 300)));
    CHECK(!grid_point_free(&g, pt(857, 300)));
    CHECK(grid_point_free(&g, pt(300, 602)));
    CHECK(!grid_point_free(&g, pt(300, 603)));
    CHECK(grid_point_free(&g, pt(500, 380 + 190))); /* touching the disk */
    CHECK(!grid_point_free(&g, pt(500, 380 + 189)));
    CHECK(grid_point_free(&g, pt(500 + 190, 380)));
    CHECK(!grid_point_free(&g, pt(500 + 189, 380)));
    CHECK(!grid_point_free(&g, pt(500, 380)));
    CHECK(!grid_point_free(&g, pt(-20000, 300)));

    /* Exact segment tests: tangent to the disk is free, one millimeter closer is not. */
    CHECK(grid_segment_free(&g, pt(300, 570), pt(700, 570)));
    CHECK(!grid_segment_free(&g, pt(300, 569), pt(700, 569)));
    CHECK(grid_segment_free(&g, pt(310, 170), pt(310, 590))); /* x = 310 is 190 from the center */
    CHECK(!grid_segment_free(&g, pt(311, 170), pt(311, 590)));
    CHECK(!grid_segment_free(&g, pt(200, 380), pt(800, 380))); /* through the center */
    CHECK(grid_segment_free(&g, pt(200, 380), pt(200, 380)));  /* a point */
    /* Both ends free (192.2 mm out), but the middle dips into the disk (188 mm): the case the exact tests are for. */
    CHECK(grid_point_free(&g, pt(460, 568)) && grid_point_free(&g, pt(540, 568)));
    CHECK(!grid_segment_free(&g, pt(460, 568), pt(540, 568)));

    /* The same between two free cell centers 50 mm apart: the move from cell (9, 11) to (10, 11) passes 189 mm from the disk. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_add_disk(&g, 500, 386, OBSTACLE_RADIUS_MM));
    CHECK(grid_cell_free(&g, 9, 11) && grid_cell_free(&g, 10, 11));
    CHECK(!grid_segment_free(&g, grid_center(9, 11), grid_center(10, 11)));

    /* The band: the ends decide, because the band is convex. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_segment_free(&g, pt(160, 160), pt(856, 602)));
    CHECK(!grid_segment_free(&g, pt(159, 160), pt(856, 602)));
    CHECK(!grid_segment_free(&g, pt(160, 160), pt(856, 603)));
    CHECK(!grid_segment_free(&g, pt(-500, 300), pt(500, 300)));
}

/* A random grid: any margin, and disks anywhere in range, so every case of the exact tests comes up. */
static void
random_grid(grid_t *g) {
    grid_init(g, (int16_t) rng_range(-20, 260));
    int n = rng_range(0, (int32_t) GRID_MAX_DISKS);
    for (int i = 0; i < n; i++) {
        int16_t x, y, r;
        if (rng() % 8u == 0u) {
            x = (int16_t) rng_range(-GRID_COORD_LIMIT_MM, GRID_COORD_LIMIT_MM);
            y = (int16_t) rng_range(-GRID_COORD_LIMIT_MM, GRID_COORD_LIMIT_MM);
            r = (int16_t) rng_range(0, GRID_COORD_LIMIT_MM);
        } else {
            x = (int16_t) rng_range(-300, 1316);
            y = (int16_t) rng_range(-300, 1062);
            r = (int16_t) rng_range(0, 400);
        }
        CHECK(grid_add_disk(g, x, y, r));
    }
}

/* A random point that lands on or near the board, or now and then far off it. */
static point_mm_t
random_point(void) {
    if (rng() % 16u == 0u) {
        return pt(rng_range(INT16_MIN, INT16_MAX), rng_range(INT16_MIN, INT16_MAX));
    }
    return pt(rng_range(-60, GEOM_BOARD_X_MM + 60), rng_range(-60, GEOM_BOARD_Y_MM + 60));
}

/* A segment from a, either random, short, or about 255 mm long where the 16 bit shortcut ends. */
static point_mm_t
random_end(point_mm_t a) {
    switch (rng() % 4u) {
    case 0:
        return random_point();
    case 1:
        return pt(a.x_mm + rng_range(-110, 110), a.y_mm + rng_range(-110, 110));
    case 2: {
        int32_t dx = rng_range(-256, 256);
        int32_t rest = 255 * 255 + rng_range(-600, 900) - dx * dx;
        int32_t dy = (rest > 0) ? (int32_t) sqrt((double) rest) : 0;
        return pt(a.x_mm + dx, a.y_mm + ((rng() & 1u) ? dy : -dy));
    }
    default:
        return pt(a.x_mm + rng_range(-1100, 1100), a.y_mm + rng_range(-800, 800));
    }
}

/* A segment that passes the disk at about its radius, to hit the exact boundary. */
static void
tangent_segment(const disk_t *d, point_mm_t *a, point_mm_t *b) {
    double ang = (double) rng_range(0, 359999) * 3.14159265358979 / 180000.0;
    double dist = d->r_mm + (double) rng_range(-3, 3);
    double cx = d->x_mm + dist * cos(ang), cy = d->y_mm + dist * sin(ang);
    double half = (double) rng_range(1, 600);
    *a = pt((int32_t) lround(cx - half * sin(ang)), (int32_t) lround(cy + half * cos(ang)));
    *b = pt((int32_t) lround(cx + half * sin(ang)), (int32_t) lround(cy - half * cos(ang)));
}

static void
test_grid_random(void) {
    grid_t g;
    long segments = 0, float_checked = 0, tangents = 0;

    for (int layout = 0; layout < 4000; layout++) {
        random_grid(&g);
        check_bits(&g);
        for (int i = 0; i < 200; i++) {
            point_mm_t p = random_point();
            CHECK_EQ(grid_point_free(&g, p), geom_point_free(&g, p));
        }
        for (int i = 0; i < 500; i++) {
            point_mm_t a = random_point();
            point_mm_t b = random_end(a);
            if (g.disk_count > 0u && rng() % 3u == 0u) {
                tangent_segment(&g.disks[rng() % g.disk_count], &a, &b);
                tangents++;
            }
            bool got = grid_segment_free(&g, a, b);
            CHECK_EQ(got, geom_segment_free(&g, a, b));
            segments++;
            /* Floating point agrees wherever it is not within rounding of the boundary. */
            bool clear_cut = true;
            for (uint8_t k = 0; k < g.disk_count; k++) {
                const disk_t *d = &g.disks[k];
                double r2 = (double) d->r_mm * d->r_mm;
                double d2 = float_dist2_segment(pt(d->x_mm, d->y_mm), a, b);
                clear_cut = clear_cut && fabs(d2 - r2) > 1e-6 * (r2 + 1.0);
            }
            if (clear_cut) {
                bool want = geom_point_inside_board(a, g.edge_mm) && geom_point_inside_board(b, g.edge_mm);
                for (uint8_t k = 0; k < g.disk_count; k++) {
                    const disk_t *d = &g.disks[k];
                    want = want && float_dist2_segment(pt(d->x_mm, d->y_mm), a, b) >= (double) d->r_mm * d->r_mm;
                }
                CHECK_EQ(got, want);
                float_checked++;
            }
        }
    }
    printf("  grid: %ld segment tests match geom.c (%ld near tangent), %ld also match floating point\n", segments, tangents, float_checked);
}

/*
 * The lemma behind the planner's shortcut (NEAR_ROOM in astar.c): from the
 * center of a free cell that is outside every disk by room >= 5000 mm^2,
 * every move to the center of a free neighbor passes grid_segment_free().
 */
static long lemma_cells, lemma_near_cells, lemma_blocked_moves;

static void
check_lemma(const grid_t *g) {
    static const int8_t dc[8] = {1, 0, -1, 0, 1, -1, -1, 1};
    static const int8_t dr[8] = {0, 1, 0, -1, 1, 1, -1, -1};

    for (uint8_t row = 0; row < GRID_ROWS; row++) {
        for (uint8_t col = 0; col < GRID_COLS; col++) {
            if (!grid_cell_free(g, col, row)) {
                continue;
            }
            point_mm_t a = grid_center(col, row);
            bool near = false;
            for (uint8_t i = 0; i < g->disk_count; i++) {
                const disk_t *d = &g->disks[i];
                double room = (double) geom_dist2(a, pt(d->x_mm, d->y_mm)) - (double) d->r_mm * d->r_mm;
                near = near || room < 2.0 * GRID_CELL_MM * GRID_CELL_MM;
            }
            lemma_cells++;
            lemma_near_cells += near ? 1 : 0;
            for (int k = 0; k < 8; k++) {
                uint8_t nc = (uint8_t) (col + dc[k]), nr = (uint8_t) (row + dr[k]);
                if (!grid_cell_free(g, nc, nr)) {
                    continue;
                }
                bool ok = grid_segment_free(g, a, grid_center(nc, nr));
                if (!near) {
                    CHECK(ok);
                }
                lemma_blocked_moves += ok ? 0 : 1;
            }
        }
    }
}

/* ---- Reference search -------------------------------------------------------- */

#define REF_START ((int) GRID_CELLS)
#define REF_GOAL  ((int) GRID_CELLS + 1)
#define REF_NODES ((int) GRID_CELLS + 2)

static const int ref_dc[8] = {1, 0, -1, 0, 1, -1, -1, 1};
static const int ref_dr[8] = {0, 1, 0, -1, 1, 1, -1, -1};

static bool
cell_ok(const grid_t *g, int col, int row) {
    return col >= 0 && row >= 0 && col < GRID_COLS && row < GRID_ROWS && grid_cell_free(g, (uint8_t) col, (uint8_t) row);
}

static point_mm_t
center_of(int col, int row) {
    return grid_center((uint8_t) col, (uint8_t) row);
}

/* A move between two cells, rule 3. */
static bool
ref_move_ok(const grid_t *g, int col, int row, int dc, int dr) {
    int nc = col + dc, nr = row + dr;
    if (!cell_ok(g, col, row) || !cell_ok(g, nc, nr)) {
        return false;
    }
    if (dc != 0 && dr != 0 && (!cell_ok(g, nc, row) || !cell_ok(g, col, nr))) {
        return false;
    }
    return grid_segment_free(g, center_of(col, row), center_of(nc, nr));
}

/* A link between the start or goal point p and a cell, rule 3. */
static bool
ref_link_ok(const grid_t *g, point_mm_t p, int col, int row) {
    uint8_t pc, pr;
    if (!grid_cell_of(p, &pc, &pr) || abs(col - pc) > 1 || abs(row - pr) > 1 || !cell_ok(g, col, row)) {
        return false;
    }
    return grid_segment_free(g, p, center_of(col, row));
}

typedef struct {
    bool found;
    double cost;   /* the cheapest route */
    int diagonals; /* diagonal moves on it */
} ref_t;

/* Dijkstra over rules 3 and 4, or with true lengths when euclid is set. */
static ref_t
ref_search(const grid_t *g, point_mm_t start, point_mm_t goal, bool euclid) {
    static double dist[REF_NODES];
    static int diag[REF_NODES];
    static bool done[REF_NODES];
    ref_t r = {false, 0.0, 0};
    uint8_t sc, sr;

    if (!grid_cell_of(start, &sc, &sr)) {
        return r;
    }
    for (int i = 0; i < REF_NODES; i++) {
        dist[i] = INFINITY;
        diag[i] = 0;
        done[i] = false;
    }
    dist[REF_START] = 0.0;

    for (;;) {
        int u = -1;
        for (int i = 0; i < REF_NODES; i++) {
            if (!done[i] && dist[i] < INFINITY && (u < 0 || dist[i] < dist[u])) {
                u = i;
            }
        }
        if (u < 0) {
            return r;
        }
        done[u] = true;
        if (u == REF_GOAL) {
            r.found = true;
            r.cost = dist[u];
            r.diagonals = diag[u];
            return r;
        }
        if (u == REF_START) {
            for (int k = 0; k < 9; k++) {
                int col = sc + k % 3 - 1, row = sr + k / 3 - 1;
                if (ref_link_ok(g, start, col, row)) {
                    double w = length(start, center_of(col, row));
                    double nd = euclid ? w : ceil(w);
                    int v = row * GRID_COLS + col;
                    if (nd < dist[v]) {
                        dist[v] = nd;
                        diag[v] = 0;
                    }
                }
            }
            continue;
        }
        int col = u % GRID_COLS, row = u / GRID_COLS;
        for (int k = 0; k < 8; k++) {
            if (!ref_move_ok(g, col, row, ref_dc[k], ref_dr[k])) {
                continue;
            }
            bool diagonal = ref_dc[k] != 0 && ref_dr[k] != 0;
            double w = diagonal ? (euclid ? 50.0 * sqrt(2.0) : 71.0) : 50.0;
            int v = (row + ref_dr[k]) * GRID_COLS + col + ref_dc[k];
            if (!done[v] && dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                diag[v] = diag[u] + (diagonal ? 1 : 0);
            }
        }
        if (ref_link_ok(g, goal, col, row)) {
            double w = length(center_of(col, row), goal);
            double nd = dist[u] + (euclid ? w : ceil(w));
            if (nd < dist[REF_GOAL]) {
                dist[REF_GOAL] = nd;
                diag[REF_GOAL] = diag[u];
            }
        }
    }
}

/* ---- Running and checking a plan ------------------------------------------------- */

typedef struct {
    long plans;
    long found;
    long direct;
    long no_path;
    long bad;
    uint16_t worst_expanded;
    uint32_t worst_calls; /* plan_step calls at budget PLAN_STEP_EXPANSIONS */
    uint8_t worst_waypoints;
    double worst_gap; /* true length of the planner's grid route above the shortest one, mm */
    double worst_gap_allowed;
} stats_t;

static stats_t stats;

/* Plan with plan_step() at a fixed budget, checking the budget on every call. */
static uint32_t
run_plan(plan_t *p, const grid_t *g, point_mm_t start, point_mm_t goal, uint16_t budget) {
    uint32_t calls = 0;

    plan_start(p, g, start, goal);
    while (p->status == PLAN_RUNNING && calls < 100000u) {
        uint16_t before = p->expanded;
        plan_status_t s = plan_step(p, budget);
        CHECK_EQ(s, p->status);
        CHECK(p->expanded - before <= ((budget == 0u) ? 1 : budget));
        calls++;
    }
    CHECK(p->status != PLAN_RUNNING);
    CHECK(p->expanded <= GRID_CELLS);
    return calls;
}

static bool
same_answer(const plan_t *a, const plan_t *b) {
    if (a->status != b->status || a->waypoint_count != b->waypoint_count || a->expanded != b->expanded || a->length_mm != b->length_mm || a->cost_mm != b->cost_mm) {
        return false;
    }
    for (uint8_t i = 0; i < a->waypoint_count; i++) {
        if (!same_point(a->waypoints[i], b->waypoints[i])) {
            return false;
        }
    }
    return true;
}

/* The smoothed route of a FOUND plan. */
static void
check_route(const grid_t *g, const plan_t *p) {
    uint8_t n = p->waypoint_count;
    double len = 0.0;

    CHECK(n >= 2u && n <= PLAN_MAX_WAYPOINTS);
    if (n < 2u || n > PLAN_MAX_WAYPOINTS) {
        return;
    }
    CHECK(same_point(p->waypoints[0], p->start));
    CHECK(same_point(p->waypoints[n - 1u], p->goal));
    for (uint8_t i = 0; i + 1u < n; i++) {
        CHECK(grid_segment_free(g, p->waypoints[i], p->waypoints[i + 1u]));
        CHECK(geom_segment_free(g, p->waypoints[i], p->waypoints[i + 1u]));
        CHECK(float_segment_free(g, p->waypoints[i], p->waypoints[i + 1u]));
        len += length(p->waypoints[i], p->waypoints[i + 1u]);
    }
    for (uint8_t i = 1; i + 1u < n; i++) {
        uint8_t col, row;
        CHECK(grid_cell_of(p->waypoints[i], &col, &row));
        CHECK(same_point(grid_center(col, row), p->waypoints[i]));
        CHECK(grid_cell_free(g, col, row));
    }
    CHECK(fabs((double) p->length_mm - len) <= 0.5 * (n - 1u) + 1e-9);
    if (n > stats.worst_waypoints) {
        stats.worst_waypoints = n;
    }
}

/* The raw grid route of a FOUND plan that is not the straight line: a real route in the graph, with the cost the plan reports. */
static double
check_raw_route(const grid_t *g, const plan_t *p) {
    int n = p->path_len;
    double cost = 0.0, len = 0.0;
    point_mm_t prev = p->start;
    int prev_col = -1, prev_row = -1;

    CHECK(n >= 1 && n <= (int) GRID_CELLS);
    for (int k = 1; k <= n; k++) {
        uint16_t packed = p->work.path[n - k];
        int col = packed & 0xff, row = packed >> 8;
        point_mm_t c = center_of(col, row);
        if (k == 1) {
            CHECK(ref_link_ok(g, p->start, col, row));
            cost += ceil(length(prev, c));
        } else {
            int dc = col - prev_col, dr = row - prev_row;
            CHECK(abs(dc) <= 1 && abs(dr) <= 1 && (dc != 0 || dr != 0));
            CHECK(ref_move_ok(g, prev_col, prev_row, dc, dr));
            cost += (dc != 0 && dr != 0) ? 71.0 : 50.0;
        }
        len += length(prev, c);
        prev = c;
        prev_col = col;
        prev_row = row;
    }
    CHECK(ref_link_ok(g, p->goal, prev_col, prev_row));
    cost += ceil(length(prev, p->goal));
    len += length(prev, p->goal);
    CHECK_EQ((long) cost, p->cost_mm);
    return len;
}

/*
 * Plan from start to goal three ways (one step per call, PLAN_STEP_EXPANSIONS,
 * and everything at once), check that the answers agree, and check the
 * answer against the reference. Returns the status.
 */
static plan_status_t
plan_and_check(const grid_t *g, point_mm_t start, point_mm_t goal) {
    static plan_t a, b, c;

    uint32_t calls = run_plan(&a, g, start, goal, PLAN_STEP_EXPANSIONS);
    (void) run_plan(&b, g, start, goal, 1u);
    (void) run_plan(&c, g, start, goal, 60000u);
    CHECK(same_answer(&a, &b));
    CHECK(same_answer(&a, &c));
    CHECK_EQ(plan_run(&b), b.status); /* already finished: nothing changes */
    plan_start(&b, g, start, goal);
    CHECK_EQ(plan_run(&b), a.status);
    CHECK(same_answer(&a, &b));

    stats.plans++;
    if (calls > stats.worst_calls) {
        stats.worst_calls = calls;
    }
    if (a.expanded > stats.worst_expanded) {
        stats.worst_expanded = a.expanded;
    }

    bool start_ok = grid_point_free(g, start), goal_ok = grid_point_free(g, goal);
    if (!start_ok || !goal_ok) {
        CHECK_EQ(a.status, start_ok ? PLAN_BAD_GOAL : PLAN_BAD_START);
        CHECK_EQ(a.waypoint_count, 0);
        stats.bad++;
        return (plan_status_t) a.status;
    }
    if (grid_segment_free(g, start, goal)) {
        CHECK_EQ(a.status, PLAN_FOUND);
        CHECK_EQ(a.waypoint_count, 2);
        CHECK_EQ(a.expanded, 0);
        check_route(g, &a);
        stats.found++;
        stats.direct++;
        return (plan_status_t) a.status;
    }

    ref_t r = ref_search(g, start, goal, false);
    CHECK_EQ(a.status, r.found ? PLAN_FOUND : PLAN_NO_PATH);
    if (a.status == PLAN_FOUND && r.found) {
        CHECK_EQ(a.cost_mm, (long) r.cost); /* the cheapest route under rule 4, exactly */
        double len = check_raw_route(g, &a);
        ref_t shortest = ref_search(g, start, goal, true);
        CHECK(shortest.found);
        /* Rounding up costs at most 1 mm on each link and 71 - 70.71 mm on each diagonal of the shortest route. */
        double allowed = 2.0 + (71.0 - 50.0 * sqrt(2.0)) * shortest.diagonals + 1e-6;
        double gap = len - shortest.cost;
        CHECK(gap >= -1e-6 && gap <= allowed);
        if (gap > stats.worst_gap) {
            stats.worst_gap = gap;
            stats.worst_gap_allowed = allowed;
        }
        check_route(g, &a);
        stats.found++;
    } else if (a.status == PLAN_NO_PATH) {
        CHECK_EQ(a.waypoint_count, 0);
        stats.no_path++;
    }
    return (plan_status_t) a.status;
}

/* A free point, or (-1, -1) if none turns up. */
static point_mm_t
random_free_point(const grid_t *g) {
    for (int i = 0; i < 2000; i++) {
        point_mm_t p = pt(rng_range(0, GEOM_BOARD_X_MM), rng_range(0, GEOM_BOARD_Y_MM));
        if (grid_point_free(g, p)) {
            return p;
        }
    }
    return pt(-1, -1);
}

/*
 * Free start and goal points, preferring a pair whose straight line is
 * blocked, so the search itself runs. False if the layout has no free point.
 */
static bool
random_pair(const grid_t *g, point_mm_t *s, point_mm_t *e) {
    for (int i = 0; i < 60; i++) {
        *s = random_free_point(g);
        *e = random_free_point(g);
        if (s->x_mm < 0 || e->x_mm < 0) {
            return false;
        }
        if (!grid_segment_free(g, *s, *e)) {
            break;
        }
    }
    return true;
}

/* ---- Planner scenarios ---------------------------------------------------------- */

static void
test_plan_scenarios(void) {
    static plan_t p;
    grid_t g;
    point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    uint8_t col, row;

    /* A plan that was never started stays idle. */
    memset(&p, 0, sizeof p);
    CHECK_EQ(plan_step(&p, PLAN_STEP_EXPANSIONS), PLAN_IDLE);
    CHECK_EQ(plan_step(&p, 0), PLAN_IDLE);

    /* Empty board: the straight line, found at once. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK_EQ(plan_and_check(&g, home, pt(800, 550)), PLAN_FOUND);
    plan_start(&p, &g, home, pt(800, 550));
    CHECK_EQ(p.status, PLAN_RUNNING);
    CHECK_EQ(plan_step(&p, 1), PLAN_FOUND);
    CHECK_EQ(p.waypoint_count, 2);
    CHECK_EQ(p.expanded, 0);
    CHECK_EQ(p.length_mm, 729);                           /* sqrt(625^2 + 375^2) = 728.9 */
    CHECK_EQ(plan_and_check(&g, home, home), PLAN_FOUND); /* already there */

    /* A block between start and goal: the route goes around it. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_add_disk(&g, 508, 381, OBSTACLE_RADIUS_MM));
    CHECK_EQ(plan_and_check(&g, pt(200, 381), pt(816, 381)), PLAN_FOUND);
    plan_start(&p, &g, pt(200, 381), pt(816, 381));
    CHECK_EQ(plan_run(&p), PLAN_FOUND);
    CHECK(p.waypoint_count >= 3u);
    CHECK(p.expanded > 0u);
    CHECK(p.length_mm > 616u);

    /* Bad start and bad goal. The start is checked first. */
    CHECK_EQ(plan_and_check(&g, pt(100, 100), pt(816, 381)), PLAN_BAD_START); /* outside the edge band */
    CHECK_EQ(plan_and_check(&g, pt(508, 300), pt(816, 381)), PLAN_BAD_START); /* inside the block's circle */
    CHECK_EQ(plan_and_check(&g, pt(200, 381), pt(900, 381)), PLAN_BAD_GOAL);
    CHECK_EQ(plan_and_check(&g, pt(200, 381), pt(600, 400)), PLAN_BAD_GOAL);
    CHECK_EQ(plan_and_check(&g, pt(0, 0), pt(600, 400)), PLAN_BAD_START);
    plan_start(&p, &g, pt(508, 381), pt(816, 381));
    CHECK_EQ(p.status, PLAN_BAD_START); /* decided in plan_start() */
    CHECK_EQ(plan_step(&p, PLAN_STEP_EXPANSIONS), PLAN_BAD_START);

    /* The goal walled in: two blocks stacked across the whole band split it into a left and a right part. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_add_disk(&g, 450, 260, OBSTACLE_RADIUS_MM));
    CHECK(grid_add_disk(&g, 450, 500, OBSTACLE_RADIUS_MM));
    CHECK_EQ(plan_and_check(&g, pt(800, 381), pt(200, 381)), PLAN_NO_PATH);
    CHECK_EQ(plan_and_check(&g, pt(200, 381), home), PLAN_FOUND);

    /*
     * Escape: the robot has just backed away from a block and stands outside
     * its circle, but in a cell whose center is inside it.
     */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_add_disk(&g, 500, 380, OBSTACLE_RADIUS_MM));
    point_mm_t backed = pt(500 - OBSTACLE_RADIUS_MM - 5, 380);
    CHECK(grid_point_free(&g, backed));
    CHECK(grid_cell_of(backed, &col, &row) && !grid_cell_free(&g, col, row));
    CHECK_EQ(plan_and_check(&g, backed, pt(760, 380)), PLAN_FOUND);

    /* A staging pose next to a block: free, but in a blocked cell. The route ends there. */
    grid_init(&g, EDGE_CLEARANCE_MM);
    CHECK(grid_add_disk(&g, 510, 380, OBSTACLE_RADIUS_MM));
    point_mm_t staging = geom_offset(pt(510, 380), 0, -STAGING_DIST_MM);
    CHECK(same_point(staging, pt(305, 380)));
    CHECK(grid_point_free(&g, staging));
    CHECK(grid_cell_of(staging, &col, &row) && !grid_cell_free(&g, col, row));
    CHECK_EQ(plan_and_check(&g, pt(800, 380), staging), PLAN_FOUND);
    CHECK_EQ(plan_and_check(&g, home, staging), PLAN_FOUND);

    /* The same block with the robot staged and the goal behind it: escape and staging at once. */
    CHECK_EQ(plan_and_check(&g, staging, pt(715, 380)), PLAN_FOUND);
}

static void
test_plan_random(void) {
    grid_t g;
    long layouts = 0;

    /* The real constants: the band of EDGE_CLEARANCE_MM and up to four blocks anywhere on the mat. */
    for (int i = 0; i < 2400; i++) {
        grid_init(&g, EDGE_CLEARANCE_MM);
        int n = rng_range(0, (int32_t) GRID_MAX_DISKS);
        for (int k = 0; k < n; k++) {
            CHECK(grid_add_disk(&g, (int16_t) rng_range(0, GEOM_BOARD_X_MM), (int16_t) rng_range(0, GEOM_BOARD_Y_MM), OBSTACLE_RADIUS_MM));
        }
        point_mm_t s, e;
        if (!random_pair(&g, &s, &e)) {
            continue;
        }
        check_lemma(&g);
        (void) plan_and_check(&g, s, e);
        layouts++;
    }
    /* Harder: any margin and radius, so the free part is bigger and the routes longer. */
    for (int i = 0; i < 1200; i++) {
        grid_init(&g, (int16_t) rng_range(0, 200));
        int n = rng_range(0, (int32_t) GRID_MAX_DISKS);
        for (int k = 0; k < n; k++) {
            CHECK(grid_add_disk(&g, (int16_t) rng_range(-100, 1116), (int16_t) rng_range(-100, 862), (int16_t) rng_range(0, 300)));
        }
        point_mm_t s, e;
        if (!random_pair(&g, &s, &e)) {
            continue;
        }
        check_lemma(&g);
        (void) plan_and_check(&g, s, e);
        if (rng() % 4u == 0u) {
            (void) plan_and_check(&g, s, random_point()); /* often a bad goal */
        }
        layouts++;
    }
    printf("  planner: %ld random layouts, %ld plans: %ld found (%ld straight), %ld no path, %ld bad start or goal\n", layouts, stats.plans, stats.found, stats.direct, stats.no_path, stats.bad);
    printf("  lemma: %ld free cells, %ld of them near a disk, %ld moves between free cells blocked by a disk\n", lemma_cells, lemma_near_cells, lemma_blocked_moves);
}

/*
 * The SRS-05 validation in simulation: ten layouts of four blocks. The robot
 * plans from HOME to every block's staging pose, STAGING_DIST_MM behind the
 * block along a push direction, with all four blocks in the grid. In
 * layouts 9 and 10 one block sits in a corner pocket that two others wall
 * off, so its staging pose has no route.
 */
typedef struct {
    int16_t x_mm;
    int16_t y_mm;
    int16_t push_deg; /* direction the block would be pushed */
} block_t;

static const block_t srs05_layouts[10][4] = {
    {{500, 700, 90}, {930, 380, 0}, {500, 60, -90}, {80, 450, 180}},     /* 1: one block near each edge */
    {{420, 680, 90}, {700, 690, 90}, {940, 300, 0}, {560, 70, -90}},     /* 2 */
    {{620, 380, 0}, {300, 720, 90}, {920, 640, 45}, {80, 500, 180}},     /* 3: one block in the middle */
    {{450, 420, 90}, {900, 200, -30}, {120, 660, 135}, {780, 720, 90}},  /* 4 */
    {{560, 300, 180}, {250, 700, 90}, {950, 500, 0}, {850, 40, -90}},    /* 5 */
    {{300, 600, 90}, {700, 260, 0}, {960, 650, 30}, {640, 740, 90}},     /* 6 */
    {{650, 560, 90}, {380, 60, -90}, {940, 260, 0}, {90, 560, 180}},     /* 7 */
    {{480, 380, -45}, {860, 720, 60}, {120, 700, 120}, {930, 160, -20}}, /* 8 */
    {{800, 300, 0}, {620, 560, 45}, {830, 745, 90}, {250, 650, 90}},     /* 9: blocks 1 and 2 wall block 3 into the back right corner */
    {{800, 462, 0}, {620, 202, -45}, {830, 17, -90}, {300, 700, 90}},    /* 10: the same in the front right corner */
};

static void
test_srs05(void) {
    static plan_t p;
    grid_t g;
    point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    int found = 0, no_path = 0, other = 0;
    uint32_t worst_calls = 0;
    uint16_t worst_expanded = 0;

    for (int layout = 0; layout < 10; layout++) {
        grid_init(&g, EDGE_CLEARANCE_MM);
        for (int k = 0; k < 4; k++) {
            CHECK(grid_add_disk(&g, srs05_layouts[layout][k].x_mm, srs05_layouts[layout][k].y_mm, OBSTACLE_RADIUS_MM));
        }
        CHECK(grid_point_free(&g, home));
        for (int k = 0; k < 4; k++) {
            const block_t *b = &srs05_layouts[layout][k];
            point_mm_t staging = geom_offset(pt(b->x_mm, b->y_mm), (int32_t) (b->push_deg * TRIG_UDEG), -STAGING_DIST_MM);
            CHECK(grid_point_free(&g, staging));
            plan_status_t s = plan_and_check(&g, home, staging);
            uint32_t calls = run_plan(&p, &g, home, staging, PLAN_STEP_EXPANSIONS);
            CHECK_EQ(p.status, s);
            worst_calls = (calls > worst_calls) ? calls : worst_calls;
            worst_expanded = (p.expanded > worst_expanded) ? p.expanded : worst_expanded;
            bool walled = layout >= 8 && k == 2;
            CHECK_EQ(s, walled ? PLAN_NO_PATH : PLAN_FOUND);
            if (s == PLAN_FOUND) {
                found++;
            } else if (s == PLAN_NO_PATH) {
                no_path++;
            } else {
                other++;
            }
            if (s != (walled ? PLAN_NO_PATH : PLAN_FOUND)) {
                printf("  layout %d block %d: staging (%d, %d) status %d\n", layout + 1, k + 1, staging.x_mm, staging.y_mm, (int) s);
            }
        }
    }
    CHECK_EQ(found, 38);
    CHECK_EQ(no_path, 2);
    CHECK_EQ(other, 0);
    printf("  SRS-05 layouts: %d found, %d no path; worst %u expansions, %u plan_step calls at budget %u\n", found, no_path, (unsigned) worst_expanded, (unsigned) worst_calls,
           (unsigned) PLAN_STEP_EXPANSIONS);
}

int
main(void) {
    test_grid_cells();
    test_grid_disks();
    test_grid_random();
    test_plan_scenarios();
    test_plan_random();
    test_srs05();
    printf("  worst case: %u expansions (of %u cells), %u plan_step calls at budget %u, %u waypoints (of %u)\n", (unsigned) stats.worst_expanded, (unsigned) GRID_CELLS, (unsigned) stats.worst_calls,
           (unsigned) PLAN_STEP_EXPANSIONS, (unsigned) stats.worst_waypoints, (unsigned) PLAN_MAX_WAYPOINTS);
    printf("  grid route length above the shortest on the same graph: worst %.2f mm (allowed %.2f)\n", stats.worst_gap, stats.worst_gap_allowed);
    printf("  sizeof(plan_t) %u, sizeof(grid_t) %u bytes on this host\n", (unsigned) sizeof(plan_t), (unsigned) sizeof(grid_t));
    return test_result("test_plan");
}
