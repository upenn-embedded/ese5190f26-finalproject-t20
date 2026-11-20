#include "grid.h"

#include <string.h>

/*
 * Cell i = row * GRID_COLS + col is bit i % 8 of byte i / 8. The masks come
 * from a table because the AVR shifts by one bit per instruction.
 */
static const uint8_t bit_mask[8] = {0x01u, 0x02u, 0x04u, 0x08u, 0x10u, 0x20u, 0x40u, 0x80u};

static uint16_t
cell_index(uint8_t col, uint8_t row) {
    return (uint16_t) ((uint16_t) row * GRID_COLS + col);
}

static bool
bit_is_set(const grid_t *g, uint16_t i) {
    return (g->blocked[i >> 3] & bit_mask[i & 7u]) != 0u;
}

/* The center coordinate of column or row i, in mm. */
static int16_t
center_mm(uint8_t i) {
    return (int16_t) ((int16_t) i * GRID_CELL_MM + GRID_CELL_MM / 2);
}

/*
 * The run of columns (or rows) 0..count-1 whose center lies in lo..hi.
 * Centers grow with the index, so these indices form a single run, which
 * is returned in first..last. Returns false if there is none.
 */
static bool
center_run(int16_t lo, int16_t hi, uint8_t count, uint8_t *first, uint8_t *last) {
    bool any = false;
    int16_t c = center_mm(0);

    for (uint8_t i = 0; i < count; i++, c = (int16_t) (c + GRID_CELL_MM)) {
        if (c >= lo && c <= hi) {
            if (!any) {
                *first = i;
                any = true;
            }
            *last = i;
        }
    }
    return any;
}

/*
 * p is at least the radius away from the disk center. The same answer as
 * geom_point_clear_of_disk(), with 16 bit differences, which keeps the
 * products cheap on the AVR. p must be a point on the board or a cell
 * center (0..1025 mm). With the disk limits of grid_add_disk() the
 * differences then stay within +/-17100, so they fit in 16 bits.
 */
static bool
point_clear(point_mm_t p, const disk_t *d) {
    int16_t dx = (int16_t) (p.x_mm - d->x_mm);
    int16_t dy = (int16_t) (p.y_mm - d->y_mm);
    return (int32_t) dx * dx + (int32_t) dy * dy >= (int32_t) d->r_mm * d->r_mm;
}

void
grid_init(grid_t *g, int16_t edge_mm) {
    int16_t edge = (edge_mm < 0) ? 0 : edge_mm; /* the robot center can never be off the board */

    g->edge_mm = edge;
    g->disk_count = 0;

    /*
     * Start with every cell blocked, then free the cells whose center lies
     * inside the edge band. The band is a rectangle, so a center is inside
     * exactly when its x and its y both are, which is what
     * geom_point_inside_board() checks. Those cells form a block of columns
     * and rows. A center that lies off the board is outside every band, so
     * it stays blocked.
     */
    memset(g->blocked, 0xff, sizeof g->blocked);

    uint8_t col_lo, col_hi, row_lo, row_hi;
    if (!center_run(edge, (int16_t) (GEOM_BOARD_X_MM - edge), GRID_COLS, &col_lo, &col_hi) || !center_run(edge, (int16_t) (GEOM_BOARD_Y_MM - edge), GRID_ROWS, &row_lo, &row_hi)) {
        return; /* a margin wider than half the board leaves nothing free */
    }
    for (uint8_t row = row_lo; row <= row_hi; row++) {
        /* Walk the row's bits with a byte pointer and a mask, one cell at a time. */
        uint16_t i = cell_index(col_lo, row);
        uint8_t *byte = &g->blocked[i >> 3];
        uint8_t mask = bit_mask[i & 7u];
        for (uint8_t col = col_lo; col <= col_hi; col++) {
            *byte &= (uint8_t) ~mask;
            mask = (uint8_t) (mask << 1);
            if (mask == 0u) {
                mask = 1u;
                byte++;
            }
        }
    }
}

bool
grid_add_disk(grid_t *g, int16_t x_mm, int16_t y_mm, int16_t r_mm) {
    if (g->disk_count >= GRID_MAX_DISKS) {
        return false;
    }
    if (x_mm < -GRID_COORD_LIMIT_MM || x_mm > GRID_COORD_LIMIT_MM || y_mm < -GRID_COORD_LIMIT_MM || y_mm > GRID_COORD_LIMIT_MM || r_mm < 0 || r_mm > GRID_COORD_LIMIT_MM) {
        return false;
    }

    disk_t *d = &g->disks[g->disk_count];
    d->x_mm = x_mm;
    d->y_mm = y_mm;
    d->r_mm = r_mm;
    g->disk_count++;

    /*
     * Block every cell whose center lies strictly inside the disk, which is
     * the test point_clear() makes: dx^2 + dy^2 < r^2. Such a center lies
     * within r of the disk center in x and in y, so only that run of
     * columns and rows needs a look. The limits keep x - r and x + r
     * within 16 bits. dx^2 is worked out once per column.
     */
    uint8_t col_lo, col_hi, row_lo, row_hi;
    if (!center_run((int16_t) (x_mm - r_mm), (int16_t) (x_mm + r_mm), GRID_COLS, &col_lo, &col_hi) || !center_run((int16_t) (y_mm - r_mm), (int16_t) (y_mm + r_mm), GRID_ROWS, &row_lo, &row_hi)) {
        return true; /* the disk covers no cell center */
    }
    int32_t dx2[GRID_COLS];
    for (uint8_t col = col_lo; col <= col_hi; col++) {
        int16_t dx = (int16_t) (center_mm(col) - x_mm);
        dx2[col] = (int32_t) dx * dx;
    }
    int32_t r2 = (int32_t) r_mm * r_mm;
    for (uint8_t row = row_lo; row <= row_hi; row++) {
        int16_t dy = (int16_t) (center_mm(row) - y_mm);
        int32_t rest = r2 - (int32_t) dy * dy; /* a center in this row is inside when dx^2 < rest */
        if (rest <= 0) {
            continue;
        }
        uint16_t i = cell_index(col_lo, row);
        uint8_t *byte = &g->blocked[i >> 3];
        uint8_t mask = bit_mask[i & 7u];
        for (uint8_t col = col_lo; col <= col_hi; col++) {
            if (dx2[col] < rest) {
                *byte |= mask;
            }
            mask = (uint8_t) (mask << 1);
            if (mask == 0u) {
                mask = 1u;
                byte++;
            }
        }
    }
    return true;
}

bool
grid_point_free(const grid_t *g, point_mm_t p) {
    if (!geom_point_inside_board(p, g->edge_mm)) {
        return false;
    }
    for (uint8_t i = 0; i < g->disk_count; i++) {
        if (!point_clear(p, &g->disks[i])) {
            return false;
        }
    }
    return true;
}

/* A segment prepared once for the tests against every disk. */
typedef struct {
    point_mm_t a;
    point_mm_t b;
    int16_t dx; /* b - a */
    int16_t dy;
    int32_t len2; /* |b - a|^2 */
    int16_t lo_x; /* bounding box */
    int16_t hi_x;
    int16_t lo_y;
    int16_t hi_y;
} span_t;

static span_t
span_make(point_mm_t a, point_mm_t b) {
    span_t s;
    s.a = a;
    s.b = b;
    s.dx = (int16_t) (b.x_mm - a.x_mm);
    s.dy = (int16_t) (b.y_mm - a.y_mm);
    s.len2 = (int32_t) s.dx * s.dx + (int32_t) s.dy * s.dy;
    s.lo_x = (a.x_mm < b.x_mm) ? a.x_mm : b.x_mm;
    s.hi_x = (a.x_mm < b.x_mm) ? b.x_mm : a.x_mm;
    s.lo_y = (a.y_mm < b.y_mm) ? a.y_mm : b.y_mm;
    s.hi_y = (a.y_mm < b.y_mm) ? b.y_mm : a.y_mm;
    return s;
}

/*
 * Every point of the segment is at least the radius away from the disk
 * center. Exact, and the same answer as geom_segment_clear_of_disk(), but
 * that one needs 64 bit products for every case, which take about 0.1 ms
 * on the AVR. Here most cases are settled with 16 x 16 bit products.
 *
 * Both ends of the segment must lie on the board, which grid_segment_free()
 * has checked. With the disk limits of grid_add_disk() every difference
 * then fits in 16 bits and every sum below fits in 32 bits.
 */
static bool
segment_clear(const span_t *s, const disk_t *d) {
    /*
     * A disk that lies beyond the segment's bounding box by at least its
     * radius, in x or in y, cannot reach any point of the segment. This
     * settles most disks without a multiplication.
     */
    if (d->x_mm + d->r_mm <= s->lo_x || d->x_mm - d->r_mm >= s->hi_x || d->y_mm + d->r_mm <= s->lo_y || d->y_mm - d->r_mm >= s->hi_y) {
        return true;
    }

    /* u runs from a to the center, and dot / len2 is where the center projects onto the segment. */
    int16_t ux = (int16_t) (d->x_mm - s->a.x_mm);
    int16_t uy = (int16_t) (d->y_mm - s->a.y_mm);
    int32_t r2 = (int32_t) d->r_mm * d->r_mm;
    int32_t dot = (int32_t) s->dx * ux + (int32_t) s->dy * uy;

    if (dot <= 0) {
        /* The point of the segment closest to the center is a. This includes a segment of zero length. */
        return (int32_t) ux * ux + (int32_t) uy * uy >= r2;
    }
    if (dot >= s->len2) {
        /* The closest point is b. */
        int16_t wx = (int16_t) (d->x_mm - s->b.x_mm);
        int16_t wy = (int16_t) (d->y_mm - s->b.y_mm);
        return (int32_t) wx * wx + (int32_t) wy * wy >= r2;
    }

    /*
     * The closest point lies inside the segment. By Pythagoras its squared
     * distance from the center is |u|^2 - dot^2 / len2, so the segment is
     * clear exactly when room * len2 >= dot^2, with room = |u|^2 - r^2.
     *   room < 0      a itself lies inside the disk.
     *   room >= len2  clear, because 0 < dot < len2 gives dot^2 < room * len2.
     *   otherwise     compare the products. Both are below len2^2, so 32 bits
     *                 are enough while len2 fits in 16 bits (a segment up to
     *                 255 mm long, which covers every grid move), and 64 bits
     *                 are needed only for a long segment that passes close.
     */
    int32_t room = (int32_t) ux * ux + (int32_t) uy * uy - r2;
    if (room < 0) {
        return false;
    }
    if (room >= s->len2) {
        return true;
    }
    if (s->len2 <= (int32_t) UINT16_MAX) {
        return (uint32_t) (uint16_t) room * (uint16_t) s->len2 >= (uint32_t) (uint16_t) dot * (uint16_t) dot;
    }
    return (int64_t) room * s->len2 >= (int64_t) dot * dot;
}

bool
grid_segment_free(const grid_t *g, point_mm_t a, point_mm_t b) {
    /* The band shrunk by the margin is convex, so both ends inside means the whole segment is. */
    if (!geom_segment_inside_board(a, b, g->edge_mm)) {
        return false;
    }

    span_t s = span_make(a, b);
    for (uint8_t i = 0; i < g->disk_count; i++) {
        if (!segment_clear(&s, &g->disks[i])) {
            return false;
        }
    }
    return true;
}

bool
grid_cell_free(const grid_t *g, uint8_t col, uint8_t row) {
    if (col >= GRID_COLS || row >= GRID_ROWS) {
        return false;
    }
    return !bit_is_set(g, cell_index(col, row));
}

bool
grid_cell_of(point_mm_t p, uint8_t *col, uint8_t *row) {
    if (p.x_mm < 0 || p.y_mm < 0 || p.x_mm > GEOM_BOARD_X_MM || p.y_mm > GEOM_BOARD_Y_MM) {
        return false;
    }
    *col = (uint8_t) (p.x_mm / GRID_CELL_MM);
    *row = (uint8_t) (p.y_mm / GRID_CELL_MM);
    return true;
}

point_mm_t
grid_center(uint8_t col, uint8_t row) {
    return geom_point(center_mm(col), center_mm(row));
}

uint32_t
grid_row_mask(const grid_t *g, uint8_t row) {
    uint32_t mask = 0;

    for (uint8_t col = 0; col < GRID_COLS; col++) {
        if (!grid_cell_free(g, col, row)) {
            mask |= (uint32_t) 1u << col;
        }
    }
    return mask;
}
