/*
 * grid.h - the occupancy grid the route planner searches (SRS-05).
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * The mat is cut into square cells of GRID_CELL_MM (50 mm), in the board
 * frame of geom.h. Cell (col, row) covers x from col * 50 to col * 50 + 49
 * and y from row * 50 to row * 50 + 49, so row 0 lies along the front edge.
 * The last column and the last row stick out past the board.
 *
 * Every limit is for the robot center. It has to stay edge_mm inside every
 * board edge (the edge band) and outside a keep-out circle (a disk) around
 * every object. A disk already includes the robot's own size, so the radius
 * for a block is OBSTACLE_RADIUS_MM.
 *
 * Why so few cells are blocked: the mat is small for this robot. The free
 * region is only about 696 x 442 mm, and one block keeps a 380 mm wide
 * circle out of it. A grid that blocks every cell a circle touches closes
 * every way around a block. So a cell is blocked only when its center is
 * not free, and the planner checks every move exactly with
 * grid_segment_free(). A route through free cells is then still provably
 * clear, without wasting space.
 *
 * Coordinates are whole millimeters. Disk centers must lie within
 * +/-GRID_COORD_LIMIT_MM and radii within 0..GRID_COORD_LIMIT_MM, the range
 * the geometry is written for. grid_add_disk() refuses anything else.
 *
 * Timing on the AVR at 24 MHz, measured in the MPLAB simulator with the
 * real constants (EDGE_CLEARANCE_MM and OBSTACLE_RADIUS_MM): grid_init()
 * takes up to 0.12 ms (0.22 ms with no edge band) and grid_add_disk() up
 * to 0.18 ms. Call them in separate passes of the main loop, not all in
 * one. grid_point_free() takes up to 0.04 ms and grid_segment_free() up to
 * 0.16 ms (a long line that passes close to all four disks).
 */
#ifndef GRID_H
#define GRID_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"
#include "geom.h"

#define GRID_COLS      ((GEOM_BOARD_X_MM + GRID_CELL_MM - 1) / GRID_CELL_MM) /* 21 */
#define GRID_ROWS      ((GEOM_BOARD_Y_MM + GRID_CELL_MM - 1) / GRID_CELL_MM) /* 16 */
#define GRID_CELLS     (GRID_COLS * GRID_ROWS)                               /* 336 */
#define GRID_MAX_DISKS (MISSION_MAX_OBSTACLES + 1u)                          /* the block being pushed plus the others */

#define GRID_COORD_LIMIT_MM 16000 /* the range geom.h is written for */

#if GRID_COLS > 32
#error "grid_row_mask() needs every column of a row to fit in 32 bits"
#endif

typedef struct {
    uint8_t blocked[(GRID_CELLS + 7u) / 8u]; /* bit set = the cell's center is not free; cell i = row * GRID_COLS + col is bit i % 8 of byte i / 8 */
    disk_t disks[GRID_MAX_DISKS];            /* keep-out circles for the robot center */
    uint8_t disk_count;
    int16_t edge_mm; /* robot center to every board edge */
} grid_t;

/* No disks, and every cell whose center lies outside the edge band blocked. A negative edge_mm counts as 0. */
void grid_init(grid_t *g, int16_t edge_mm);

/*
 * Add a keep-out circle and block every cell whose center lies inside it.
 * Returns false and changes nothing when the grid already holds
 * GRID_MAX_DISKS disks or the disk is outside the supported range. Disks
 * are never removed: when objects move, the caller starts again from
 * grid_init().
 */
bool grid_add_disk(grid_t *g, int16_t x_mm, int16_t y_mm, int16_t r_mm);

/* Exact: p lies inside the edge band and clear of every disk. Touching a limit counts as free. */
bool grid_point_free(const grid_t *g, point_mm_t p);

/* Exact, for every point of the segment a-b. The same as checking the band with geom_segment_inside_board() and every disk with geom_segment_clear_of_disk(), only faster. */
bool grid_segment_free(const grid_t *g, point_mm_t a, point_mm_t b);

/* From the bits. A cell outside the grid is not free. */
bool grid_cell_free(const grid_t *g, uint8_t col, uint8_t row);

/* The cell that holds p. Returns false, and leaves col and row alone, when p is off the board. */
bool grid_cell_of(point_mm_t p, uint8_t *col, uint8_t *row);

/* The center of a cell: col * GRID_CELL_MM + GRID_CELL_MM / 2, and the same for the row. */
point_mm_t grid_center(uint8_t col, uint8_t row);

/* Bit c set = cell (c, row) blocked. A row outside the grid comes back with every column blocked. */
uint32_t grid_row_mask(const grid_t *g, uint8_t row);

#endif
