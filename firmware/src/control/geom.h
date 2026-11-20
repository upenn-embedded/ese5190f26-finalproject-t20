/*
 * geom.h - points, poses and the exact geometry tests the planners share.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * Board frame (README 5.1): the origin is the front left corner of the mat,
 * x points right and y points toward the back, in whole millimeters. The
 * odometry keeps a finer pose in micrometers. Headings are microdegrees,
 * counterclockwise from +x seen from above (see trig.h).
 *
 * Every function accepts coordinates between -16000 and +16000 mm, which
 * keeps all squared distances inside int32.
 */
#ifndef GEOM_H
#define GEOM_H

#include <stdbool.h>
#include <stdint.h>

#define GEOM_BOARD_X_MM 1016 /* the mat, the same numbers as in packet.h */
#define GEOM_BOARD_Y_MM 762

typedef struct {
    int16_t x_mm;
    int16_t y_mm;
} point_mm_t;

/* Where the robot is: the midpoint between its wheels, and the way it faces. */
typedef struct {
    int32_t x_um;
    int32_t y_um;
    int32_t th_udeg; /* always wrapped to (-180, +180] degrees */
} pose_t;

/* A circle the robot center has to stay out of. */
typedef struct {
    int16_t x_mm;
    int16_t y_mm;
    int16_t r_mm;
} disk_t;

point_mm_t geom_point(int16_t x_mm, int16_t y_mm);

/* A pose at a point in millimeters, with the heading wrapped. */
pose_t geom_pose(int16_t x_mm, int16_t y_mm, int32_t th_udeg);

/* The position of a pose, rounded to the nearest millimeter. */
point_mm_t geom_pose_point(const pose_t *p);

/* Squared distance in mm^2, and the distance itself rounded down. */
int32_t geom_dist2(point_mm_t a, point_mm_t b);
int32_t geom_dist(point_mm_t a, point_mm_t b);

/* Squared distance from p to the segment a-b, mm^2, rounded. A segment of zero length is the point a. */
int32_t geom_dist2_point_segment(point_mm_t p, point_mm_t a, point_mm_t b);

/* True if every point of the segment a-b (or the point p) is at least d->r_mm from the disk center. Exact, and touching counts as clear. */
bool geom_segment_clear_of_disk(point_mm_t a, point_mm_t b, const disk_t *d);
bool geom_point_clear_of_disk(point_mm_t p, const disk_t *d);

/*
 * True if p lies at least margin_mm inside every edge of the board. For a
 * segment both ends decide, because the board shrunk by the margin is convex.
 */
bool geom_point_inside_board(point_mm_t p, int16_t margin_mm);
bool geom_segment_inside_board(point_mm_t a, point_mm_t b, int16_t margin_mm);

/* Direction from a to b in microdegrees. 0 if the points are the same. */
int32_t geom_bearing(point_mm_t a, point_mm_t b);

/* The point d_mm from p along the heading th_udeg, rounded to the nearest mm. A negative d_mm goes backward. */
point_mm_t geom_offset(point_mm_t p, int32_t th_udeg, int16_t d_mm);

#endif
