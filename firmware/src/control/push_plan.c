#include "push_plan.h"

#include <stddef.h>

#include "trig.h"

/* The pushed block's center to the center of any other object, all along its path. */
#define BLOCK_CLEAR_MM (2 * OBJECT_RADIUS_MM + BLOCK_GAP_MM)

/*
 * A push shorter than this ends with the retreat point behind the staging
 * point: retreat lies CONTACT_DIST_MM + RETREAT_MM behind `to`, staging lies
 * STAGING_DIST_MM behind `from`. 145 + 120 - 205 = 60 mm.
 */
#define RETREAT_PAST_STAGING_MM (CONTACT_DIST_MM + RETREAT_MM - STAGING_DIST_MM)

/* The four push directions along the axes, exact. -x is +180 degrees, never -180 (see trig_wrap). */
#define HEADING_POS_X ((int32_t) 0)
#define HEADING_POS_Y ((int32_t) (TRIG_HALF_TURN / 2))
#define HEADING_NEG_X ((int32_t) TRIG_HALF_TURN)
#define HEADING_NEG_Y ((int32_t) (-TRIG_HALF_TURN / 2))

/* geom.h works on coordinates within +/-16000 mm. */
#define COORD_LIMIT_MM 16000

/*
 * A push direction: its heading, and the unit vector along it in Q14
 * (TRIG_ONE stands for 1.0). The vector holds exactly what trig_cos() and
 * trig_sin() return for the heading.
 */
typedef struct {
    int32_t heading_udeg;
    int16_t cos_q14;
    int16_t sin_q14;
} direction_t;

/*
 * The push direction from a to b. A push along an axis gets its exact
 * heading and unit vector with no trig at all, so its points need no
 * rounding. Any other direction comes from geom_bearing(), and its sine
 * and cosine are worked out once here for all four points of a segment.
 */
static direction_t
push_direction(point_mm_t a, point_mm_t b) {
    direction_t d;

    if (a.y_mm == b.y_mm) {
        bool forward = b.x_mm >= a.x_mm;
        d.heading_udeg = forward ? HEADING_POS_X : HEADING_NEG_X;
        d.cos_q14 = forward ? TRIG_ONE : -TRIG_ONE;
        d.sin_q14 = 0;
    } else if (a.x_mm == b.x_mm) {
        bool forward = b.y_mm > a.y_mm;
        d.heading_udeg = forward ? HEADING_POS_Y : HEADING_NEG_Y;
        d.cos_q14 = 0;
        d.sin_q14 = forward ? TRIG_ONE : -TRIG_ONE;
    } else {
        d.heading_udeg = geom_bearing(a, b);
        d.cos_q14 = trig_cos(d.heading_udeg);
        d.sin_q14 = trig_sin(d.heading_udeg);
    }
    return d;
}

/* v / TRIG_ONE, rounded half away from zero the way geom_offset() rounds. The shifts only ever see values that are not negative. */
static int16_t
round_q14(int32_t v) {
    if (v >= 0) {
        return (int16_t) ((v + TRIG_ONE / 2) >> 14);
    }
    return (int16_t) -((-v + TRIG_ONE / 2) >> 14);
}

/*
 * The point d_mm from p along direction d, with the same arithmetic as
 * geom_offset(p, d->heading_udeg, d_mm) and so the same point to the
 * millimeter (test_push.c checks every one). Calling geom_offset() itself
 * would work out the sine and cosine again for every point, about 2500
 * cycles each on the AVR. p is on the board and |d_mm| is at most 265, so
 * the result fits.
 */
static point_mm_t
offset(point_mm_t p, const direction_t *d, int16_t d_mm) {
    int16_t dx = round_q14((int32_t) d_mm * d->cos_q14);
    int16_t dy = round_q14((int32_t) d_mm * d->sin_q14);
    return geom_point((int16_t) (p.x_mm + dx), (int16_t) (p.y_mm + dy));
}

/*
 * How far v lies outside the range between ends a and b, which may come in
 * either order, or 0 inside it. The ends are on the board or at most 265 mm
 * off it, and |v| is at most COORD_LIMIT_MM, so the result fits.
 */
static int16_t
outside_range(int16_t v, int16_t a, int16_t b) {
    int16_t lo = (a < b) ? a : b;
    int16_t hi = (a < b) ? b : a;

    if (v < lo) {
        return (int16_t) (lo - v);
    }
    if (v > hi) {
        return (int16_t) (v - hi);
    }
    return 0;
}

/*
 * True if every point of the segment a-b is at least r_mm from c. This is
 * the same answer as geom_segment_clear_of_disk(), with touching counted as
 * clear, but much cheaper in most cases.
 *
 * The segment lies inside the box with sides along the axes that its two
 * ends span, so if c is at least r_mm from that box, the segment is clear.
 * For a segment along an axis the box is the segment itself, so the box
 * distance is the exact answer either way. That settles every segment of
 * the L shapes. Only a diagonal segment that passes near c needs the full
 * test, which takes about 3000 cycles on the AVR.
 */
static bool
segment_clear(point_mm_t a, point_mm_t b, point_mm_t c, int16_t r_mm) {
    int16_t dx = outside_range(c.x_mm, a.x_mm, b.x_mm);
    int16_t dy = outside_range(c.y_mm, a.y_mm, b.y_mm);

    if (dx >= r_mm || dy >= r_mm) {
        return true; /* far enough along one axis alone */
    }
    if ((int32_t) dx * dx + (int32_t) dy * dy >= (int32_t) r_mm * r_mm) {
        return true;
    }
    if (a.x_mm == b.x_mm || a.y_mm == b.y_mm) {
        return false; /* the box is the segment, so it really comes closer than r_mm */
    }

    disk_t disk;
    disk.x_mm = c.x_mm;
    disk.y_mm = c.y_mm;
    disk.r_mm = r_mm;
    return geom_segment_clear_of_disk(a, b, &disk);
}

/* True if the segment a-b keeps at least r_mm from the center of every other object. */
static bool
clear_of_others(point_mm_t a, point_mm_t b, int16_t r_mm, const point_mm_t *others, uint8_t n) {
    for (uint8_t i = 0; i < n; i++) {
        if (!segment_clear(a, b, others[i], r_mm)) {
            return false;
        }
    }
    return true;
}

/*
 * Fill in the segment that pushes the block from `from` to `to`, and return
 * whether it is feasible by the rules at the top of push_plan.h. Both points
 * are on the board and at least PUSH_MIN_MM apart.
 */
static bool
make_segment(point_mm_t from, point_mm_t to, const point_mm_t *others, uint8_t n, push_segment_t *s) {
    direction_t d = push_direction(from, to);

    s->from = from;
    s->to = to;
    s->heading_udeg = d.heading_udeg;
    s->length_mm = (int16_t) geom_dist(from, to); /* at most the board diagonal, 1270 mm */
    s->staging = offset(from, &d, -STAGING_DIST_MM);
    s->contact = offset(from, &d, -CONTACT_DIST_MM);
    s->finish = offset(to, &d, -CONTACT_DIST_MM);
    /* Measured from `to` and not from finish, so the rounding of finish does not add to its own. */
    s->retreat = offset(to, &d, -(CONTACT_DIST_MM + RETREAT_MM));

    /* The block stays on the board. Both ends decide, because the board shrunk by the margin is convex. */
    if (!geom_segment_inside_board(from, to, BLOCK_EDGE_MARGIN_MM)) {
        return false;
    }

    /* The robot keeps its distance from every edge at each of its points, and so also on the lines between them. */
    if (!geom_point_inside_board(s->staging, EDGE_CLEARANCE_MM) || !geom_point_inside_board(s->contact, EDGE_CLEARANCE_MM) || !geom_point_inside_board(s->finish, EDGE_CLEARANCE_MM) ||
        !geom_point_inside_board(s->retreat, EDGE_CLEARANCE_MM)) {
        return false;
    }

    /*
     * The robot drives from staging through contact to finish, then backs
     * off to retreat. So it sweeps the push line from the farther back of
     * staging and retreat up to finish. The length decides which one that
     * is, rather than the rounded points, which could disagree by a
     * millimeter where the two nearly coincide.
     */
    point_mm_t back = (s->length_mm < RETREAT_PAST_STAGING_MM) ? s->retreat : s->staging;
    if (!clear_of_others(back, s->finish, OBSTACLE_RADIUS_MM, others, n)) {
        return false;
    }

    /* The block slides past the other objects without touching them. */
    return clear_of_others(from, to, BLOCK_CLEAR_MM, others, n);
}

/*
 * Build the candidate that pushes the block through stops[0], stops[1], ...
 * up to stops[segments], and return whether every one of its segments is
 * feasible. When it is not, *p is left half filled and must be dropped.
 */
static bool
make_plan(push_kind_t kind, const point_mm_t *stops, uint8_t segments, point_mm_t robot, const point_mm_t *others, uint8_t n, push_plan_t *p) {
    p->kind = (uint8_t) kind;
    p->count = segments;
    p->cost_mm = 0;

    for (uint8_t i = 0; i < segments; i++) {
        push_segment_t *s = &p->seg[i];

        if (!make_segment(stops[i], stops[i + 1u], others, n, s)) {
            return false;
        }
        /* The drive to this staging point: from the robot, or around the block from the last retreat point. */
        if (i == 0u) {
            p->cost_mm += geom_dist(robot, s->staging);
        } else {
            p->cost_mm += REPOSITION_COST_MM + geom_dist(p->seg[i - 1u].retreat, s->staging);
        }
        p->cost_mm += s->length_mm;
    }
    return true;
}

/*
 * Add candidate c to out[0 .. *count - 1], which stays sorted by cost. It
 * goes after every candidate that costs the same, and push_plan() makes the
 * candidates in the order DIRECT, X_THEN_Y, Y_THEN_X, so a tie keeps that
 * order. push_plan() makes at most one candidate of each kind, so the list
 * never holds more than PUSH_MAX_CANDIDATES.
 */
static void
insert_by_cost(push_plan_t *out, uint8_t *count, const push_plan_t *c) {
    uint8_t i = *count;

    while (i > 0u && out[i - 1u].cost_mm > c->cost_mm) {
        out[i] = out[i - 1u];
        i--;
    }
    out[i] = *c;
    (*count)++;
}

static int16_t
clamp_coord(int16_t v) {
    if (v > COORD_LIMIT_MM) {
        return COORD_LIMIT_MM;
    }
    if (v < -COORD_LIMIT_MM) {
        return -COORD_LIMIT_MM;
    }
    return v;
}

/*
 * The robot and the other objects can sit anywhere as far as their types
 * go. Pulling a point that lies beyond +/-16000 mm in to that limit keeps
 * the geometry inside its range. Such a point is still more than 14 m from
 * anything on the mat, so an object there blocks nothing either way. A
 * robot there does change the answer a little: its costs are measured from
 * the pulled-in point, which can reorder the candidates.
 */
static point_mm_t
clamp_point(point_mm_t p) {
    return geom_point(clamp_coord(p.x_mm), clamp_coord(p.y_mm));
}

push_result_t
push_plan(const push_world_t *w, point_mm_t robot, point_mm_t block, point_mm_t target, push_plan_t out[PUSH_MAX_CANDIDATES], uint8_t *count) {
    point_mm_t others[PUSH_MAX_OTHERS];
    uint8_t n = 0;

    *count = 0;
    if (!geom_point_inside_board(block, 0)) {
        return PUSH_BLOCK_OFF_BOARD;
    }
    if (!geom_point_inside_board(target, BLOCK_EDGE_MARGIN_MM)) {
        return PUSH_TARGET_OFF_BOARD;
    }
    if (geom_dist2(block, target) < (int32_t) PUSH_MIN_MM * PUSH_MIN_MM) {
        return PUSH_ALREADY_THERE;
    }

    if (w != NULL) {
        n = (w->other_count < PUSH_MAX_OTHERS) ? w->other_count : (uint8_t) PUSH_MAX_OTHERS;
        for (uint8_t i = 0; i < n; i++) {
            others[i] = clamp_point(w->others[i]);
        }
    }
    robot = clamp_point(robot);

    push_plan_t c;
    point_mm_t stops[3];

    stops[0] = block;
    stops[1] = target;
    if (make_plan(PUSH_DIRECT, stops, 1u, robot, others, n, &c)) {
        insert_by_cost(out, count, &c);
    }

    /* The legs of an L are as long as the offsets along x and y. If one is too short, the L is just the direct push. */
    int16_t dx = (int16_t) (target.x_mm - block.x_mm); /* both are on the board, so this fits */
    int16_t dy = (int16_t) (target.y_mm - block.y_mm);
    if (dx < 0) {
        dx = (int16_t) -dx;
    }
    if (dy < 0) {
        dy = (int16_t) -dy;
    }
    if (dx >= PUSH_MIN_MM && dy >= PUSH_MIN_MM) {
        stops[1] = geom_point(target.x_mm, block.y_mm); /* the corner of the L */
        stops[2] = target;
        if (make_plan(PUSH_X_THEN_Y, stops, 2u, robot, others, n, &c)) {
            insert_by_cost(out, count, &c);
        }
        stops[1] = geom_point(block.x_mm, target.y_mm);
        if (make_plan(PUSH_Y_THEN_X, stops, 2u, robot, others, n, &c)) {
            insert_by_cost(out, count, &c);
        }
    }

    return (*count > 0u) ? PUSH_OK : PUSH_NO_SIDE;
}
