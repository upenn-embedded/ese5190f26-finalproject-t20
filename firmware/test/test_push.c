/*
 * test_push.c - the laptop test harness for the push planner in push_plan.c.
 *
 *   - Hand-worked layouts, with every point and cost worked out on paper.
 *   - A property test over random layouts. Every answer must equal, to the
 *     millimeter, a plain second implementation of the rules that calls
 *     geom_offset() and geom_segment_clear_of_disk() the way the spec says,
 *     because push_plan.c takes shortcuts around both that must not change
 *     any result. Every plan is also checked against independent floating
 *     point geometry, which must agree except within 1 mm of a limit, where
 *     whole-millimeter rounding can decide.
 *   - A replay that slides the block and the robot along every plan in 1 mm
 *     steps and measures how close they come to the edges and the others.
 *   - How many random (block, target) pairs the L shapes rescue.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "geom.h"
#include "push_plan.h"
#include "test.h"
#include "trig.h"

static const double PI = 3.14159265358979323846;

#define BLOCK_CLEAR_MM (2 * OBJECT_RADIUS_MM + BLOCK_GAP_MM) /* a pushed block's center to any other object's center */
#define LIMIT_MM       16000                                 /* geom.h's coordinate range, which the planner clamps to */

/*
 * Whole-millimeter rounding. Each robot point of a plan is rounded to the
 * nearest millimeter, so it lies within 0.5 mm per axis of the exact point,
 * plus the Q14 trig error (2 counts of 16384 over 265 mm, 0.03 mm) and the
 * heading error of a diagonal push (0.005 degrees over 265 mm, 0.02 mm).
 * That is within 0.79 mm of the exact point, so a rule about the robot can
 * only come out differently from exact geometry within 1 mm of its limit.
 */
#define ROUNDING_BAND_MM 1.0

/*
 * The replay moves the robot through the plan's own rounded points, while
 * the planner checked the sweep between two of them. A third point lies
 * within two roundings (2 x 0.79 mm) of that checked line.
 */
#define REPLAY_ALLOWANCE_MM 1.6

/* The block's path has whole-millimeter ends on both sides, so only an exact tie can differ, by double rounding. */
#define EXACT_MM 1e-6

/* ---- Helpers ------------------------------------------------------------------- */

/* A fixed pseudo-random sequence (xorshift), so every run checks the same cases. */
static uint32_t rng_state = 20261120u;

static uint32_t
rng(void) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

static int
rng_range(int lo, int hi) {
    return lo + (int) (rng() % (uint32_t) (hi - lo + 1));
}

static point_mm_t
pt(int x, int y) {
    return geom_point((int16_t) x, (int16_t) y);
}

static bool
same_point(point_mm_t a, point_mm_t b) {
    return a.x_mm == b.x_mm && a.y_mm == b.y_mm;
}

static bool
same_segment(const push_segment_t *a, const push_segment_t *b) {
    return same_point(a->from, b->from) && same_point(a->to, b->to) && a->heading_udeg == b->heading_udeg && same_point(a->staging, b->staging) && same_point(a->contact, b->contact) &&
           same_point(a->finish, b->finish) && same_point(a->retreat, b->retreat) && a->length_mm == b->length_mm;
}

static bool
same_plan(const push_plan_t *a, const push_plan_t *b) {
    if (a->count != b->count || a->kind != b->kind || a->cost_mm != b->cost_mm || a->count < 1u || a->count > PUSH_MAX_SEGMENTS) {
        return false;
    }
    for (uint8_t i = 0; i < a->count; i++) {
        if (!same_segment(&a->seg[i], &b->seg[i])) {
            return false;
        }
    }
    return true;
}

static int16_t
clamp_coord(int16_t v) {
    if (v > LIMIT_MM) {
        return LIMIT_MM;
    }
    if (v < -LIMIT_MM) {
        return -LIMIT_MM;
    }
    return v;
}

static point_mm_t
clamp_point(point_mm_t p) {
    return geom_point(clamp_coord(p.x_mm), clamp_coord(p.y_mm));
}

/* The others the planner looks at: the first PUSH_MAX_OTHERS of them, and none for a NULL world. */
static int
others_of(const push_world_t *w, point_mm_t out[PUSH_MAX_OTHERS]) {
    int n = 0;

    if (w != NULL) {
        n = (w->other_count < PUSH_MAX_OTHERS) ? w->other_count : (int) PUSH_MAX_OTHERS;
        for (int i = 0; i < n; i++) {
            out[i] = w->others[i];
        }
    }
    return n;
}

/*
 * The block's stops for a kind, as the spec defines them. Returns the number
 * of segments, or 0 when the kind is no candidate at all.
 */
static int
kind_stops(int kind, point_mm_t block, point_mm_t target, point_mm_t stops[3]) {
    stops[0] = block;
    if (kind == PUSH_DIRECT) {
        stops[1] = target;
        return 1;
    }
    if (abs(target.x_mm - block.x_mm) < PUSH_MIN_MM || abs(target.y_mm - block.y_mm) < PUSH_MIN_MM) {
        return 0; /* an L with a leg under PUSH_MIN_MM is the same as DIRECT */
    }
    stops[1] = (kind == PUSH_X_THEN_Y) ? pt(target.x_mm, block.y_mm) : pt(block.x_mm, target.y_mm);
    stops[2] = target;
    return 2;
}

/* ---- A plain second implementation of the rules, with the geom.h calls the spec names ---- */

static int32_t
oracle_heading(point_mm_t a, point_mm_t b) {
    if (a.y_mm == b.y_mm) {
        return (b.x_mm >= a.x_mm) ? (int32_t) 0 : (int32_t) 180000000;
    }
    if (a.x_mm == b.x_mm) {
        return (b.y_mm > a.y_mm) ? (int32_t) 90000000 : (int32_t) -90000000;
    }
    return geom_bearing(a, b);
}

static bool
oracle_segment(point_mm_t from, point_mm_t to, const point_mm_t *others, int n, push_segment_t *s) {
    int32_t h = oracle_heading(from, to);
    bool ok;

    s->from = from;
    s->to = to;
    s->heading_udeg = h;
    s->length_mm = (int16_t) geom_dist(from, to);
    s->staging = geom_offset(from, h, -STAGING_DIST_MM);
    s->contact = geom_offset(from, h, -CONTACT_DIST_MM);
    s->finish = geom_offset(to, h, -CONTACT_DIST_MM);
    s->retreat = geom_offset(to, h, -(CONTACT_DIST_MM + RETREAT_MM)); /* RETREAT_MM behind finish, rounded once */

    ok = geom_point_inside_board(from, BLOCK_EDGE_MARGIN_MM) && geom_point_inside_board(to, BLOCK_EDGE_MARGIN_MM);
    ok = ok && geom_point_inside_board(s->staging, EDGE_CLEARANCE_MM) && geom_point_inside_board(s->contact, EDGE_CLEARANCE_MM);
    ok = ok && geom_point_inside_board(s->finish, EDGE_CLEARANCE_MM) && geom_point_inside_board(s->retreat, EDGE_CLEARANCE_MM);

    point_mm_t back = (s->length_mm < CONTACT_DIST_MM + RETREAT_MM - STAGING_DIST_MM) ? s->retreat : s->staging;
    for (int i = 0; i < n; i++) {
        point_mm_t o = clamp_point(others[i]);
        disk_t robot_disk = {o.x_mm, o.y_mm, OBSTACLE_RADIUS_MM};
        disk_t block_disk = {o.x_mm, o.y_mm, BLOCK_CLEAR_MM};
        ok = ok && geom_segment_clear_of_disk(back, s->finish, &robot_disk) && geom_segment_clear_of_disk(from, to, &block_disk);
    }
    return ok;
}

static push_result_t
oracle(const push_world_t *w, point_mm_t robot, point_mm_t block, point_mm_t target, push_plan_t out[PUSH_MAX_CANDIDATES], uint8_t *count) {
    point_mm_t others[PUSH_MAX_OTHERS];
    int n = others_of(w, others);

    *count = 0;
    if (!geom_point_inside_board(block, 0)) {
        return PUSH_BLOCK_OFF_BOARD;
    }
    if (!geom_point_inside_board(target, BLOCK_EDGE_MARGIN_MM)) {
        return PUSH_TARGET_OFF_BOARD;
    }
    if (geom_dist2(block, target) < PUSH_MIN_MM * PUSH_MIN_MM) {
        return PUSH_ALREADY_THERE;
    }
    robot = clamp_point(robot);

    for (int kind = PUSH_DIRECT; kind <= PUSH_Y_THEN_X; kind++) {
        point_mm_t stops[3];
        push_plan_t p;
        int segments = kind_stops(kind, block, target, stops);
        bool ok = segments > 0;

        for (int i = 0; ok && i < segments; i++) {
            ok = oracle_segment(stops[i], stops[i + 1], others, n, &p.seg[i]);
        }
        if (!ok) {
            continue;
        }
        p.kind = (uint8_t) kind;
        p.count = (uint8_t) segments;
        p.cost_mm = geom_dist(robot, p.seg[0].staging) + p.seg[0].length_mm;
        if (segments == 2) {
            p.cost_mm += REPOSITION_COST_MM + geom_dist(p.seg[0].retreat, p.seg[1].staging) + p.seg[1].length_mm;
        }
        /* Kinds come in order, so going after equal costs keeps ties in kind order. */
        int at = *count;
        while (at > 0 && out[at - 1].cost_mm > p.cost_mm) {
            out[at] = out[at - 1];
            at--;
        }
        out[at] = p;
        (*count)++;
    }
    return (*count > 0u) ? PUSH_OK : PUSH_NO_SIDE;
}

/* ---- Independent geometry in double precision ---------------------------------------- */

typedef struct {
    double x;
    double y;
} vec_t;

static vec_t
vec(double x, double y) {
    vec_t v;
    v.x = x;
    v.y = y;
    return v;
}

static vec_t
vec_of(point_mm_t p) {
    return vec(p.x_mm, p.y_mm);
}

static vec_t
along(vec_t p, vec_t u, double d) {
    return vec(p.x + d * u.x, p.y + d * u.y);
}

static vec_t
lerp(vec_t a, vec_t b, double t) {
    return vec(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
}

static double
vdist2(vec_t a, vec_t b) {
    return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y);
}

static double
vdist(vec_t a, vec_t b) {
    return sqrt(vdist2(a, b));
}

/* The unit vector from a to b. */
static vec_t
unit(vec_t a, vec_t b) {
    double len = vdist(a, b);
    return vec((b.x - a.x) / len, (b.y - a.y) / len);
}

/* Distance from p to the segment a-b, by projecting p onto it. */
static double
dist_to_segment(vec_t p, vec_t a, vec_t b) {
    double abx = b.x - a.x;
    double aby = b.y - a.y;
    double len2 = abx * abx + aby * aby;
    double t = (len2 > 0.0) ? ((p.x - a.x) * abx + (p.y - a.y) * aby) / len2 : 0.0;

    t = fmin(1.0, fmax(0.0, t));
    return vdist(p, vec(a.x + t * abx, a.y + t * aby));
}

/* How far p lies inside the board shrunk by margin on every side. Negative outside it. */
static double
inside_by(vec_t p, double margin) {
    double s = p.x - margin;
    s = fmin(s, GEOM_BOARD_X_MM - margin - p.x);
    s = fmin(s, p.y - margin);
    return fmin(s, GEOM_BOARD_Y_MM - margin - p.y);
}

/* Angle difference a - b in degrees, folded into [-180, 180). */
static double
angle_diff_deg(double a, double b) {
    return fmod(a - b + 540.0, 360.0) - 180.0;
}

/* The largest whole number r with r * r <= v, from the C library rather than trig_isqrt(). Exact for the sizes here. */
static long
floor_sqrt(double v) {
    return (long) floor(sqrt(v));
}

typedef struct {
    double robot; /* smallest margin over the robot rules, mm; negative when one is broken */
    double block; /* the same over the block rules */
} slack_t;

/*
 * The rules of one segment on the exact push line: no rounding anywhere,
 * and the distances along the line exactly as the spec gives them.
 */
static slack_t
exact_slack(point_mm_t from_p, point_mm_t to_p, const point_mm_t *others, int n) {
    vec_t from = vec_of(from_p);
    vec_t to = vec_of(to_p);
    vec_t u = unit(from, to);
    double length = vdist(from, to);
    vec_t staging = along(from, u, -STAGING_DIST_MM);
    vec_t contact = along(from, u, -CONTACT_DIST_MM);
    vec_t finish = along(to, u, -CONTACT_DIST_MM);
    vec_t retreat = along(finish, u, -RETREAT_MM);
    /* Positions along the push, measured from `from`: staging at -205 mm, retreat at length - 265 mm. */
    vec_t back = (length - CONTACT_DIST_MM - RETREAT_MM < -STAGING_DIST_MM) ? retreat : staging;
    slack_t k;

    k.robot = fmin(fmin(inside_by(staging, EDGE_CLEARANCE_MM), inside_by(contact, EDGE_CLEARANCE_MM)), fmin(inside_by(finish, EDGE_CLEARANCE_MM), inside_by(retreat, EDGE_CLEARANCE_MM)));
    k.block = fmin(inside_by(from, BLOCK_EDGE_MARGIN_MM), inside_by(to, BLOCK_EDGE_MARGIN_MM));
    for (int i = 0; i < n; i++) {
        vec_t o = vec_of(others[i]);
        k.robot = fmin(k.robot, dist_to_segment(o, back, finish) - OBSTACLE_RADIUS_MM);
        k.block = fmin(k.block, dist_to_segment(o, from, to) - BLOCK_CLEAR_MM);
    }
    return k;
}

/* ---- The replay ---------------------------------------------------------------------- */

typedef struct {
    double robot_other; /* closest robot center to another object's center, minus OBSTACLE_RADIUS_MM */
    double robot_edge;  /* closest robot center to an edge, minus EDGE_CLEARANCE_MM */
    double block_edge;  /* closest block center to an edge, minus BLOCK_EDGE_MARGIN_MM */
    double block_other; /* closest block center to another object's center, minus BLOCK_CLEAR_MM */
    long steps;
} replay_t;

static replay_t
replay_start(void) {
    replay_t rp;
    rp.robot_other = INFINITY;
    rp.robot_edge = INFINITY;
    rp.block_edge = INFINITY;
    rp.block_other = INFINITY;
    rp.steps = 0;
    return rp;
}

static void
replay_merge(replay_t *into, const replay_t *rp) {
    into->robot_other = fmin(into->robot_other, rp->robot_other);
    into->robot_edge = fmin(into->robot_edge, rp->robot_edge);
    into->block_edge = fmin(into->block_edge, rp->block_edge);
    into->block_other = fmin(into->block_other, rp->block_other);
    into->steps += rp->steps;
}

/* Move the robot from r0 to r1 while the block moves from b0 to b1, in steps of at most 1 mm for either. */
static void
replay_move(vec_t r0, vec_t r1, vec_t b0, vec_t b1, const point_mm_t *others, int n, replay_t *rp) {
    int steps = (int) ceil(fmax(vdist(r0, r1), vdist(b0, b1)));
    double near_robot2 = INFINITY;
    double near_block2 = INFINITY;

    if (steps < 1) {
        steps = 1;
    }
    for (int i = 0; i <= steps; i++) {
        double t = (double) i / steps;
        vec_t r = lerp(r0, r1, t);
        vec_t b = lerp(b0, b1, t);

        rp->robot_edge = fmin(rp->robot_edge, inside_by(r, EDGE_CLEARANCE_MM));
        rp->block_edge = fmin(rp->block_edge, inside_by(b, BLOCK_EDGE_MARGIN_MM));
        for (int k = 0; k < n; k++) {
            near_robot2 = fmin(near_robot2, vdist2(r, vec_of(others[k])));
            near_block2 = fmin(near_block2, vdist2(b, vec_of(others[k])));
        }
    }
    rp->steps += steps;
    if (n > 0) {
        rp->robot_other = fmin(rp->robot_other, sqrt(near_robot2) - OBSTACLE_RADIUS_MM);
        rp->block_other = fmin(rp->block_other, sqrt(near_block2) - BLOCK_CLEAR_MM);
    }
}

/*
 * Slide the robot and the block along every segment of a plan: the robot
 * drives from staging to contact while the block waits, pushes it from
 * `from` to `to` while driving on to finish, and backs off to retreat. The
 * drive between two segments is left to A* and not replayed here.
 */
static replay_t
replay_plan(const push_plan_t *p, const point_mm_t *others, int n) {
    replay_t rp = replay_start();

    for (uint8_t i = 0; i < p->count && i < PUSH_MAX_SEGMENTS; i++) {
        const push_segment_t *s = &p->seg[i];
        vec_t from = vec_of(s->from);
        vec_t to = vec_of(s->to);
        replay_move(vec_of(s->staging), vec_of(s->contact), from, from, others, n, &rp);
        replay_move(vec_of(s->contact), vec_of(s->finish), from, to, others, n, &rp);
        replay_move(vec_of(s->finish), vec_of(s->retreat), to, to, others, n, &rp);
    }
    return rp;
}

/* ---- Checking one answer --------------------------------------------------------------- */

typedef struct {
    int cases;
    int status[5];    /* answers by push_result_t */
    int plans[3];     /* returned plans by kind */
    int borderline;   /* kinds within the rounding band of a limit, left out of the exact geometry comparison */
    double worst_off; /* the farthest any robot point lay from its exact place, mm */
    replay_t replay;  /* the closest approaches over every replay */
} stats_t;

/* What run_case() saw since the last stats_reset(). */
static stats_t stats;

static void
stats_reset(void) {
    memset(&stats, 0, sizeof stats);
    stats.replay = replay_start();
}

static bool
robot_point_ok(point_mm_t p) {
    return p.x_mm >= EDGE_CLEARANCE_MM && p.x_mm <= GEOM_BOARD_X_MM - EDGE_CLEARANCE_MM && p.y_mm >= EDGE_CLEARANCE_MM && p.y_mm <= GEOM_BOARD_Y_MM - EDGE_CLEARANCE_MM;
}

static bool
block_point_ok(point_mm_t p) {
    return p.x_mm >= BLOCK_EDGE_MARGIN_MM && p.x_mm <= GEOM_BOARD_X_MM - BLOCK_EDGE_MARGIN_MM && p.y_mm >= BLOCK_EDGE_MARGIN_MM && p.y_mm <= GEOM_BOARD_Y_MM - BLOCK_EDGE_MARGIN_MM;
}

static void
note_offset(point_mm_t got, vec_t want) {
    double off = vdist(vec_of(got), want);
    CHECK(off <= 1.0);
    if (off > stats.worst_off) {
        stats.worst_off = off;
    }
}

/* Every rule, checked again on one returned plan. robot is the robot point after the planner's clamp. */
static void
check_plan(const push_plan_t *p, point_mm_t robot, point_mm_t block, point_mm_t target, const point_mm_t *others, int n) {
    point_mm_t stops[3];
    int segments = kind_stops(p->kind, block, target, stops);

    CHECK(p->kind <= PUSH_Y_THEN_X);
    CHECK_EQ(p->count, segments); /* DIRECT has one segment, an L two, and a degenerate L is never returned */
    if (p->kind > PUSH_Y_THEN_X || p->count != segments || segments == 0) {
        return;
    }
    stats.plans[p->kind]++;

    long cost = 0;
    for (int i = 0; i < segments; i++) {
        const push_segment_t *s = &p->seg[i];
        vec_t from = vec_of(s->from);
        vec_t to = vec_of(s->to);
        vec_t u = unit(from, to);

        /* The segments chain from the block, through the corner of an L, to the target. */
        CHECK(same_point(s->from, stops[i]));
        CHECK(same_point(s->to, stops[i + 1]));

        CHECK(s->length_mm >= PUSH_MIN_MM);
        CHECK_EQ(s->length_mm, floor_sqrt(vdist2(from, to)));

        /* The heading: exact along an axis, else within 0.005 degrees of the true bearing. */
        double want_deg = atan2(to.y - from.y, to.x - from.x) * 180.0 / PI;
        CHECK(s->heading_udeg > -TRIG_HALF_TURN && s->heading_udeg <= TRIG_HALF_TURN);
        if (s->from.x_mm == s->to.x_mm || s->from.y_mm == s->to.y_mm) {
            CHECK_EQ(s->heading_udeg, lround(want_deg * 1e6));
        } else {
            CHECK(fabs(angle_diff_deg(s->heading_udeg / 1e6, want_deg)) <= 0.005);
        }

        /* Every robot point on the push line, at its distance behind the block, within 1 mm. */
        note_offset(s->staging, along(from, u, -STAGING_DIST_MM));
        note_offset(s->contact, along(from, u, -CONTACT_DIST_MM));
        note_offset(s->finish, along(to, u, -CONTACT_DIST_MM));
        note_offset(s->retreat, along(along(to, u, -CONTACT_DIST_MM), u, -RETREAT_MM));

        /* The plan's own points keep the edge rules exactly: they are whole millimeters, nothing rounds. */
        CHECK(robot_point_ok(s->staging) && robot_point_ok(s->contact) && robot_point_ok(s->finish) && robot_point_ok(s->retreat));
        CHECK(block_point_ok(s->from) && block_point_ok(s->to));

        /* And every rule holds on the exact push line, up to the rounding band. */
        slack_t k = exact_slack(s->from, s->to, others, n);
        CHECK(k.robot > -ROUNDING_BAND_MM);
        CHECK(k.block > -EXACT_MM);

        cost += s->length_mm;
        cost += (i == 0) ? floor_sqrt(vdist2(vec_of(robot), vec_of(s->staging))) : REPOSITION_COST_MM + floor_sqrt(vdist2(vec_of(p->seg[i - 1].retreat), vec_of(s->staging)));
    }
    CHECK_EQ(p->cost_mm, cost);

    replay_t rp = replay_plan(p, others, n);
    CHECK(rp.robot_other >= -REPLAY_ALLOWANCE_MM);
    CHECK(rp.robot_edge >= -EXACT_MM);
    CHECK(rp.block_edge >= -EXACT_MM);
    CHECK(rp.block_other >= -EXACT_MM);
    replay_merge(&stats.replay, &rp);
}

/* The early answers, worked out from the definitions without geom.h. */
static push_result_t
early_answer(point_mm_t block, point_mm_t target) {
    if (block.x_mm < 0 || block.x_mm > GEOM_BOARD_X_MM || block.y_mm < 0 || block.y_mm > GEOM_BOARD_Y_MM) {
        return PUSH_BLOCK_OFF_BOARD;
    }
    if (!block_point_ok(target)) {
        return PUSH_TARGET_OFF_BOARD;
    }
    if (vdist(vec_of(block), vec_of(target)) < PUSH_MIN_MM) {
        return PUSH_ALREADY_THERE;
    }
    return PUSH_OK; /* or PUSH_NO_SIDE, which takes the whole planner to tell */
}

/*
 * Plan one layout and check the answer every way this file knows. Returns
 * the planner's answer in out[] and *count for the caller to look at.
 */
static push_result_t
run_case(const push_world_t *w, point_mm_t robot, point_mm_t block, point_mm_t target, push_plan_t out[PUSH_MAX_CANDIDATES], uint8_t *count) {
    push_plan_t want[PUSH_MAX_CANDIDATES];
    uint8_t want_count = 99;
    point_mm_t others[PUSH_MAX_OTHERS];
    int n = others_of(w, others);

    memset(out, 0xa5, sizeof(push_plan_t) * PUSH_MAX_CANDIDATES);
    *count = 77;
    push_result_t r = push_plan(w, robot, block, target, out, count);
    push_result_t want_r = oracle(w, robot, block, target, want, &want_count);
    int failures = test_failures;

    stats.cases++;
    if ((unsigned) r < 5u) {
        stats.status[r]++;
    }

    /* The same answer as the plain implementation, to the millimeter. */
    CHECK_EQ(r, want_r);
    CHECK_EQ(*count, want_count);
    for (uint8_t i = 0; i < *count && i < want_count && i < PUSH_MAX_CANDIDATES; i++) {
        CHECK(same_plan(&out[i], &want[i]));
    }

    /* The answer fits its status. */
    push_result_t early = early_answer(block, target);
    if (early != PUSH_OK) {
        CHECK_EQ(r, early);
    } else {
        CHECK(r == PUSH_OK || r == PUSH_NO_SIDE);
    }
    if (r == PUSH_OK) {
        CHECK(*count >= 1u && *count <= PUSH_MAX_CANDIDATES);
    } else {
        CHECK_EQ(*count, 0);
    }

    if (r == PUSH_OK && *count <= PUSH_MAX_CANDIDATES) {
        point_mm_t robot_used = clamp_point(robot);
        for (uint8_t i = 0; i < *count; i++) {
            check_plan(&out[i], robot_used, block, target, others, n);
            /* Cheapest first, equal costs in kind order, and no kind twice. */
            if (i > 0) {
                CHECK(out[i - 1].cost_mm <= out[i].cost_mm);
                if (out[i - 1].cost_mm == out[i].cost_mm) {
                    CHECK(out[i - 1].kind < out[i].kind);
                }
                for (uint8_t j = 0; j < i; j++) {
                    CHECK(out[j].kind != out[i].kind);
                }
            }
        }
    }

    /*
     * No feasible kind is missing: every kind that clearly keeps every rule
     * on the exact push line is returned, and none that clearly breaks one.
     */
    if (r == PUSH_OK || r == PUSH_NO_SIDE) {
        for (int kind = PUSH_DIRECT; kind <= PUSH_Y_THEN_X; kind++) {
            point_mm_t stops[3];
            int segments = kind_stops(kind, block, target, stops);
            bool returned = false;

            for (uint8_t i = 0; i < *count && i < PUSH_MAX_CANDIDATES; i++) {
                returned = returned || out[i].kind == kind;
            }
            if (segments == 0) {
                CHECK(!returned);
                continue;
            }
            slack_t worst = {INFINITY, INFINITY};
            for (int i = 0; i < segments; i++) {
                slack_t k = exact_slack(stops[i], stops[i + 1], others, n);
                worst.robot = fmin(worst.robot, k.robot);
                worst.block = fmin(worst.block, k.block);
            }
            if (worst.robot >= ROUNDING_BAND_MM && worst.block >= EXACT_MM) {
                CHECK(returned);
            } else if (worst.robot <= -ROUNDING_BAND_MM || worst.block <= -EXACT_MM) {
                CHECK(!returned);
            } else {
                stats.borderline++;
            }
        }
    }

    if (test_failures != failures) {
        printf("    layout: robot (%d, %d) block (%d, %d) target (%d, %d), %d others:", robot.x_mm, robot.y_mm, block.x_mm, block.y_mm, target.x_mm, target.y_mm, n);
        for (int i = 0; i < n; i++) {
            printf(" (%d, %d)", others[i].x_mm, others[i].y_mm);
        }
        printf("\n");
    }
    return r;
}

/* One segment's numbers, each checked on its own so a failure shows the field. */
static void
expect_segment(const char *name, const push_segment_t *s, point_mm_t from, point_mm_t to, int32_t heading, point_mm_t staging, point_mm_t contact, point_mm_t finish, point_mm_t retreat, int length) {
    int failures = test_failures;

    CHECK(same_point(s->from, from));
    CHECK(same_point(s->to, to));
    CHECK_EQ(s->heading_udeg, heading);
    CHECK_EQ(s->staging.x_mm, staging.x_mm);
    CHECK_EQ(s->staging.y_mm, staging.y_mm);
    CHECK_EQ(s->contact.x_mm, contact.x_mm);
    CHECK_EQ(s->contact.y_mm, contact.y_mm);
    CHECK_EQ(s->finish.x_mm, finish.x_mm);
    CHECK_EQ(s->finish.y_mm, finish.y_mm);
    CHECK_EQ(s->retreat.x_mm, retreat.x_mm);
    CHECK_EQ(s->retreat.y_mm, retreat.y_mm);
    CHECK_EQ(s->length_mm, length);
    if (test_failures != failures) {
        printf("    in %s\n", name);
    }
}

static push_world_t
world(int n, point_mm_t a, point_mm_t b, point_mm_t c) {
    push_world_t w;
    w.others[0] = a;
    w.others[1] = b;
    w.others[2] = c;
    w.other_count = (uint8_t) n;
    return w;
}

/* ---- Hand-worked layouts --------------------------------------------------------------- */

static void
test_straight_pushes(void) {
    const point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    /*
     * +x along y = 381. Staging 205 mm and contact 145 mm behind the block's
     * start, finish 145 mm behind its end, retreat 120 mm behind finish.
     * The L shapes are skipped: the y leg would be 0 mm.
     * Cost: from HOME (175, 175) to (195, 381) is sqrt(42836) = 206.97, so
     * 206, plus the 300 mm push.
     */
    CHECK_EQ(run_case(NULL, home, pt(400, 381), pt(700, 381), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].kind, PUSH_DIRECT);
    CHECK_EQ(out[0].count, 1);
    CHECK_EQ(out[0].cost_mm, 206 + 300);
    expect_segment("+x", &out[0].seg[0], pt(400, 381), pt(700, 381), 0, pt(195, 381), pt(255, 381), pt(555, 381), pt(435, 381), 300);

    /* +y along x = 508. The robot drives 333 mm from HOME to (508, 175). */
    CHECK_EQ(run_case(NULL, home, pt(508, 380), pt(508, 600), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].cost_mm, 333 + 220);
    expect_segment("+y", &out[0].seg[0], pt(508, 380), pt(508, 600), 90000000, pt(508, 175), pt(508, 235), pt(508, 455), pt(508, 335), 220);

    /* -x: the heading is +180 degrees, never -180. HOME to (805, 381) is sqrt(439336) = 662.8. */
    CHECK_EQ(run_case(NULL, home, pt(600, 381), pt(300, 381), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].cost_mm, 662 + 300);
    expect_segment("-x", &out[0].seg[0], pt(600, 381), pt(300, 381), 180000000, pt(805, 381), pt(745, 381), pt(445, 381), pt(565, 381), 300);

    /* -y: HOME to (508, 585) is sqrt(278989) = 528.2. */
    CHECK_EQ(run_case(NULL, home, pt(508, 380), pt(508, 150), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].cost_mm, 528 + 230);
    expect_segment("-y", &out[0].seg[0], pt(508, 380), pt(508, 150), -90000000, pt(508, 585), pt(508, 525), pt(508, 295), pt(508, 415), 230);

    /*
     * A target one leg away. With the y offset 9 mm, under PUSH_MIN_MM, an L
     * would be a 300 mm push plus a 9 mm one, the same as DIRECT, so only
     * DIRECT comes back, on a slant of atan(9 / 300) = 1.72 degrees.
     */
    CHECK_EQ(run_case(NULL, home, pt(400, 420), pt(700, 429), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].kind, PUSH_DIRECT);
    CHECK(llabs((long long) out[0].seg[0].heading_udeg - 1718358LL) < 5000);
    expect_segment("slant", &out[0].seg[0], pt(400, 420), pt(700, 429), out[0].seg[0].heading_udeg, pt(195, 414), pt(255, 416), pt(555, 425), pt(435, 421), 300);

    /*
     * With the y offset exactly PUSH_MIN_MM, both L shapes count. Their
     * 10 mm legs retreat past their staging points, to y = 430 - 265 = 165,
     * just inside the 160 mm edge limit. The drive around the corner is
     * sqrt(265^2 + 205^2) = 335 mm for both.
     *   DIRECT    HOME to (195, 413): 238, plus 300 (sqrt(90100) = 300.2)       = 538
     *   Y_THEN_X  HOME to (400, 215): 228, plus 10 + 400 + 335 + 300           = 1273
     *   X_THEN_Y  HOME to (195, 420): 245, plus 300 + 400 + 335 + 10           = 1290
     */
    CHECK_EQ(run_case(NULL, home, pt(400, 420), pt(700, 430), out, &n), PUSH_OK);
    CHECK_EQ(n, 3);
    CHECK_EQ(out[0].kind, PUSH_DIRECT);
    CHECK_EQ(out[0].cost_mm, 538);
    CHECK_EQ(out[1].kind, PUSH_Y_THEN_X);
    CHECK_EQ(out[1].cost_mm, 1273);
    CHECK_EQ(out[2].kind, PUSH_X_THEN_Y);
    CHECK_EQ(out[2].cost_mm, 1290);
    expect_segment("short leg first", &out[1].seg[0], pt(400, 420), pt(400, 430), 90000000, pt(400, 215), pt(400, 275), pt(400, 285), pt(400, 165), 10);
    expect_segment("long leg second", &out[1].seg[1], pt(400, 430), pt(700, 430), 0, pt(195, 430), pt(255, 430), pt(555, 430), pt(435, 430), 300);
    expect_segment("long leg first", &out[2].seg[0], pt(400, 420), pt(700, 420), 0, pt(195, 420), pt(255, 420), pt(555, 420), pt(435, 420), 300);
    expect_segment("short leg second", &out[2].seg[1], pt(700, 420), pt(700, 430), 90000000, pt(700, 215), pt(700, 275), pt(700, 285), pt(700, 165), 10);
}

static void
test_object_in_the_way(void) {
    const point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    /*
     * Figure 3 of the proposal: block (400, 380) to target (760, 680). In
     * open space DIRECT is cheapest: HOME to its staging point (243, 249) is
     * 100 mm, plus the 468 mm push. X_THEN_Y also works:
     *   HOME to (195, 380): 205, push 360, reposition 400, drive from
     *   (495, 380) to (760, 175): 335, push 300                        = 1600
     * Y_THEN_X does not, because its second push runs along y = 680, and
     * the robot would have to sit 160 mm from the back edge at y = 602.
     */
    CHECK_EQ(run_case(NULL, home, pt(400, 380), pt(760, 680), out, &n), PUSH_OK);
    CHECK_EQ(n, 2);
    CHECK_EQ(out[0].kind, PUSH_DIRECT);
    CHECK_EQ(out[0].cost_mm, 100 + 468);
    CHECK_EQ(out[1].kind, PUSH_X_THEN_Y);
    CHECK_EQ(out[1].cost_mm, 1600);

    /*
     * A third object at (560, 580) sits 51 mm from the block's straight
     * path, so DIRECT is out. The L passes it 200 mm away on both legs.
     */
    push_world_t w = world(1, pt(560, 580), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 380), pt(760, 680), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].kind, PUSH_X_THEN_Y);
    CHECK_EQ(out[0].count, 2);
    CHECK_EQ(out[0].cost_mm, 1600);
    expect_segment("around, first", &out[0].seg[0], pt(400, 380), pt(760, 380), 0, pt(195, 380), pt(255, 380), pt(615, 380), pt(495, 380), 360);
    expect_segment("around, second", &out[0].seg[1], pt(760, 380), pt(760, 680), 90000000, pt(760, 175), pt(760, 235), pt(760, 535), pt(760, 415), 300);
}

static void
test_no_answer(void) {
    const point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    /* A +x push needs the block at x >= 160 + 205 = 365 mm. At x = 200 it cannot go, and with no y offset there is no L. */
    CHECK_EQ(run_case(NULL, home, pt(200, 381), pt(600, 381), out, &n), PUSH_NO_SIDE);
    CHECK_EQ(n, 0);
    /* A block in a corner can only be pushed further into it. */
    CHECK_EQ(run_case(NULL, home, pt(60, 60), pt(500, 400), out, &n), PUSH_NO_SIDE);
    CHECK_EQ(n, 0);
    CHECK_EQ(run_case(NULL, home, pt(950, 700), pt(500, 400), out, &n), PUSH_NO_SIDE);

    /* Already there: closer than PUSH_MIN_MM. Exactly PUSH_MIN_MM away is a push of 10 mm. */
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(505, 381), out, &n), PUSH_ALREADY_THERE);
    CHECK_EQ(n, 0);
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(506, 388), out, &n), PUSH_ALREADY_THERE); /* sqrt(85) */
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(500, 381), out, &n), PUSH_ALREADY_THERE);
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(506, 389), out, &n), PUSH_OK); /* sqrt(100) */
    CHECK_EQ(n, 1);
    CHECK_EQ(out[0].seg[0].length_mm, 10);

    /* The target must leave the block BLOCK_EDGE_MARGIN_MM (40 mm) to every edge. */
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(39, 300), out, &n), PUSH_TARGET_OFF_BOARD);
    CHECK_EQ(n, 0);
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(977, 300), out, &n), PUSH_TARGET_OFF_BOARD);
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(500, 723), out, &n), PUSH_TARGET_OFF_BOARD);
    CHECK_EQ(run_case(NULL, home, pt(500, 381), pt(500, -40), out, &n), PUSH_TARGET_OFF_BOARD);
    CHECK(run_case(NULL, home, pt(500, 381), pt(40, 300), out, &n) != PUSH_TARGET_OFF_BOARD);
    CHECK(run_case(NULL, home, pt(500, 381), pt(976, 722), out, &n) != PUSH_TARGET_OFF_BOARD);
    /* An off-board target wins over "already there". */
    CHECK_EQ(run_case(NULL, home, pt(20, 300), pt(25, 300), out, &n), PUSH_TARGET_OFF_BOARD);

    /* The block must be on the board, edges included. */
    CHECK_EQ(run_case(NULL, home, pt(-1, 300), pt(500, 381), out, &n), PUSH_BLOCK_OFF_BOARD);
    CHECK_EQ(n, 0);
    CHECK_EQ(run_case(NULL, home, pt(1017, 300), pt(500, 381), out, &n), PUSH_BLOCK_OFF_BOARD);
    CHECK_EQ(run_case(NULL, home, pt(500, -1), pt(500, 381), out, &n), PUSH_BLOCK_OFF_BOARD);
    CHECK_EQ(run_case(NULL, home, pt(500, 763), pt(500, 381), out, &n), PUSH_BLOCK_OFF_BOARD);
    CHECK_EQ(run_case(NULL, home, pt(-30000, 30000), pt(5, 5), out, &n), PUSH_BLOCK_OFF_BOARD); /* wins over a bad target */
    CHECK_EQ(run_case(NULL, home, pt(0, 0), pt(500, 381), out, &n), PUSH_NO_SIDE);
    CHECK_EQ(run_case(NULL, home, pt(1016, 762), pt(500, 381), out, &n), PUSH_NO_SIDE);
}

static void
test_cost_order(void) {
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    /*
     * Block (480, 400) to target (620, 540): all three work. DIRECT stages at
     * (335, 255) and pushes 197 mm (sqrt(39200) = 198.0, rounded down). An L
     * pushes 140 + 140 mm and adds 400 + 335 mm around the corner, 1015 mm
     * in all, plus the drive to its first staging point: (275, 400) for
     * X_THEN_Y, (480, 195) for Y_THEN_X.
     */
    const point_mm_t block = pt(480, 400);
    const point_mm_t target = pt(620, 540);

    /* From HOME: 178 + 197, 246 + 1015, 305 + 1015. */
    CHECK_EQ(run_case(NULL, pt(HOME_X_MM, HOME_Y_MM), block, target, out, &n), PUSH_OK);
    CHECK_EQ(n, 3);
    CHECK_EQ(out[0].kind, PUSH_DIRECT);
    CHECK_EQ(out[0].cost_mm, 375);
    CHECK_EQ(out[1].kind, PUSH_X_THEN_Y);
    CHECK_EQ(out[1].cost_mm, 1261);
    CHECK_EQ(out[2].kind, PUSH_Y_THEN_X);
    CHECK_EQ(out[2].cost_mm, 1320);
    expect_segment("diagonal", &out[0].seg[0], block, target, out[0].seg[0].heading_udeg, pt(335, 255), pt(377, 297), pt(517, 437), pt(433, 353), 197);
    CHECK(llabs((long long) out[0].seg[0].heading_udeg - 45000000LL) < 5000);

    /* From (480, 180), right below Y_THEN_X's staging point, the two L shapes swap: 163 + 197, 15 + 1015, 300 + 1015. */
    CHECK_EQ(run_case(NULL, pt(480, 180), block, target, out, &n), PUSH_OK);
    CHECK_EQ(n, 3);
    CHECK_EQ(out[0].kind, PUSH_DIRECT);
    CHECK_EQ(out[0].cost_mm, 360);
    CHECK_EQ(out[1].kind, PUSH_Y_THEN_X);
    CHECK_EQ(out[1].cost_mm, 1030);
    CHECK_EQ(out[2].kind, PUSH_X_THEN_Y);
    CHECK_EQ(out[2].cost_mm, 1315);

    /* From (300, 220), on the diagonal, both L shapes cost 181 + 1015, and the tie goes X_THEN_Y first. */
    CHECK_EQ(run_case(NULL, pt(300, 220), block, target, out, &n), PUSH_OK);
    CHECK_EQ(n, 3);
    CHECK_EQ(out[0].cost_mm, 246);
    CHECK_EQ(out[1].kind, PUSH_X_THEN_Y);
    CHECK_EQ(out[1].cost_mm, 1196);
    CHECK_EQ(out[2].kind, PUSH_Y_THEN_X);
    CHECK_EQ(out[2].cost_mm, 1196);
}

/* Limits hit exactly: touching counts as clear everywhere, one millimeter more does not. */
static void
test_exact_limits(void) {
    const point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;
    push_world_t w;

    /* The +x push sweeps y = 381 from x = 195 to 555. An object 190 mm off that line touches the keep-out circle. */
    w = world(1, pt(400, 571), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_OK);
    w = world(1, pt(400, 570), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_NO_SIDE);
    /* Behind the staging point the sweep ends: 190 mm from (195, 381) is clear, 189 is not. */
    w = world(1, pt(5, 381), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_OK);
    w = world(1, pt(6, 381), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_NO_SIDE);

    /* The same off a corner of the sweep: (81, 533) is 114 and 152 mm from (195, 381), exactly 190 mm. */
    w = world(1, pt(81, 533), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_OK);
    w = world(1, pt(82, 533), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_NO_SIDE);

    /* Past the block's end at (700, 381) only the 70 mm block gap counts: the sweep ends at x = 555. */
    w = world(1, pt(770, 381), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_OK);
    w = world(1, pt(769, 381), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_NO_SIDE);
    /* And off its corner: (742, 437) is 42 and 56 mm from (700, 381), exactly 70 mm. */
    w = world(1, pt(742, 437), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_OK);
    w = world(1, pt(741, 437), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 381), pt(700, 381), out, &n), PUSH_NO_SIDE);

    /* Staging exactly EDGE_CLEARANCE_MM from the left edge. */
    CHECK_EQ(run_case(NULL, home, pt(365, 381), pt(700, 381), out, &n), PUSH_OK);
    CHECK_EQ(out[0].seg[0].staging.x_mm, 160);
    CHECK_EQ(run_case(NULL, home, pt(364, 381), pt(700, 381), out, &n), PUSH_NO_SIDE);

    /* A 10 mm push backs off past its staging point, to 265 mm behind the target: y = 425 - 265 = 160 is just inside. */
    CHECK_EQ(run_case(NULL, home, pt(400, 415), pt(400, 425), out, &n), PUSH_OK);
    CHECK_EQ(out[0].seg[0].retreat.y_mm, 160);
    CHECK_EQ(run_case(NULL, home, pt(400, 414), pt(400, 424), out, &n), PUSH_NO_SIDE);

    /*
     * For a push shorter than 60 mm the sweep starts at the retreat point.
     * A 20 mm push from (400, 420) stages at y = 215 and retreats to
     * y = 175. An object at (589, 175) is 189 mm from the retreat point but
     * 193 mm from the staging point, so it blocks this push...
     */
    w = world(1, pt(589, 175), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 420), pt(400, 440), out, &n), PUSH_NO_SIDE);
    w = world(1, pt(590, 175), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 420), pt(400, 440), out, &n), PUSH_OK);
    /* ...but not an 80 mm push, which retreats only to y = 235 and so sweeps from its staging point. */
    w = world(1, pt(589, 175), pt(0, 0), pt(0, 0));
    CHECK_EQ(run_case(&w, home, pt(400, 420), pt(400, 500), out, &n), PUSH_OK);
    /* At 59 mm retreat is 1 mm behind staging, at 60 mm the two meet. */
    CHECK_EQ(run_case(NULL, home, pt(400, 420), pt(400, 479), out, &n), PUSH_OK);
    CHECK_EQ(out[0].seg[0].retreat.y_mm, out[0].seg[0].staging.y_mm - 1);
    CHECK_EQ(run_case(NULL, home, pt(400, 420), pt(400, 480), out, &n), PUSH_OK);
    CHECK_EQ(out[0].seg[0].retreat.y_mm, out[0].seg[0].staging.y_mm);
}

/*
 * Rounding of exact halves. Along (362, +-209) the heading is within 0.0005
 * degrees of +-30, where trig_sin() gives exactly +-8192, half of TRIG_ONE.
 * Every y offset is then an exact half (102.5, 72.5 and 132.5 mm), and
 * geom_offset() rounds each one away from zero. The planner must match it.
 */
static void
test_exact_halves(void) {
    const point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    /*
     * +30 degrees: block (380, 300) to target (742, 509), 418 mm. The x
     * offsets are -177.53, -125.57 and -229.50 mm (cos 14189 / 16384).
     * Neither L can stage 205 mm below y = 300, so only DIRECT is left.
     * HOME to (202, 197) is sqrt(1213) = 34.8.
     */
    CHECK_EQ(run_case(NULL, home, pt(380, 300), pt(742, 509), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(trig_sin(out[0].seg[0].heading_udeg), 8192);
    CHECK_EQ(out[0].cost_mm, 34 + 418);
    expect_segment("+30 degrees", &out[0].seg[0], pt(380, 300), pt(742, 509), out[0].seg[0].heading_udeg, pt(202, 197), pt(254, 227), pt(616, 436), pt(513, 376), 418);

    /* -30 degrees: the y offsets are now +102.5, +72.5 and +132.5 mm, rounded up. HOME to (202, 593) is sqrt(175453) = 418.9. */
    CHECK_EQ(run_case(NULL, home, pt(380, 490), pt(742, 281), out, &n), PUSH_OK);
    CHECK_EQ(n, 1);
    CHECK_EQ(trig_sin(out[0].seg[0].heading_udeg), -8192);
    CHECK_EQ(out[0].cost_mm, 418 + 418);
    expect_segment("-30 degrees", &out[0].seg[0], pt(380, 490), pt(742, 281), out[0].seg[0].heading_udeg, pt(202, 593), pt(254, 563), pt(616, 354), pt(513, 414), 418);
}

/* The calls themselves: the world pointer, counts out of range, and points far off the mat. */
static void
test_interface(void) {
    const point_mm_t home = pt(HOME_X_MM, HOME_Y_MM);
    push_plan_t out[PUSH_MAX_CANDIDATES];
    push_plan_t ref[PUSH_MAX_CANDIDATES];
    uint8_t n;
    uint8_t ref_n;
    push_world_t w;

    /*
     * The planner skips geom_offset() and its sine and cosine for pushes
     * along an axis. That is only right if both give exact whole numbers
     * there, which this checks over every distance it could use.
     */
    static const int32_t axes[4] = {0, 90000000, 180000000, -90000000};
    static const int axis_dx[4] = {1, 0, -1, 0};
    static const int axis_dy[4] = {0, 1, 0, -1};
    for (int a = 0; a < 4; a++) {
        CHECK_EQ(trig_cos(axes[a]), axis_dx[a] * TRIG_ONE);
        CHECK_EQ(trig_sin(axes[a]), axis_dy[a] * TRIG_ONE);
        for (int d = -400; d <= 400; d++) {
            point_mm_t q = geom_offset(pt(500, 381), axes[a], (int16_t) d);
            CHECK_EQ(q.x_mm, 500 + d * axis_dx[a]);
            CHECK_EQ(q.y_mm, 381 + d * axis_dy[a]);
        }
    }

    /* A NULL world is a world with no other objects. */
    w = world(0, pt(560, 580), pt(0, 0), pt(0, 0));
    CHECK_EQ(push_plan(&w, home, pt(400, 380), pt(760, 680), ref, &ref_n), PUSH_OK);
    CHECK_EQ(push_plan(NULL, home, pt(400, 380), pt(760, 680), out, &n), PUSH_OK);
    CHECK_EQ(n, ref_n);
    for (uint8_t i = 0; i < n && i < ref_n; i++) {
        CHECK(same_plan(&out[i], &ref[i]));
    }

    /* A count past PUSH_MAX_OTHERS reads only the array that exists. */
    w = world(3, pt(560, 580), pt(950, 100), pt(60, 700));
    CHECK_EQ(push_plan(&w, home, pt(400, 380), pt(760, 680), ref, &ref_n), PUSH_OK);
    w.other_count = 200;
    CHECK_EQ(run_case(&w, home, pt(400, 380), pt(760, 680), out, &n), PUSH_OK);
    CHECK_EQ(n, ref_n);
    for (uint8_t i = 0; i < n && i < ref_n; i++) {
        CHECK(same_plan(&out[i], &ref[i]));
    }

    /*
     * Points far off the mat (a wild odometry pose, a bad object position)
     * are pulled in to +/-16000 mm, which keeps the arithmetic in range.
     * Objects that far away change nothing, and the cost is the one from the
     * pulled-in robot point.
     */
    w = world(3, pt(32767, -32768), pt(-32768, -32768), pt(32767, 32767));
    CHECK_EQ(push_plan(NULL, pt(-16000, 16000), pt(480, 400), pt(620, 540), ref, &ref_n), PUSH_OK);
    CHECK_EQ(run_case(&w, pt(-32768, 32767), pt(480, 400), pt(620, 540), out, &n), PUSH_OK);
    CHECK_EQ(n, 3);
    CHECK_EQ(n, ref_n);
    for (uint8_t i = 0; i < n && i < ref_n; i++) {
        CHECK(same_plan(&out[i], &ref[i]));
    }

    /* *count is 0 after every answer but PUSH_OK, whatever it held before. */
    n = 77;
    CHECK_EQ(push_plan(NULL, home, pt(-5, 300), pt(500, 381), out, &n), PUSH_BLOCK_OFF_BOARD);
    CHECK_EQ(n, 0);
    n = 77;
    CHECK_EQ(push_plan(NULL, home, pt(200, 381), pt(600, 381), out, &n), PUSH_NO_SIDE);
    CHECK_EQ(n, 0);
}

/* ---- Random layouts ---------------------------------------------------------------- */

static point_mm_t
random_on_board(int margin) {
    return pt(rng_range(margin, GEOM_BOARD_X_MM - margin), rng_range(margin, GEOM_BOARD_Y_MM - margin));
}

static point_mm_t
random_wild(void) {
    return pt(rng_range(-32768, 32767), rng_range(-32768, 32767));
}

/*
 * Half of the blocks and targets come from the middle of the mat, where
 * most pushes are possible. Uniform positions alone are mostly
 * unpushable, which would leave the L shapes few cases.
 */
static point_mm_t
random_middle(void) {
    return pt(rng_range(300, GEOM_BOARD_X_MM - 300), rng_range(250, GEOM_BOARD_Y_MM - 250));
}

static point_mm_t
random_block(void) {
    switch (rng() % 16u) {
    case 0: /* just off an edge, or on it */
        return (rng() % 2u) ? pt(rng_range(-30, 0), rng_range(0, GEOM_BOARD_Y_MM)) : pt(rng_range(0, GEOM_BOARD_X_MM), rng_range(GEOM_BOARD_Y_MM, GEOM_BOARD_Y_MM + 30));
    case 1:
        return random_wild();
    case 2:
    case 3:
    case 4:
    case 5:
    case 6:
    case 7:
    case 8:
        return random_middle();
    default:
        return random_on_board(0);
    }
}

static point_mm_t
random_target(point_mm_t block) {
    switch (rng() % 16u) {
    case 0: /* about at the block: already there, or a very short push */
        return pt(block.x_mm + rng_range(-12, 12), block.y_mm + rng_range(-12, 12));
    case 1: /* nearly in line along y, where the L shapes fall away */
        return pt(block.x_mm + rng_range(-12, 12), rng_range(BLOCK_EDGE_MARGIN_MM, GEOM_BOARD_Y_MM - BLOCK_EDGE_MARGIN_MM));
    case 2: /* nearly in line along x */
        return pt(rng_range(BLOCK_EDGE_MARGIN_MM, GEOM_BOARD_X_MM - BLOCK_EDGE_MARGIN_MM), block.y_mm + rng_range(-12, 12));
    case 3: /* close to an edge, on either side of the margin */
        return pt(rng_range(0, 60), rng_range(0, GEOM_BOARD_Y_MM));
    case 4:
    case 5:
    case 6:
    case 7:
    case 8:
        return random_middle();
    default:
        return random_on_board(BLOCK_EDGE_MARGIN_MM);
    }
}

static point_mm_t
random_other(point_mm_t block, point_mm_t target) {
    switch (rng() % 8u) {
    case 0:
        return random_wild();
    case 1:
    case 2: { /* somewhere near the straight path, where it matters most */
        double t = rng_range(0, 1000) / 1000.0;
        return pt((int) (block.x_mm + t * (target.x_mm - block.x_mm)) + rng_range(-260, 260), (int) (block.y_mm + t * (target.y_mm - block.y_mm)) + rng_range(-260, 260));
    }
    default:
        return random_on_board(0);
    }
}

static void
test_random_layouts(void) {
    const int cases = 100000;
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    stats_reset();
    for (int i = 0; i < cases; i++) {
        point_mm_t robot = (rng() % 32u == 0u) ? random_wild() : random_on_board(0);
        point_mm_t block = random_block();
        point_mm_t target = random_target(block);
        push_world_t w;

        w.other_count = (uint8_t) rng_range(0, 3);
        for (int k = 0; k < 3; k++) {
            w.others[k] = random_other(block, target);
        }
        if (rng() % 32u == 0u) {
            w.other_count = 200; /* past PUSH_MAX_OTHERS: only the array is read */
        }
        run_case((rng() % 16u == 0u) ? NULL : &w, robot, block, target, out, &n);
    }

    printf("  random layouts: %d cases (%d ok, %d no side, %d off the board or already there), %d plans (%d direct, %d x then y, %d y then x), all as the plain implementation gives them; "
           "robot points within %.2f mm of the exact line; %d kinds within 1 mm of a limit left out of the float comparison\n",
           stats.cases, stats.status[PUSH_OK], stats.status[PUSH_NO_SIDE], stats.status[PUSH_ALREADY_THERE] + stats.status[PUSH_TARGET_OFF_BOARD] + stats.status[PUSH_BLOCK_OFF_BOARD],
           stats.plans[PUSH_DIRECT] + stats.plans[PUSH_X_THEN_Y] + stats.plans[PUSH_Y_THEN_X], stats.plans[PUSH_DIRECT], stats.plans[PUSH_X_THEN_Y], stats.plans[PUSH_Y_THEN_X], stats.worst_off,
           stats.borderline);
    printf("  replay, %ld steps of 1 mm: closest robot to an object %.2f mm (limit %d, rounding allowance %.1f), to an edge %.2f mm (limit %d); block to an edge %.2f mm (limit %d), to an object "
           "%.2f mm (limit %d)\n",
           stats.replay.steps, OBSTACLE_RADIUS_MM + stats.replay.robot_other, OBSTACLE_RADIUS_MM, REPLAY_ALLOWANCE_MM, EDGE_CLEARANCE_MM + stats.replay.robot_edge, EDGE_CLEARANCE_MM,
           BLOCK_EDGE_MARGIN_MM + stats.replay.block_edge, BLOCK_EDGE_MARGIN_MM, BLOCK_CLEAR_MM + stats.replay.block_other, BLOCK_CLEAR_MM);
}

/* ---- What the second segment buys ----------------------------------------------------------- */

/* Three objects placed like real ones: not on top of the block, the target or each other. */
static push_world_t
random_objects(point_mm_t block, point_mm_t target) {
    push_world_t w;

    w.other_count = 3;
    for (int k = 0; k < 3; k++) {
        bool apart;
        do {
            w.others[k] = random_on_board(BLOCK_EDGE_MARGIN_MM);
            apart = geom_dist(w.others[k], block) >= BLOCK_CLEAR_MM && geom_dist(w.others[k], target) >= BLOCK_CLEAR_MM;
            for (int j = 0; j < k; j++) {
                apart = apart && geom_dist(w.others[k], w.others[j]) >= BLOCK_CLEAR_MM;
            }
        } while (!apart);
    }
    return w;
}

static void
tally(const push_world_t *w, point_mm_t block, point_mm_t target, int *direct, int *any) {
    push_plan_t out[PUSH_MAX_CANDIDATES];
    uint8_t n;

    if (push_plan(w, pt(HOME_X_MM, HOME_Y_MM), block, target, out, &n) != PUSH_OK) {
        return;
    }
    (*any)++;
    for (uint8_t i = 0; i < n; i++) {
        if (out[i].kind == PUSH_DIRECT) {
            (*direct)++;
        }
    }
}

static void
test_solvable(void) {
    const int pairs = 20000;
    int direct = 0;
    int any = 0;
    int direct3 = 0;
    int any3 = 0;

    /* Block and target anywhere a block may sit, at least PUSH_MIN_MM apart. */
    for (int i = 0; i < pairs; i++) {
        point_mm_t block;
        point_mm_t target;
        do {
            block = random_on_board(BLOCK_EDGE_MARGIN_MM);
            target = random_on_board(BLOCK_EDGE_MARGIN_MM);
        } while (geom_dist2(block, target) < PUSH_MIN_MM * PUSH_MIN_MM);

        tally(NULL, block, target, &direct, &any);
        push_world_t w = random_objects(block, target);
        tally(&w, block, target, &direct3, &any3);
    }
    CHECK(any >= direct && any3 >= direct3);
    CHECK(any > direct); /* the L shapes do rescue some */
    printf("  solvable (block, target) pairs out of %d: DIRECT alone %.1f %%, with the L shapes %.1f %%; with three other objects %.1f %% and %.1f %%\n", pairs, 100.0 * direct / pairs,
           100.0 * any / pairs, 100.0 * direct3 / pairs, 100.0 * any3 / pairs);
}

int
main(void) {
    stats_reset();
    test_straight_pushes();
    test_object_in_the_way();
    test_no_answer();
    test_cost_order();
    test_exact_limits();
    test_exact_halves();
    test_interface();
    test_random_layouts();
    test_solvable();
    return test_result("test_push");
}
