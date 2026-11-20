#include "follow.h"

#include <stddef.h>

#include "config.h"
#include "trig.h"

/* Tunable: belongs in config.h */
#define FOLLOW_ALIGN_DEG     5                         /* a route leg starts with a turn in place when the robot faces more than this away from its point */
#define FOLLOW_OFF_LINE_MM   50                        /* follow_line fails once the robot is this far to the side of its line */
#define FOLLOW_STOP_LEAD_MS  30                        /* the wheels are switched off this long before the target: one tick plus the braking */
#define FOLLOW_CREEP_MM      3                         /* a drive covers its last few mm at FOLLOW_MIN_SPEED_MM_S */
#define FOLLOW_TURN_CREEP_UM 1000                      /* the same for a turn, as wheel travel (1 mm is 0.8 degrees) */
#define FOLLOW_AIM_MIN_MM    (FOLLOW_LOOKAHEAD_MM / 2) /* the steering never aims closer than this, so it stays calm near the end */
#define FOLLOW_TIMEOUT_MS    3000u                     /* added to twice the expected time of every motion */

enum { KIND_NONE = 0, KIND_ROUTE, KIND_TURN, KIND_LINE };
enum { PH_NONE = 0, PH_TURN, PH_DRIVE };

#define V_MIN_X10     ((int16_t) (FOLLOW_MIN_SPEED_MM_S * 10))
#define MAX_SET_X10   ((int16_t) (MAX_SPEED_MM_S * 10))
#define POS_TOL_UM    ((int32_t) FOLLOW_POS_TOL_MM * 1000)
#define LOOKAHEAD_UM  ((int32_t) FOLLOW_LOOKAHEAD_MM * 1000)
#define AIM_MIN_UM    ((int32_t) FOLLOW_AIM_MIN_MM * 1000)
#define OFF_LINE_UM   ((int32_t) FOLLOW_OFF_LINE_MM * 1000)
#define CREEP_UM      ((int32_t) FOLLOW_CREEP_MM * 1000)
#define REALIGN_UDEG  ((int32_t) (FOLLOW_REALIGN_DEG * TRIG_UDEG))
#define ALIGN_UDEG    ((int32_t) (FOLLOW_ALIGN_DEG * TRIG_UDEG))
#define TURN_TOL_UDEG ((int32_t) (FOLLOW_TURN_TOL_MDEG * 1000L))
#define QUARTER_UDEG  ((int32_t) (TRIG_HALF_TURN / 2))

/* Driving: FOLLOW_ACCEL_MM_S2 over one tick, in 0.1 mm/s. */
#define DRIVE_STEP_X10 ((int16_t) (FOLLOW_ACCEL_MM_S2 * 10L * (long) CONTROL_MS / 1000L))

/*
 * Turning in place, seen from the wheels: each wheel runs on a circle of
 * radius TRACK_WIDTH_UM / 2 around the center, so an angle in radians times
 * that radius is the arc a wheel covers, and a turn rate times it is the
 * wheel speed. pi is 314159265 / 1e8 here.
 *
 * TURN_TOP_X10: wheel speed at FOLLOW_TURN_RATE_DEG_S, rate * pi / 180 * W / 2 / 100 in 0.1 mm/s (W in um).
 * TURN_ACCEL_MM_S2: wheel acceleration at FOLLOW_TURN_ACCEL_DEG_S2, accel * pi / 180 * W / 2 / 1000.
 * ARC_Q32: wheel arc in um per microdegree, times 2^32: pi / 180e6 * W / 2 * 2^32.
 */
#define TURN_TOP_X10     ((int16_t) (((int64_t) FOLLOW_TURN_RATE_DEG_S * 314159265LL * TRACK_WIDTH_UM + 1800000000000LL) / 3600000000000LL))
#define TURN_ACCEL_MM_S2 ((int32_t) (((int64_t) FOLLOW_TURN_ACCEL_DEG_S2 * 314159265LL * TRACK_WIDTH_UM + 18000000000000LL) / 36000000000000LL))
#define TURN_STEP_X10    ((int16_t) ((TURN_ACCEL_MM_S2 * 10L * (long) CONTROL_MS + 500L) / 1000L))
#define ARC_Q32          (((uint64_t) TRACK_WIDTH_UM * (314159265ULL * 4294967296ULL / 36000000ULL) + 500000000ULL) / 1000000000ULL)
#define TOL_ARC_UM       ((int32_t) (((uint64_t) TURN_TOL_UDEG * ARC_Q32) >> 32))

/* The steering: wheel speed difference = v * 2 * W * sin(alpha) / D. STEER_NUM / D is 2 W / D in Q8. */
#define STEER_NUM ((int32_t) (2L * TRACK_WIDTH_UM * 256L))

/*
 * A speed profile. To slow down at a (mm/s^2) and arrive at the minimum
 * speed, the speed with d still to go is sqrt(v_min^2 + 2 a d). In 0.1 mm/s
 * with d in um that is v_x10^2 = v_min_x10^2 + a * d_um / 5, and k_q6 is
 * a / 5 times 64. Past d_max_um the limit is above 500 mm/s, faster than
 * anything the follower commands, so d is held there and the product fits.
 */
typedef struct {
    int16_t step_x10; /* speed-up per tick */
    uint32_t k_q6;
    int32_t d_max_um;
    int32_t creep_um; /* the last part is covered at the minimum speed */
} profile_t;

#define K_DRIVE_Q6 ((uint32_t) (FOLLOW_ACCEL_MM_S2 * 64L / 5L))
#define K_TURN_Q6  ((uint32_t) (TURN_ACCEL_MM_S2 * 64L / 5L))

static const profile_t drive_profile = {DRIVE_STEP_X10, K_DRIVE_Q6, (int32_t) (0x7fffffffUL / K_DRIVE_Q6), CREEP_UM};
static const profile_t turn_profile = {TURN_STEP_X10, K_TURN_Q6, (int32_t) (0x7fffffffUL / K_TURN_Q6), FOLLOW_TURN_CREEP_UM};

/* The constants above must come out usable for the configured robot. */
typedef char follow_constants_ok[(DRIVE_STEP_X10 > 0 && TURN_STEP_X10 > 0 && TURN_TOP_X10 > V_MIN_X10 && K_TURN_Q6 > 0u && TOL_ARC_UM > 0 && AIM_MIN_UM > 0) ? 1 : -1];

/* ---- Small helpers ---------------------------------------------------------------- */

static int32_t
abs32(int32_t v) {
    return (v < 0) ? -v : v; /* callers never pass INT32_MIN */
}

static int32_t
clamp32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/* a - b for any two int32, held inside +/-INT32_MAX. */
static int32_t
diff32(int32_t a, int32_t b) {
    int64_t d = (int64_t) a - b;
    if (d > INT32_MAX) {
        return INT32_MAX;
    }
    if (d < -INT32_MAX) {
        return -INT32_MAX;
    }
    return (int32_t) d;
}

/* v / 16384 rounded, held inside +/-INT32_MAX. Shifts only see values that are not negative. */
static int32_t
from_q14(int64_t v) {
    int64_t m = (v < 0) ? -v : v;
    m = (m + 8192) >> 14;
    if (m > INT32_MAX) {
        m = INT32_MAX;
    }
    return (v < 0) ? (int32_t) -m : (int32_t) m;
}

/* target - current as an angle in (-180, +180] degrees. Any int32 inputs. */
static int32_t
heading_err(int32_t target_udeg, int32_t current_udeg) {
    return trig_wrap(trig_wrap(target_udeg) - trig_wrap(current_udeg));
}

/* Wheel arc of a turn in place by udeg (0 to 270 degrees), in um. */
static int32_t
arc_um(int32_t udeg) {
    return (int32_t) (((uint64_t) (uint32_t) udeg * ARC_Q32) >> 32);
}

/*
 * How far the robot still goes once the follower tells the wheels to stop,
 * in um: FOLLOW_STOP_LEAD_MS of motion, at the commanded speed v_x10 or at
 * the speed the pose actually moved over the last tick (moved_um) if that
 * was faster, because the wheels lag behind a slowdown. At most cap.
 */
static int32_t
stop_lead_um(int16_t v_x10, int32_t moved_um, int32_t cap) {
    int32_t lead = (int32_t) v_x10 * FOLLOW_STOP_LEAD_MS / 10;
    int32_t lead_moved = clamp32(moved_um, 0, cap) * FOLLOW_STOP_LEAD_MS / (int32_t) CONTROL_MS;
    if (lead_moved > lead) {
        lead = lead_moved;
    }
    return (lead > cap) ? cap : lead;
}

/* What is left to go now (um), and how much that dropped since the previous tick of the same motion. */
static int32_t
moved_since_last(follow_t *f, int32_t rem_um) {
    int32_t moved = f->have_prev ? diff32(f->prev_rem_um, rem_um) : 0;
    f->prev_rem_um = rem_um;
    f->have_prev = true;
    return moved;
}

/* The next speed of a profile with rem_um still to go: up by one step, at most top_x10, no faster than lets it stop in time. */
static int16_t
profile_x10(const profile_t *p, int16_t now_x10, int16_t top_x10, int32_t rem_um) {
    int32_t v = (int32_t) now_x10 + p->step_x10;
    if (v > top_x10) {
        v = top_x10;
    }
    int32_t d = clamp32(rem_um - p->creep_um, 0, p->d_max_um);
    uint32_t v2 = (uint32_t) V_MIN_X10 * (uint32_t) V_MIN_X10 + (((uint32_t) d * p->k_q6) >> 6);
    int32_t limit = (int32_t) trig_isqrt(v2);
    if (v > limit) {
        v = limit;
    }
    /* Never below the speed that still moves reliably, unless the caller asked for less. */
    int32_t floor_x10 = (top_x10 < V_MIN_X10) ? top_x10 : V_MIN_X10;
    if (v < floor_x10) {
        v = floor_x10;
    }
    return (int16_t) v;
}

/* Expected time in ms to cover dist_um at top_x10: the cruise, one speed-up and one slow-down, and the creep. */
static uint32_t
expect_ms(uint32_t dist_um, int16_t top_x10, int32_t accel_mm_s2) {
    uint32_t top_mm_s = (top_x10 >= 10) ? (uint32_t) top_x10 / 10u : 1u;
    return dist_um / top_mm_s + top_mm_s * 1000u / (uint32_t) accel_mm_s2 + (uint32_t) CREEP_UM / FOLLOW_MIN_SPEED_MM_S;
}

static uint32_t
turn_ms(int32_t udeg) {
    return expect_ms((uint32_t) arc_um(abs32(udeg)), TURN_TOP_X10, TURN_ACCEL_MM_S2);
}

/* About twice the expected time plus FOLLOW_TIMEOUT_MS, in ticks. */
static uint16_t
timeout_ticks(uint32_t expected_ms) {
    if (expected_ms > 30000000u) {
        expected_ms = 30000000u; /* 8 hours: far past the longest tick count */
    }
    uint32_t t = (2u * expected_ms + FOLLOW_TIMEOUT_MS) / CONTROL_MS;
    return (t > UINT16_MAX) ? (uint16_t) UINT16_MAX : (uint16_t) t;
}

static bool
speed_ok(int16_t mm_s) {
    return mm_s > 0 && mm_s <= MAX_SPEED_MM_S;
}

/* True if the robot center is within FOLLOW_POS_TOL_MM of p. */
static bool
point_reached(point_mm_t p, const pose_t *pose) {
    int32_t dx = diff32((int32_t) p.x_mm * 1000, pose->x_um);
    int32_t dy = diff32((int32_t) p.y_mm * 1000, pose->y_um);
    if (abs32(dx) > POS_TOL_UM || abs32(dy) > POS_TOL_UM) {
        return false; /* also keeps the squares below small */
    }
    return (int64_t) dx * dx + (int64_t) dy * dy <= (int64_t) POS_TOL_UM * POS_TOL_UM;
}

static void
output(follow_t *f, int32_t left_x10, int32_t right_x10) {
    f->out_l_x10 = (int16_t) clamp32(left_x10, -MAX_SET_X10, MAX_SET_X10);
    f->out_r_x10 = (int16_t) clamp32(right_x10, -MAX_SET_X10, MAX_SET_X10);
}

/* Where the robot is relative to the current line: along is the distance left to the end, side how far it is left of the line (um). */
static void
line_measure(const follow_t *f, const pose_t *pose, int32_t *along, int32_t *side) {
    int32_t ex = diff32(f->end_x_um, pose->x_um);
    int32_t ey = diff32(f->end_y_um, pose->y_um);
    int32_t sx = diff32(pose->x_um, f->line_x_um);
    int32_t sy = diff32(pose->y_um, f->line_y_um);

    /* The dot product with the direction of travel, and the cross product (positive to the left of it). */
    *along = from_q14((int64_t) ex * f->dir_x + (int64_t) ey * f->dir_y);
    *side = from_q14((int64_t) sy * f->dir_x - (int64_t) sx * f->dir_y);
}

/* ---- Starting and ending motions -------------------------------------------------- */

static void
finish(follow_t *f, follow_status_t status, follow_error_t error) {
    f->status = (uint8_t) status;
    f->error = (uint8_t) error;
    f->phase = PH_NONE;
    f->v_x10 = 0;
    f->w_x10 = 0;
    f->moving = 0;
    output(f, 0, 0);
}

static void
begin(follow_t *f, uint8_t kind, int16_t speed_mm_s) {
    f->status = FOLLOW_BUSY;
    f->error = FOLLOW_ERR_NONE;
    f->kind = kind;
    f->speed_x10 = (int16_t) (speed_mm_s * 10);
}

static void
start_turn(follow_t *f, const pose_t *pose, int32_t heading_udeg) {
    f->turn_udeg = trig_wrap(heading_udeg);
    f->turn_dir = (heading_err(f->turn_udeg, pose->th_udeg) >= 0) ? 1 : -1;
    f->w_x10 = 0;
    f->v_x10 = 0;
    f->moving = 0;
    f->have_line = false;
    f->have_prev = false;
    f->phase = PH_TURN;
}

/* Drive along the line through (from_x_um, from_y_um) with direction heading_udeg, to the perpendicular through to. */
static void
set_line(follow_t *f, int32_t from_x_um, int32_t from_y_um, int32_t heading_udeg, point_mm_t to, bool reverse, bool checked) {
    int16_t c = trig_cos(heading_udeg);
    int16_t s = trig_sin(heading_udeg);
    int8_t way = reverse ? -1 : 1;

    f->line_udeg = trig_wrap(heading_udeg);
    f->dir_x = reverse ? (int16_t) -c : c;
    f->dir_y = reverse ? (int16_t) -s : s;
    f->line_x_um = from_x_um;
    f->line_y_um = from_y_um;
    f->end_x_um = (int32_t) to.x_mm * 1000;
    f->end_y_um = (int32_t) to.y_mm * 1000;
    f->line_checked = checked;
    f->have_line = true;
    /* The forward speed carries over only when the robot keeps going the same way. */
    if (f->moving != way) {
        f->v_x10 = 0;
    }
    f->moving = way;
    f->w_x10 = 0;
    f->have_prev = false;
    f->phase = PH_DRIVE;
}

static void
end_route(follow_t *f, const pose_t *pose) {
    if (!f->has_heading) {
        finish(f, FOLLOW_DONE, FOLLOW_ERR_NONE);
        return;
    }
    f->ticks_left = timeout_ticks(turn_ms(heading_err(f->final_udeg, pose->th_udeg)));
    start_turn(f, pose, f->final_udeg);
}

/*
 * Begin the leg to the next point that is not reached yet. aimed means the
 * robot has just turned to face that point, so it drives without another
 * turn decision (that also keeps a small drift during the turn from
 * starting a second turn). A new leg gets a new time limit; driving on
 * after its turn keeps what is left of it.
 */
static void
start_leg(follow_t *f, const pose_t *pose, bool aimed) {
    while (f->next < f->n && point_reached(f->pts[f->next], pose)) {
        f->next++;
        aimed = false;
    }
    if (f->next >= f->n) {
        end_route(f, pose);
        return;
    }

    point_mm_t to = f->pts[f->next];
    int32_t dx = diff32((int32_t) to.x_mm * 1000, pose->x_um);
    int32_t dy = diff32((int32_t) to.y_mm * 1000, pose->y_um);
    int32_t bearing = trig_atan2(dy, dx);
    int32_t err = heading_err(bearing, pose->th_udeg);
    bool turn_first = !aimed && abs32(err) > ALIGN_UDEG;

    if (!aimed) {
        uint32_t dist = (uint32_t) abs32(dx) + (uint32_t) abs32(dy); /* at least the distance, and at most 1.5 times it */
        f->ticks_left = timeout_ticks((turn_first ? turn_ms(err) : 0u) + expect_ms(dist, f->speed_x10, FOLLOW_ACCEL_MM_S2));
    }
    if (turn_first) {
        start_turn(f, pose, bearing);
    } else {
        set_line(f, pose->x_um, pose->y_um, bearing, to, false, false);
    }
}

/* A turn in place reached its heading. The tick that calls this outputs zero. */
static void
turn_finished(follow_t *f, const pose_t *pose) {
    if (f->kind == KIND_ROUTE && f->next < f->n) {
        start_leg(f, pose, true); /* a leg's first turn, or a realignment: now drive */
    } else {
        finish(f, FOLLOW_DONE, FOLLOW_ERR_NONE);
    }
}

/*
 * A drive reached its end. On a route the next leg starts: if it drives
 * straight on, this tick keeps the last setpoints, so the speed carries
 * over; a turn or the end of the route outputs zero.
 */
static void
drive_finished(follow_t *f, const pose_t *pose) {
    if (f->kind != KIND_ROUTE) {
        finish(f, FOLLOW_DONE, FOLLOW_ERR_NONE);
        return;
    }
    f->next++;
    start_leg(f, pose, false);
    if (f->status != FOLLOW_BUSY || f->phase != PH_DRIVE) {
        output(f, 0, 0);
    }
}

/* ---- One tick of each phase -------------------------------------------------------- */

static void
tick_turn(follow_t *f, const pose_t *pose) {
    int32_t err = heading_err(f->turn_udeg, pose->th_udeg);
    int32_t togo = (f->turn_dir > 0) ? err : -err; /* the angle left in the direction the robot turns */

    if (togo < 0 && togo > -QUARTER_UDEG) {
        /* The target is behind: the turn went past it. Within the tolerance that is fine, else turn back. */
        if (-togo <= TURN_TOL_UDEG) {
            output(f, 0, 0);
            turn_finished(f, pose);
            return;
        }
        f->turn_dir = (int8_t) -f->turn_dir;
        f->w_x10 = 0;
        f->have_prev = false;
        togo = -togo;
    } else if (togo < 0) {
        /* Over 90 degrees behind is nearly a half turn ahead. Near 180 degrees the sign of err may flip: keep going. */
        togo += TRIG_FULL_TURN;
    }

    /* From rest, a turn within the tolerance is done. Once moving, the wheels stop where the robot coasts onto the target. */
    int32_t arc = arc_um(togo);
    int32_t moved = moved_since_last(f, arc);
    int32_t stop_at = (f->w_x10 > 0) ? stop_lead_um(f->w_x10, moved, TOL_ARC_UM) : TOL_ARC_UM;
    if (arc <= stop_at) {
        output(f, 0, 0);
        turn_finished(f, pose);
        return;
    }

    f->w_x10 = profile_x10(&turn_profile, f->w_x10, TURN_TOP_X10, arc);
    output(f, -(int32_t) f->turn_dir * f->w_x10, (int32_t) f->turn_dir * f->w_x10);
}

static void
tick_drive(follow_t *f, const pose_t *pose) {
    int32_t along, side;
    line_measure(f, pose, &along, &side);
    int32_t psi = heading_err(pose->th_udeg, f->line_udeg); /* how far the robot faces away from the line */

    if (f->line_checked && abs32(side) > OFF_LINE_UM) {
        finish(f, FOLLOW_FAILED, FOLLOW_ERR_OFF_LINE);
        return;
    }

    /* Done once the robot is about to roll past the end, or already has. */
    int32_t moved = moved_since_last(f, along);
    if (along <= stop_lead_um(f->v_x10, moved, POS_TOL_UM)) {
        drive_finished(f, pose);
        return;
    }

    if (f->kind == KIND_ROUTE && abs32(psi) > REALIGN_UDEG) {
        point_mm_t to = f->pts[f->next];
        int32_t bearing = trig_atan2(diff32((int32_t) to.y_mm * 1000, pose->y_um), diff32((int32_t) to.x_mm * 1000, pose->x_um));
        /*
         * The same test a turn from rest ends with in tick_turn(), so a turn
         * started below always runs for at least a tick. Otherwise, just past
         * the tolerance, the turn would end at once and start the leg again,
         * with a second trig_atan2() and zero setpoints in this tick.
         */
        if (arc_um(abs32(heading_err(bearing, pose->th_udeg))) <= TOL_ARC_UM) {
            /* Far off the line but facing the point: drive on along a new line from here (keeps this tick's setpoints). */
            set_line(f, pose->x_um, pose->y_um, bearing, to, false, false);
            return;
        }
        /*
         * Something turned the robot: stop driving and turn in place to face
         * the point again. The first turn step goes out on this tick, so the
         * setpoints never sit at zero in between, which would reset the
         * drive's stall check (a wheel held still is one way to get here).
         */
        start_turn(f, pose, bearing);
        tick_turn(f, pose);
        return;
    }

    f->v_x10 = profile_x10(&drive_profile, f->v_x10, f->speed_x10, along);

    /*
     * Pure pursuit: aim at the point on the line D ahead of the robot, where
     * D is FOLLOW_LOOKAHEAD_MM, or the distance to the end when that is
     * closer, but at least AIM_MIN. alpha is the angle from the direction of
     * travel to that point, and the arc through it has curvature
     * 2 sin(alpha) / L, with L the distance to it. The steering uses D for L,
     * which saves a square root: on the line they are equal, and to the side
     * L is at most 1.4 D, so it only steers somewhat harder there. Further
     * than D to the side it aims as if it were D away, which heads back to
     * the line at 45 degrees. The same holds when backing up, because the
     * direction of travel and the side are both measured against the way
     * the robot moves.
     */
    int32_t d = clamp32(along, AIM_MIN_UM, LOOKAHEAD_UM);
    int32_t e = clamp32(side, -d, d);
    int32_t alpha = trig_wrap(trig_atan2(-e, d) - psi);
    int32_t vs = (int32_t) f->v_x10 * trig_sin(alpha); /* v sin(alpha), Q14 */
    int32_t gain_q8 = STEER_NUM / d;                   /* 2 W / D, Q8: 3.5 at the full lookahead */
    int32_t half = (vs / 128) * gain_q8 / 65536;       /* half the wheel speed difference: vs * gain / 2^22 / 2 */

    /* Neither wheel turns against the direction of travel while driving. */
    half = clamp32(half, -f->v_x10, f->v_x10);
    int32_t center = (int32_t) f->moving * f->v_x10;
    output(f, center - half, center + half);
}

/* ---- The interface ------------------------------------------------------------------ */

void
follow_init(follow_t *f) {
    *f = (follow_t) {0};
    f->status = FOLLOW_IDLE;
    f->error = FOLLOW_ERR_NONE;
    f->kind = KIND_NONE;
    f->phase = PH_NONE;
}

bool
follow_route(follow_t *f, const pose_t *pose, const point_mm_t *pts, uint8_t n, bool has_heading, int32_t final_heading_udeg, int16_t speed_mm_s) {
    if (pose == NULL || pts == NULL || n == 0u || n > FOLLOW_MAX_POINTS || !speed_ok(speed_mm_s)) {
        return false;
    }
    for (uint8_t i = 0; i < n; i++) {
        f->pts[i] = pts[i];
    }
    f->n = n;
    f->next = 0;
    f->has_heading = has_heading;
    f->final_udeg = trig_wrap(final_heading_udeg);
    begin(f, KIND_ROUTE, speed_mm_s);
    f->have_line = false;
    start_leg(f, pose, false); /* skips pts[0] when the robot is already there */
    return true;
}

bool
follow_turn(follow_t *f, const pose_t *pose, int32_t heading_udeg) {
    if (pose == NULL) {
        return false;
    }
    begin(f, KIND_TURN, 0);
    f->ticks_left = timeout_ticks(turn_ms(heading_err(heading_udeg, pose->th_udeg)));
    start_turn(f, pose, heading_udeg);
    return true;
}

bool
follow_line(follow_t *f, const pose_t *pose, point_mm_t to, int32_t heading_udeg, int16_t speed_mm_s, bool reverse) {
    if (pose == NULL || !speed_ok(speed_mm_s)) {
        return false;
    }
    begin(f, KIND_LINE, speed_mm_s);
    set_line(f, pose->x_um, pose->y_um, heading_udeg, to, reverse, true);

    int32_t along, side;
    line_measure(f, pose, &along, &side);
    f->ticks_left = timeout_ticks(expect_ms((along > 0) ? (uint32_t) along : 0u, f->speed_x10, FOLLOW_ACCEL_MM_S2));
    return true;
}

follow_status_t
follow_tick(follow_t *f, const pose_t *pose, int16_t *set_l_x10, int16_t *set_r_x10) {
    if (f->status != FOLLOW_BUSY) {
        output(f, 0, 0);
    } else if (f->ticks_left == 0u) {
        finish(f, FOLLOW_FAILED, FOLLOW_ERR_TIMEOUT);
    } else {
        f->ticks_left--;
        if (f->phase == PH_TURN) {
            tick_turn(f, pose);
        } else if (f->phase == PH_DRIVE) {
            tick_drive(f, pose);
        } else {
            finish(f, FOLLOW_FAILED, FOLLOW_ERR_ARGS); /* a busy follower always turns or drives: the state was damaged */
        }
    }
    *set_l_x10 = f->out_l_x10;
    *set_r_x10 = f->out_r_x10;
    return (follow_status_t) f->status;
}

void
follow_cancel(follow_t *f) {
    finish(f, FOLLOW_IDLE, FOLLOW_ERR_NONE);
    f->kind = KIND_NONE;
    f->have_line = false;
}

follow_status_t
follow_status(const follow_t *f) {
    return (follow_status_t) f->status;
}

follow_error_t
follow_error(const follow_t *f) {
    return (follow_error_t) f->error;
}

int32_t
follow_along_mm(const follow_t *f, const pose_t *pose) {
    if (!f->have_line) {
        return 0;
    }
    int32_t along, side;
    line_measure(f, pose, &along, &side);
    /* Rounded to the nearest mm, written so that no sum can overflow. */
    int32_t mm = along / 1000;
    int32_t rest = along % 1000;
    if (rest >= 500) {
        mm++;
    } else if (rest <= -500) {
        mm--;
    }
    return mm;
}
