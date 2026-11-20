#include "geom.h"

#include "trig.h"

/* Divide and round half away from zero, for values that may be negative. */
static int32_t
div_round(int32_t num, int32_t den) {
    return (num >= 0) ? (num + den / 2) / den : (num - den / 2) / den;
}

static int16_t
clamp16(int32_t v) {
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t) v;
}

point_mm_t
geom_point(int16_t x_mm, int16_t y_mm) {
    point_mm_t p;
    p.x_mm = x_mm;
    p.y_mm = y_mm;
    return p;
}

pose_t
geom_pose(int16_t x_mm, int16_t y_mm, int32_t th_udeg) {
    pose_t p;
    p.x_um = (int32_t) x_mm * 1000;
    p.y_um = (int32_t) y_mm * 1000;
    p.th_udeg = trig_wrap(th_udeg);
    return p;
}

point_mm_t
geom_pose_point(const pose_t *p) {
    return geom_point(clamp16(div_round(p->x_um, 1000)), clamp16(div_round(p->y_um, 1000)));
}

int32_t
geom_dist2(point_mm_t a, point_mm_t b) {
    int32_t dx = (int32_t) b.x_mm - a.x_mm;
    int32_t dy = (int32_t) b.y_mm - a.y_mm;
    return dx * dx + dy * dy;
}

int32_t
geom_dist(point_mm_t a, point_mm_t b) {
    return (int32_t) trig_isqrt((uint32_t) geom_dist2(a, b));
}

/*
 * The three cases of the distance from p to segment a-b: the closest point
 * is a, it is b, or it lies inside the segment. Inside, the distance is
 * cross / |ab| with cross the 2D cross product of ab and ap.
 */
typedef struct {
    int64_t len2;  /* |ab|^2, 0 for a point */
    int64_t dot;   /* ab . ap */
    int64_t cross; /* ab x ap */
    int32_t to_a2; /* |ap|^2 */
    int32_t to_b2; /* |bp|^2 */
} seg_t;

static seg_t
seg_measure(point_mm_t p, point_mm_t a, point_mm_t b) {
    seg_t s;
    int32_t abx = (int32_t) b.x_mm - a.x_mm;
    int32_t aby = (int32_t) b.y_mm - a.y_mm;
    int32_t apx = (int32_t) p.x_mm - a.x_mm;
    int32_t apy = (int32_t) p.y_mm - a.y_mm;

    s.len2 = (int64_t) abx * abx + (int64_t) aby * aby;
    s.dot = (int64_t) abx * apx + (int64_t) aby * apy;
    s.cross = (int64_t) abx * apy - (int64_t) aby * apx;
    s.to_a2 = geom_dist2(p, a);
    s.to_b2 = geom_dist2(p, b);
    return s;
}

int32_t
geom_dist2_point_segment(point_mm_t p, point_mm_t a, point_mm_t b) {
    seg_t s = seg_measure(p, a, b);

    if (s.len2 == 0 || s.dot <= 0) {
        return s.to_a2;
    }
    if (s.dot >= s.len2) {
        return s.to_b2;
    }
    return (int32_t) ((s.cross * s.cross + s.len2 / 2) / s.len2);
}

bool
geom_segment_clear_of_disk(point_mm_t a, point_mm_t b, const disk_t *d) {
    point_mm_t c = geom_point(d->x_mm, d->y_mm);
    seg_t s = seg_measure(c, a, b);
    int64_t r2 = (int64_t) d->r_mm * d->r_mm;

    if (s.len2 == 0 || s.dot <= 0) {
        return s.to_a2 >= r2;
    }
    if (s.dot >= s.len2) {
        return s.to_b2 >= r2;
    }
    /* distance^2 = cross^2 / len2, compared without dividing so nothing is rounded. */
    return s.cross * s.cross >= r2 * s.len2;
}

bool
geom_point_clear_of_disk(point_mm_t p, const disk_t *d) {
    return geom_dist2(p, geom_point(d->x_mm, d->y_mm)) >= (int32_t) d->r_mm * d->r_mm;
}

bool
geom_point_inside_board(point_mm_t p, int16_t margin_mm) {
    return p.x_mm >= margin_mm && p.y_mm >= margin_mm && (int32_t) p.x_mm <= (int32_t) GEOM_BOARD_X_MM - margin_mm && (int32_t) p.y_mm <= (int32_t) GEOM_BOARD_Y_MM - margin_mm;
}

bool
geom_segment_inside_board(point_mm_t a, point_mm_t b, int16_t margin_mm) {
    return geom_point_inside_board(a, margin_mm) && geom_point_inside_board(b, margin_mm);
}

int32_t
geom_bearing(point_mm_t a, point_mm_t b) {
    return trig_atan2((int32_t) b.y_mm - a.y_mm, (int32_t) b.x_mm - a.x_mm);
}

point_mm_t
geom_offset(point_mm_t p, int32_t th_udeg, int16_t d_mm) {
    int32_t dx = div_round((int32_t) d_mm * trig_cos(th_udeg), TRIG_ONE);
    int32_t dy = div_round((int32_t) d_mm * trig_sin(th_udeg), TRIG_ONE);
    return geom_point(clamp16((int32_t) p.x_mm + dx), clamp16((int32_t) p.y_mm + dy));
}
