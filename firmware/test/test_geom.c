/*
 * test_geom.c - checks the fixed point math in trig.c and the geometry in
 * geom.c against the C library's floating point, on the laptop.
 */
#include <math.h>
#include <stdlib.h>

#include "geom.h"
#include "test.h"
#include "trig.h"

static const double PI = 3.14159265358979323846;

/* A small fixed pseudo-random sequence, so every run checks the same cases. */
static uint32_t rng_state = 12345u;

static uint32_t
rng(void) {
    rng_state = rng_state * 1103515245u + 12345u;
    return rng_state >> 1;
}

static int32_t
rng_range(int32_t lo, int32_t hi) {
    return lo + (int32_t) (rng() % (uint32_t) (hi - lo + 1));
}

static double
udeg_to_rad(int32_t udeg) {
    return (double) udeg * PI / 180e6;
}

/* Angle difference a - b in degrees, folded into [-180, 180). */
static double
angle_diff_deg(double a, double b) {
    double d = fmod(a - b + 540.0, 360.0) - 180.0;
    return d;
}

static void
test_wrap(void) {
    CHECK_EQ(trig_wrap(0), 0);
    CHECK_EQ(trig_wrap(TRIG_HALF_TURN), TRIG_HALF_TURN);
    CHECK_EQ(trig_wrap(-TRIG_HALF_TURN), TRIG_HALF_TURN); /* -180 is written as +180 */
    CHECK_EQ(trig_wrap(TRIG_HALF_TURN + 1), -TRIG_HALF_TURN + 1);
    CHECK_EQ(trig_wrap(TRIG_FULL_TURN), 0);
    CHECK_EQ(trig_wrap(-TRIG_FULL_TURN), 0);
    CHECK_EQ(trig_wrap(270000000L), -90000000L);
    CHECK_EQ(trig_wrap(-270000000L), 90000000L);
    CHECK_EQ(trig_wrap(INT32_MAX), -12516353L); /* 2147483647 - 6 * 360000000 */
    CHECK_EQ(trig_wrap(INT32_MIN), 12516352L);
    /* Every int32 lands in (-180, 180] and keeps its value modulo a full turn. */
    for (int i = 0; i < 200000; i++) {
        int32_t a = (int32_t) (rng() ^ (rng() << 16));
        int32_t w = trig_wrap(a);
        CHECK(w > -TRIG_HALF_TURN && w <= TRIG_HALF_TURN);
        CHECK_EQ(((int64_t) a - w) % TRIG_FULL_TURN, 0);
    }
    CHECK_EQ(trig_wrap(INT32_MIN) > -TRIG_HALF_TURN, 1);
}

static void
test_sin_cos(void) {
    int worst_sin = 0;
    int worst_cos = 0;

    /* Every 0.001 degrees over more than a full turn, both directions. */
    for (int32_t a = -400000000L; a <= 400000000L; a += 1000) {
        int sin_err = abs((int) trig_sin(a) - (int) lround(16384.0 * sin(udeg_to_rad(a))));
        int cos_err = abs((int) trig_cos(a) - (int) lround(16384.0 * cos(udeg_to_rad(a))));
        if (sin_err > worst_sin) {
            worst_sin = sin_err;
        }
        if (cos_err > worst_cos) {
            worst_cos = cos_err;
        }
    }
    CHECK(worst_sin <= 2);
    CHECK(worst_cos <= 2);

    /* Exact values that the odometry leans on. */
    CHECK_EQ(trig_sin(0), 0);
    CHECK_EQ(trig_cos(0), TRIG_ONE);
    CHECK_EQ(trig_sin(90000000L), TRIG_ONE);
    CHECK_EQ(trig_cos(90000000L), 0);
    CHECK_EQ(trig_sin(-90000000L), -TRIG_ONE);
    CHECK_EQ(trig_cos(TRIG_HALF_TURN), -TRIG_ONE);
    CHECK_EQ(trig_sin(TRIG_HALF_TURN), 0);

    /* Extreme inputs still work. */
    CHECK(abs((int) trig_sin(INT32_MAX) - (int) lround(16384.0 * sin(udeg_to_rad(trig_wrap(INT32_MAX))))) <= 2);
    CHECK(abs((int) trig_cos(INT32_MIN) - (int) lround(16384.0 * cos(udeg_to_rad(trig_wrap(INT32_MIN))))) <= 2);
    printf("  sin/cos: worst error %d / %d counts of 16384\n", worst_sin, worst_cos);
}

static void
check_atan2(int32_t y, int32_t x, double *worst) {
    double want = atan2((double) y, (double) x) * 180.0 / PI;
    int32_t got = trig_atan2(y, x);
    double err = fabs(angle_diff_deg((double) got / 1e6, want));

    CHECK(got > -TRIG_HALF_TURN && got <= TRIG_HALF_TURN);
    if (err > *worst) {
        *worst = err;
    }
    if (err > 0.005) {
        printf("  atan2(%ld, %ld) = %ld, want %.6f deg\n", (long) y, (long) x, (long) got, want);
    }
}

static void
test_atan2(void) {
    double worst = 0.0;

    CHECK_EQ(trig_atan2(0, 0), 0);
    CHECK_EQ(trig_atan2(0, 5) / 1000, 0);
    CHECK(llabs((long long) trig_atan2(5, 0) - 90000000LL) < 5000);
    CHECK(llabs((long long) trig_atan2(-5, 0) + 90000000LL) < 5000);
    CHECK(trig_atan2(0, -5) > 179995000L); /* +180, never -180 */

    /* Small vectors, where the scaling does all the work. */
    for (int32_t y = -40; y <= 40; y++) {
        for (int32_t x = -40; x <= 40; x++) {
            if (x != 0 || y != 0) {
                check_atan2(y, x, &worst);
            }
        }
    }
    /* Board-sized vectors in millimeters and micrometers, and the extremes of int32. */
    for (int i = 0; i < 100000; i++) {
        check_atan2(rng_range(-2000, 2000), rng_range(-2000, 2000), &worst);
        check_atan2(rng_range(-2000000, 2000000), rng_range(-2000000, 2000000), &worst);
    }
    static const int32_t big[] = {INT32_MIN, INT32_MIN + 1, -1, 1, INT32_MAX - 1, INT32_MAX, 1 << 28, -(1 << 29)};
    for (size_t i = 0; i < sizeof big / sizeof big[0]; i++) {
        for (size_t j = 0; j < sizeof big / sizeof big[0]; j++) {
            check_atan2(big[i], big[j], &worst);
        }
    }
    CHECK(worst <= 0.005);
    printf("  atan2: worst error %.5f degrees\n", worst);
}

static void
test_isqrt(void) {
    CHECK_EQ(trig_isqrt(0), 0);
    CHECK_EQ(trig_isqrt(1), 1);
    CHECK_EQ(trig_isqrt(3), 1);
    CHECK_EQ(trig_isqrt(4), 2);
    CHECK_EQ(trig_isqrt(UINT32_MAX), 65535);
    for (uint32_t r = 0; r < 65536u; r++) {
        uint32_t sq = r * r;
        CHECK_EQ(trig_isqrt(sq), r);
        if (r > 0u) {
            CHECK_EQ(trig_isqrt(sq - 1u), r - 1u);
        }
    }
    for (int i = 0; i < 100000; i++) {
        uint32_t v = rng() ^ (rng() << 16);
        uint32_t r = trig_isqrt(v);
        CHECK((uint64_t) r * r <= v);
        CHECK((uint64_t) (r + 1u) * (r + 1u) > v);
    }
}

/* Reference distance from p to segment a-b in floating point, squared. */
static double
ref_dist2_segment(point_mm_t p, point_mm_t a, point_mm_t b) {
    double abx = b.x_mm - a.x_mm, aby = b.y_mm - a.y_mm;
    double apx = p.x_mm - a.x_mm, apy = p.y_mm - a.y_mm;
    double len2 = abx * abx + aby * aby;
    double t = (len2 > 0.0) ? (apx * abx + apy * aby) / len2 : 0.0;
    if (t < 0.0) {
        t = 0.0;
    }
    if (t > 1.0) {
        t = 1.0;
    }
    double dx = a.x_mm + t * abx - p.x_mm, dy = a.y_mm + t * aby - p.y_mm;
    return dx * dx + dy * dy;
}

static point_mm_t
random_point(int16_t lo, int16_t hi) {
    return geom_point((int16_t) rng_range(lo, hi), (int16_t) rng_range(lo, hi));
}

static void
test_geom(void) {
    point_mm_t o = geom_point(0, 0);

    CHECK_EQ(geom_dist2(o, geom_point(3, 4)), 25);
    CHECK_EQ(geom_dist(o, geom_point(3, 4)), 5);
    CHECK_EQ(geom_dist(geom_point(-16000, -16000), geom_point(16000, 16000)), 45254);

    /* Segment distance: the three cases and a point segment. */
    CHECK_EQ(geom_dist2_point_segment(geom_point(5, 5), geom_point(0, 0), geom_point(10, 0)), 25);
    CHECK_EQ(geom_dist2_point_segment(geom_point(-3, 4), geom_point(0, 0), geom_point(10, 0)), 25);
    CHECK_EQ(geom_dist2_point_segment(geom_point(13, 4), geom_point(0, 0), geom_point(10, 0)), 25);
    CHECK_EQ(geom_dist2_point_segment(geom_point(3, 4), geom_point(0, 0), geom_point(0, 0)), 25);
    for (int i = 0; i < 200000; i++) {
        point_mm_t p = random_point(-3000, 3000), a = random_point(-3000, 3000), b = random_point(-3000, 3000);
        double want = ref_dist2_segment(p, a, b);
        CHECK(fabs((double) geom_dist2_point_segment(p, a, b) - want) <= 0.5 + want * 1e-12);
    }

    /* Disk tests are exact: touching is clear, one millimeter closer is not. */
    disk_t d = {100, 100, 50};
    CHECK(geom_point_clear_of_disk(geom_point(150, 100), &d));
    CHECK(!geom_point_clear_of_disk(geom_point(149, 100), &d));
    CHECK(geom_segment_clear_of_disk(geom_point(0, 50), geom_point(200, 50), &d));
    CHECK(!geom_segment_clear_of_disk(geom_point(0, 51), geom_point(200, 51), &d));
    CHECK(geom_segment_clear_of_disk(geom_point(0, 0), geom_point(20, 20), &d));
    CHECK(!geom_segment_clear_of_disk(geom_point(0, 0), geom_point(200, 200), &d)); /* passes through the center */
    for (int i = 0; i < 200000; i++) {
        point_mm_t a = random_point(-1500, 1500), b = random_point(-1500, 1500);
        disk_t r = {(int16_t) rng_range(-1500, 1500), (int16_t) rng_range(-1500, 1500), (int16_t) rng_range(0, 800)};
        double want2 = ref_dist2_segment(geom_point(r.x_mm, r.y_mm), a, b);
        double r2 = (double) r.r_mm * r.r_mm;
        if (fabs(want2 - r2) > 1e-6 * (r2 + 1.0)) { /* away from the exact boundary, where double rounding could decide */
            CHECK_EQ(geom_segment_clear_of_disk(a, b, &r), want2 >= r2);
        }
    }

    /* The board, with and without a margin. */
    CHECK(geom_point_inside_board(geom_point(0, 0), 0));
    CHECK(geom_point_inside_board(geom_point(GEOM_BOARD_X_MM, GEOM_BOARD_Y_MM), 0));
    CHECK(!geom_point_inside_board(geom_point(-1, 0), 0));
    CHECK(!geom_point_inside_board(geom_point(0, GEOM_BOARD_Y_MM + 1), 0));
    CHECK(geom_point_inside_board(geom_point(160, 160), 160));
    CHECK(!geom_point_inside_board(geom_point(159, 300), 160));
    CHECK(!geom_point_inside_board(geom_point(500, GEOM_BOARD_Y_MM - 159), 160));
    CHECK(geom_segment_inside_board(geom_point(160, 160), geom_point(856, 602), 160));
    CHECK(!geom_segment_inside_board(geom_point(160, 160), geom_point(857, 602), 160));

    /* Bearings and offsets. */
    CHECK(llabs((long long) geom_bearing(o, geom_point(100, 100)) - 45000000LL) < 5000);
    CHECK_EQ(geom_bearing(o, o), 0);
    point_mm_t q = geom_offset(geom_point(500, 300), 90000000L, 200);
    CHECK_EQ(q.x_mm, 500);
    CHECK_EQ(q.y_mm, 500);
    q = geom_offset(geom_point(500, 300), 0, -205);
    CHECK_EQ(q.x_mm, 295);
    CHECK_EQ(q.y_mm, 300);
    for (int i = 0; i < 100000; i++) {
        point_mm_t p = random_point(-2000, 2000);
        int32_t th = (int32_t) (rng() ^ (rng() << 16));
        int16_t dist = (int16_t) rng_range(-3000, 3000);
        point_mm_t r = geom_offset(p, th, dist);
        double wx = p.x_mm + dist * cos(udeg_to_rad(trig_wrap(th)));
        double wy = p.y_mm + dist * sin(udeg_to_rad(trig_wrap(th)));
        /* Q14 trig is within 2/16384, so 3000 mm can be off by 0.4 mm, plus rounding. */
        CHECK(fabs(r.x_mm - wx) <= 1.0);
        CHECK(fabs(r.y_mm - wy) <= 1.0);
    }

    /* Poses keep micrometers and round to the nearest millimeter, both signs. */
    pose_t ps = geom_pose(100, -20, 450000000L);
    CHECK_EQ(ps.x_um, 100000);
    CHECK_EQ(ps.y_um, -20000);
    CHECK_EQ(ps.th_udeg, 90000000L);
    ps.x_um = 1499;
    ps.y_um = -1500;
    CHECK_EQ(geom_pose_point(&ps).x_mm, 1);
    CHECK_EQ(geom_pose_point(&ps).y_mm, -2);
}

int
main(void) {
    test_wrap();
    test_sin_cos();
    test_atan2();
    test_isqrt();
    test_geom();
    return test_result("test_geom");
}
