/*
 * test_odom.c - checks the integer odometry in odom.c against a double
 * precision reference that is fed exactly the same encoder and gyro
 * increments, on the laptop.
 *
 * The reference uses the same model (mean wheel distance, heading change
 * from the wheels and the gyro, position advanced along the midpoint
 * heading), so any difference comes from the integer arithmetic: rounding,
 * the Q14 sine and cosine, or an overflow. How well that model describes a
 * real robot is a question for test_follow.c and for the robot itself.
 */
#include <math.h>
#include <stdlib.h>

#include "config.h"
#include "odom.h"
#include "test.h"
#include "trig.h"

static const double PI = 3.14159265358979323846;

/* ---- The reference ------------------------------------------------------------- */

typedef struct {
    double x_mm;
    double y_mm;
    double th_rad;     /* not wrapped */
    double enc_th_rad; /* the encoders alone */
} ref_t;

static double
mm_per_count(void) {
    return (double) NM_PER_COUNT / 1e6;
}

static double
track_mm(void) {
    return (double) TRACK_WIDTH_UM / 1000.0;
}

static ref_t
ref_at(double x_mm, double y_mm, double th_deg) {
    ref_t r;
    r.x_mm = x_mm;
    r.y_mm = y_mm;
    r.th_rad = th_deg * PI / 180.0;
    r.enc_th_rad = r.th_rad;
    return r;
}

static void
ref_step(ref_t *r, int32_t dl, int32_t dr, int32_t yaw_mdps, bool valid, double gyro_share) {
    double l = (double) dl * mm_per_count();
    double rr = (double) dr * mm_per_count();
    double ds = (l + rr) / 2.0;
    double d_enc = (rr - l) / track_mm();
    double d_gyro = (double) yaw_mdps * 1e-3 * ((double) CONTROL_MS / 1000.0) * PI / 180.0;
    double d = valid ? gyro_share * d_gyro + (1.0 - gyro_share) * d_enc : d_enc;
    double mid = r->th_rad + d / 2.0;

    r->x_mm += ds * cos(mid);
    r->y_mm += ds * sin(mid);
    r->th_rad += d;
    r->enc_th_rad += d_enc;
}

/* Heading difference in degrees, folded into [-180, 180). Good for differences down to -36000 degrees. */
static double
heading_err_deg(int32_t udeg, double rad) {
    double d = (double) udeg / 1e6 - rad * 180.0 / PI;
    return fmod(d + 180.0 + 360.0 * 100.0, 360.0) - 180.0;
}

/* ---- Helpers -------------------------------------------------------------------- */

static odom_t od;
static int32_t cnt_l, cnt_r; /* the encoder counts fed to the odometry */
static double worst_pos_mm;  /* over every comparison with the reference */
static double worst_th_deg;

static void
start(double x_mm, double y_mm, double th_deg, ref_t *ref) {
    pose_t p;
    p.x_um = (int32_t) lround(x_mm * 1000.0);
    p.y_um = (int32_t) lround(y_mm * 1000.0);
    p.th_udeg = (int32_t) lround(th_deg * 1e6);
    cnt_l = 1000; /* not zero, so a missing encoder reference would show */
    cnt_r = -2000;
    odom_init(&od, cnt_l, cnt_r, &p);
    *ref = ref_at(x_mm, y_mm, th_deg);
}

/* One tick for both: the odometry and the reference. */
static void
step(ref_t *ref, int32_t dl, int32_t dr, int32_t yaw_mdps, bool valid) {
    cnt_l += dl;
    cnt_r += dr;
    odom_update(&od, cnt_l, cnt_r, yaw_mdps, valid);
    ref_step(ref, dl, dr, yaw_mdps, valid && od.gyro_weight_q8 > 0u, (od.gyro_weight_q8 > 256u ? 256.0 : (double) od.gyro_weight_q8) / 256.0);
}

static double
pos_err_mm(const ref_t *ref) {
    double dx = (double) od.pose.x_um / 1000.0 - ref->x_mm;
    double dy = (double) od.pose.y_um / 1000.0 - ref->y_mm;
    return sqrt(dx * dx + dy * dy);
}

/*
 * Compare with the reference. Position within pos_tol_mm, heading within
 * th_tol_deg. The encoder heading may also be off by the rounding of the
 * per-count constant (under 1e-8 of the angle, 0.00003 degrees in ten turns).
 */
static void
compare(const ref_t *ref, double pos_tol_mm, double th_tol_deg, const char *what) {
    double pe = pos_err_mm(ref);
    double te = fabs(heading_err_deg(od.pose.th_udeg, ref->th_rad));
    double ee = fabs(heading_err_deg(od.enc_heading_udeg, ref->enc_th_rad));
    double enc_tol_deg = th_tol_deg + 1e-8 * fabs(ref->enc_th_rad) * 180.0 / PI;

    CHECK(pe <= pos_tol_mm);
    CHECK(te <= th_tol_deg);
    CHECK(ee <= enc_tol_deg);
    CHECK(od.pose.th_udeg > -TRIG_HALF_TURN && od.pose.th_udeg <= TRIG_HALF_TURN);
    CHECK(od.enc_heading_udeg > -TRIG_HALF_TURN && od.enc_heading_udeg <= TRIG_HALF_TURN);
    if (pe > pos_tol_mm || te > th_tol_deg || ee > enc_tol_deg) {
        printf("  %s: position off by %.4f mm, heading by %.6f deg, encoder heading by %.6f deg\n", what, pe, te, ee);
    }
    if (pe > worst_pos_mm) {
        worst_pos_mm = pe;
    }
    if (te > worst_th_deg) {
        worst_th_deg = te;
    }
}

/* Counts for a wheel distance in mm, the way an encoder would round it. */
static int32_t
counts(double mm) {
    return (int32_t) lround(mm / mm_per_count());
}

/* ---- Tests ---------------------------------------------------------------------- */

static void
test_init_and_constants(void) {
    ref_t ref;

    /* The start pose is taken as it is, and an unwrapped heading is wrapped. */
    pose_t p = {123456, -98765, 450000000L};
    odom_init(&od, 77, -77, &p);
    CHECK_EQ(od.pose.x_um, 123456);
    CHECK_EQ(od.pose.y_um, -98765);
    CHECK_EQ(od.pose.th_udeg, 90000000L);
    CHECK_EQ(od.enc_heading_udeg, 90000000L);
    CHECK_EQ(od.gyro_heading_udeg, 90000000L);
    CHECK_EQ(od.last_l, 77);
    CHECK_EQ(od.last_r, -77);
    CHECK_EQ(od.travel_um, 0u);
    CHECK_EQ(od.gyro_weight_q8, ODOM_GYRO_WEIGHT_Q8);
    CHECK(!od.gyro_used);

    /* No motion, no change, gyro or not. */
    odom_update(&od, 77, -77, 0, true);
    odom_update(&od, 77, -77, 0, false);
    CHECK_EQ(od.pose.x_um, 123456);
    CHECK_EQ(od.pose.y_um, -98765);
    CHECK_EQ(od.pose.th_udeg, 90000000L);

    /*
     * One count of difference between the wheels turns the robot by
     * NM_PER_COUNT / TRACK_WIDTH radians, about 0.0156 degrees here. Ten
     * thousand of them, one per update, must add up to the exact sum, not
     * to ten thousand rounded steps.
     */
    start(0, 0, 0, &ref);
    od.gyro_weight_q8 = 0;
    for (int i = 0; i < 10000; i++) {
        step(&ref, 0, 1, 0, false);
    }
    double want_deg = 10000.0 * mm_per_count() / track_mm() * 180.0 / PI;
    double got_deg = (double) od.enc_heading_udeg / 1e6 + 360.0 * floor((want_deg + 180.0) / 360.0);
    CHECK(fabs(got_deg - want_deg) < 1e-5);
    compare(&ref, 0.05, 1e-5, "one count at a time");
}

static void
test_straight_lines(void) {
    static const double headings[] = {0, 30, 45, 90, 135, 180, -60, -150, 12.345, -97.5};
    ref_t ref;

    for (size_t i = 0; i < sizeof headings / sizeof headings[0]; i++) {
        /* 1000 ticks of about 1 mm: 100 mm/s for 10 s, a full meter. */
        start(300, 200, headings[i], &ref);
        int32_t c = counts(1.0);
        for (int t = 0; t < 1000; t++) {
            step(&ref, c, c, 0, false);
        }
        compare(&ref, 0.1, 1e-6, "straight line");
        CHECK_EQ(od.pose.th_udeg, trig_wrap((int32_t) lround(headings[i] * 1e6)));
        /* And it went where a straight line goes. */
        double len = 1000.0 * (double) c * mm_per_count();
        CHECK(fabs((double) od.pose.x_um / 1000.0 - (300.0 + len * cos(headings[i] * PI / 180.0))) < 0.1);
        CHECK(fabs((double) od.pose.y_um / 1000.0 - (200.0 + len * sin(headings[i] * PI / 180.0))) < 0.1);
        CHECK(llabs((long long) od.travel_um - llround(len * 1000.0)) <= 1);

        /* Backward along the same line, back to the start. */
        for (int t = 0; t < 1000; t++) {
            step(&ref, -c, -c, 0, false);
        }
        compare(&ref, 0.1, 1e-6, "straight line back");
        CHECK(fabs((double) od.pose.x_um / 1000.0 - 300.0) < 0.1);
        CHECK(fabs((double) od.pose.y_um / 1000.0 - 200.0) < 0.1);
        /* Travel counts both directions. */
        CHECK(llabs((long long) od.travel_um - llround(2.0 * len * 1000.0)) <= 1);
    }
}

static void
test_turns_in_place(void) {
    ref_t ref;

    /* Encoders only: a quarter turn each way, and ten full turns. */
    static const double turn_deg[] = {90, -90, 180, 3600, -3600};
    for (size_t i = 0; i < sizeof turn_deg / sizeof turn_deg[0]; i++) {
        start(500, 400, 90, &ref);
        od.gyro_weight_q8 = 0;
        double wheel_mm = fabs(turn_deg[i]) * PI / 180.0 * track_mm() / 2.0;
        int32_t per_tick = counts(0.7); /* 70 mm/s at each wheel */
        int32_t total = counts(wheel_mm);
        int32_t sign = (turn_deg[i] > 0) ? 1 : -1;
        while (total > 0) {
            int32_t c = (total > per_tick) ? per_tick : total;
            step(&ref, -sign * c, sign * c, 0, false);
            total -= c;
        }
        compare(&ref, 1e-6, 1e-4, "turn in place, encoders");
        /* The center did not move at all. */
        CHECK_EQ(od.pose.x_um, 500000);
        CHECK_EQ(od.pose.y_um, 400000);
        CHECK_EQ(od.travel_um, 0u);
        /* Within one count of the asked turn. */
        double want = 90.0 + turn_deg[i];
        CHECK(fabs(heading_err_deg(od.pose.th_udeg, want * PI / 180.0)) < 0.02);
    }

    /*
     * With the gyro (the default weight is 256, the gyro alone): the wheels
     * claim about 95 degrees, as they would on a robot whose track width is
     * 5 % too small, while the gyro says 90. The pose follows the gyro
     * exactly, the encoder heading keeps what the wheels said.
     */
    start(500, 400, 0, &ref);
    CHECK_EQ(od.gyro_weight_q8, 256);
    int32_t wheel = counts(95.0 * PI / 180.0 * track_mm() / 2.0 / 100.0); /* per tick, 100 ticks */
    for (int t = 0; t < 100; t++) {
        step(&ref, -wheel, wheel, 90000, true); /* 90 deg/s for 1 s */
        CHECK(od.gyro_used);
    }
    CHECK_EQ(od.pose.th_udeg, 90000000L);
    CHECK_EQ(od.gyro_heading_udeg, 90000000L);
    CHECK(od.enc_heading_udeg > 93000000L); /* whole counts per tick make it 93.7 */
    compare(&ref, 1e-6, 1e-6, "turn in place, gyro");

    /* A turn in place with the gyro, the long way: 3600 degrees at 60 deg/s, ending exactly. */
    start(500, 400, 0, &ref);
    for (int t = 0; t < 6000; t++) {
        step(&ref, -counts(0.733), counts(0.733), 60000, true);
    }
    CHECK_EQ(od.pose.th_udeg, 0);
    CHECK_EQ(od.gyro_heading_udeg, 0);
    compare(&ref, 1e-6, 1e-6, "ten turns, gyro");
}

/* Arcs and S-curves: both wheels moving, at different speeds, with each heading source. */
static void
test_arcs_and_s_curves(void) {
    static const uint16_t weights[] = {0, 64, 128, 200, 256};
    ref_t ref;

    for (size_t w = 0; w < sizeof weights / sizeof weights[0]; w++) {
        /* A circle: the left wheel at 60 mm/s, the right at 100 mm/s, for 10 s. */
        start(400, 300, -30, &ref);
        od.gyro_weight_q8 = weights[w];
        int32_t cl = counts(0.6), cr = counts(1.0);
        double rate_mdps = ((double) (cr - cl) * mm_per_count() / track_mm()) * 180.0 / PI * 1000.0 * 100.0;
        for (int t = 0; t < 1000; t++) {
            /* The gyro reads 3 % more than the wheels, so the blend shows in the result. */
            step(&ref, cl, cr, (int32_t) lround(rate_mdps * 1.03), true);
        }
        compare(&ref, 0.1, 1e-4, "arc");

        /* An S-curve: the wheel speeds swing around 80 mm/s, the heading goes back and forth. */
        start(200, 600, 45, &ref);
        od.gyro_weight_q8 = weights[w];
        double frac_l = 0.0, frac_r = 0.0;
        for (int t = 0; t < 1000; t++) {
            double s = sin(2.0 * PI * t / 400.0);
            double vl = 0.8 * (1.0 + 0.5 * s), vr = 0.8 * (1.0 - 0.5 * s); /* mm per tick */
            /* Whole counts per tick, the remainder carried as an encoder does. */
            frac_l += vl / mm_per_count();
            frac_r += vr / mm_per_count();
            int32_t dl = (int32_t) floor(frac_l), dr = (int32_t) floor(frac_r);
            frac_l -= dl;
            frac_r -= dr;
            double true_rate = ((double) (dr - dl) * mm_per_count() / track_mm()) * 180.0 / PI * 1e5;
            step(&ref, dl, dr, (int32_t) lround(true_rate * 0.98), (t % 50) != 0); /* now and then a stale gyro sample */
        }
        compare(&ref, 0.1, 1e-4, "S-curve");
    }
}

static void
test_wrap_across_180(void) {
    ref_t ref;

    /* Heading 170, driving a left-hand curve through +180 / -180 and on past -130, and back. */
    start(500, 300, 170, &ref);
    od.gyro_weight_q8 = 0;
    int32_t prev = od.pose.th_udeg;
    int jumps = 0;
    for (int t = 0; t < 600; t++) {
        int32_t dl = (t < 300) ? counts(0.5) : counts(1.0);
        int32_t dr = (t < 300) ? counts(1.0) : counts(0.5);
        step(&ref, dl, dr, 0, false);
        /* The only large change from one tick to the next is the wrap itself. */
        if (llabs((long long) od.pose.th_udeg - prev) > 10000000LL) {
            jumps++;
            CHECK(llabs((long long) od.pose.th_udeg - prev) > 350000000LL);
        }
        prev = od.pose.th_udeg;
    }
    CHECK_EQ(jumps, 2); /* across the wrap and back */
    compare(&ref, 0.1, 1e-4, "across 180 degrees");

    /* The same with the gyro, which wraps separately. */
    start(500, 300, -179, &ref);
    for (int t = 0; t < 200; t++) {
        step(&ref, counts(0.3), counts(0.3), -20000, true); /* -20 deg/s: through -180 to +140 */
    }
    CHECK_EQ(od.pose.th_udeg, 141000000L);
    CHECK_EQ(od.gyro_heading_udeg, 141000000L);
    compare(&ref, 0.1, 1e-6, "across 180 degrees, gyro");
}

static void
test_set_pose(void) {
    ref_t ref;

    start(100, 100, 0, &ref);
    for (int t = 0; t < 100; t++) {
        step(&ref, counts(1.0), counts(1.2), 0, false);
    }
    uint32_t travel = od.travel_um;
    CHECK(travel > 100000u);

    /* A new pose. The encoder reference stays: the next update only moves by the counts since the last one. */
    pose_t p = {250000, 350000, 30000000L};
    int32_t ref_l = od.last_l, ref_r = od.last_r;
    odom_set_pose(&od, &p);
    CHECK_EQ(od.last_l, ref_l);
    CHECK_EQ(od.last_r, ref_r);
    CHECK_EQ(od.pose.x_um, 250000);
    CHECK_EQ(od.pose.y_um, 350000);
    CHECK_EQ(od.pose.th_udeg, 30000000L);
    CHECK_EQ(od.enc_heading_udeg, 30000000L);
    CHECK_EQ(od.gyro_heading_udeg, 30000000L);
    CHECK_EQ(od.travel_um, travel);

    ref = ref_at(250, 350, 30);
    for (int t = 0; t < 500; t++) {
        step(&ref, counts(1.0), counts(1.0), 0, false);
    }
    compare(&ref, 0.1, 1e-6, "after set_pose");
    CHECK(fabs((double) od.pose.x_um / 1000.0 - (250.0 + 500.0 * (double) counts(1.0) * mm_per_count() * cos(PI / 6.0))) < 0.1);

    /* Out of range values are held at the limit and the heading is wrapped. */
    pose_t far = {INT32_MAX, INT32_MIN, -270000000L};
    odom_set_pose(&od, &far);
    CHECK_EQ(od.pose.x_um, ODOM_LIMIT_UM);
    CHECK_EQ(od.pose.y_um, -ODOM_LIMIT_UM);
    CHECK_EQ(od.pose.th_udeg, 90000000L);
}

static void
test_gyro_not_valid(void) {
    ref_t ref;

    /* The gyro says the robot spins, but the sample is not valid: the encoders decide (straight on). */
    start(300, 300, 45, &ref);
    for (int t = 0; t < 300; t++) {
        step(&ref, counts(1.0), counts(1.0), 50000, false);
        CHECK(!od.gyro_used);
    }
    CHECK_EQ(od.pose.th_udeg, 45000000L);
    CHECK_EQ(od.gyro_heading_udeg, 45000000L); /* held still while not valid */
    compare(&ref, 0.1, 1e-6, "gyro not valid");

    /* Valid again: from now on the gyro decides. 30 deg/s for 1 s. */
    for (int t = 0; t < 100; t++) {
        step(&ref, counts(1.0), counts(1.0), 30000, true);
        CHECK(od.gyro_used);
    }
    CHECK_EQ(od.pose.th_udeg, 75000000L);
    CHECK_EQ(od.gyro_heading_udeg, 75000000L);
    CHECK_EQ(od.enc_heading_udeg, 45000000L);
    compare(&ref, 0.1, 1e-6, "gyro valid again");

    /* A weight of 0 ignores a valid gyro, but the gyro-only heading still runs. A weight above 256 counts as 256. */
    od.gyro_weight_q8 = 0;
    step(&ref, 0, 0, 100000, true);
    CHECK(!od.gyro_used);
    CHECK_EQ(od.pose.th_udeg, 75000000L);
    CHECK_EQ(od.gyro_heading_udeg, 76000000L);
    od.gyro_weight_q8 = 1000;
    step(&ref, 0, 0, 100000, true);
    CHECK(od.gyro_used);
    CHECK_EQ(od.pose.th_udeg, 76000000L);
}

/*
 * Rounding must not add up. Rounding every 38.148 um step to a whole
 * micrometer would lose 0.148 um per tick, which is 15 mm over 100000
 * ticks. The odometry carries what it cannot store yet, so even 100000
 * steps of a single count end up where they should.
 */
static void
test_long_run_drift(void) {
    ref_t ref;

    /* 100000 ticks of one count on each wheel, along +x where the cosine is exact. */
    start(0, 0, 0, &ref);
    for (int t = 0; t < 100000; t++) {
        step(&ref, 1, 1, 0, false);
    }
    double want_um = 100000.0 * (double) NM_PER_COUNT / 1000.0;
    CHECK(fabs((double) od.pose.x_um - want_um) <= 1.0);
    CHECK_EQ(od.pose.y_um, 0);
    CHECK(fabs((double) od.travel_um - want_um) <= 1.0);
    printf("  100000 steps of one count: %ld um, exact %.1f um, travel %lu um\n", (long) od.pose.x_um, want_um, (unsigned long) od.travel_um);

    /* A slow curve for 100000 ticks: one wheel one count per tick, the other one count every other tick. */
    start(500, 400, 10, &ref);
    od.gyro_weight_q8 = 0;
    for (int t = 0; t < 100000; t++) {
        step(&ref, (t % 2 == 0) ? 1 : 0, 1, 0, false);
    }
    compare(&ref, 0.1, 1e-4, "slow curve, 100000 ticks");

    /* The same with the gyro blended in at half, so its remainder is exercised too. */
    start(500, 400, 10, &ref);
    od.gyro_weight_q8 = 128;
    for (int t = 0; t < 100000; t++) {
        step(&ref, (t % 2 == 0) ? 1 : 0, 1, (t % 3 == 0) ? 7 : 3, true);
    }
    compare(&ref, 0.1, 1e-4, "slow curve with the gyro, 100000 ticks");
}

/* Nonsense input must stay well defined: no overflow, no undefined behavior, a bounded pose. */
static void
test_extreme_inputs(void) {
    ref_t ref;
    static const int32_t jumps[] = {INT32_MAX, INT32_MIN, 1000000, -1000000, 315, -315, 0x40000000, -0x40000001};

    start(500, 400, 0, &ref);
    uint16_t clamped_before = od.clamped;
    for (size_t i = 0; i < sizeof jumps / sizeof jumps[0]; i++) {
        for (size_t j = 0; j < sizeof jumps / sizeof jumps[0]; j++) {
            pose_t before = od.pose;
            odom_update(&od, (int32_t) ((uint32_t) od.last_l + (uint32_t) jumps[i]), (int32_t) ((uint32_t) od.last_r + (uint32_t) jumps[j]), (i % 2) ? INT32_MAX : INT32_MIN, true);
            /* At most about 12 mm of wheel travel was accepted. */
            CHECK(llabs((long long) od.pose.x_um - before.x_um) <= 12100);
            CHECK(llabs((long long) od.pose.y_um - before.y_um) <= 12100);
            CHECK(od.pose.th_udeg > -TRIG_HALF_TURN && od.pose.th_udeg <= TRIG_HALF_TURN);
        }
    }
    CHECK(od.clamped > clamped_before);

    /* Counters that wrap around are a change of one count, not a glitch. */
    start(0, 0, 0, &ref);
    od.last_l = INT32_MAX;
    od.last_r = INT32_MAX;
    odom_update(&od, INT32_MIN, INT32_MIN, 0, false);
    CHECK_EQ(od.clamped, 0);
    CHECK(od.pose.x_um >= 38 && od.pose.x_um <= 39);

    /*
     * An hour of glitches that all point the same way. The position stops at
     * the limit and nothing overflows. The counts wrap around many times,
     * which the odometry must not mind (unsigned arithmetic here too).
     */
    start(0, 0, 45, &ref);
    for (long t = 0; t < 400000; t++) {
        odom_update(&od, (int32_t) ((uint32_t) od.last_l + 1000000u), (int32_t) ((uint32_t) od.last_r + 1000000u), 0, false);
    }
    CHECK(od.pose.x_um == ODOM_LIMIT_UM);
    CHECK(od.pose.y_um == ODOM_LIMIT_UM);
    CHECK_EQ(od.clamped, UINT16_MAX); /* the counter saturates */
    CHECK(od.travel_um > 4000000000u);
    for (long t = 0; t < 2000; t++) {
        odom_update(&od, (int32_t) ((uint32_t) od.last_l - 300u), (int32_t) ((uint32_t) od.last_r - 300u), 0, false);
    }
    CHECK(od.pose.x_um < ODOM_LIMIT_UM); /* it comes back from the limit at once */
    CHECK_EQ(od.travel_um, UINT32_MAX);  /* the travel saturates too */
}

int
main(void) {
    test_init_and_constants();
    test_straight_lines();
    test_turns_in_place();
    test_arcs_and_s_curves();
    test_wrap_across_180();
    test_set_pose();
    test_gyro_not_valid();
    test_long_run_drift();
    test_extreme_inputs();
    printf("  against the double reference: worst position error %.4f mm, worst heading error %.6f deg\n", worst_pos_mm, worst_th_deg);
    return test_result("test_odom");
}
