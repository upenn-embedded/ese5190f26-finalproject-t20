#include "odom.h"

#include "config.h"
#include "trig.h"

/* Tunable: belongs in config.h */
#define ODOM_MAX_STEP_UM  12000L   /* more wheel travel than this in one tick (1.2 m/s) is a glitch, not motion */
#define ODOM_MAX_YAW_MDPS 2000000L /* the LSM6DSOX's widest range, 2000 deg/s */

/* Wheel travel per encoder count in 2^-16 um: NM_PER_COUNT * 65536 / 1000, rounded (off by under 2e-7 of a count). */
#define UM_PER_COUNT_Q16 ((int32_t) (((uint64_t) NM_PER_COUNT * 65536u + 500u) / 1000u))

/* The largest count change per tick odom_update() accepts from one wheel. */
#define MAX_STEP_COUNTS ((int32_t) ((ODOM_MAX_STEP_UM * 1000L) / (int32_t) NM_PER_COUNT))

/*
 * Heading change for one count of difference between the wheels, in
 * 1/4096 udeg: NM_PER_COUNT / (TRACK_WIDTH_UM * 1000) radians times
 * 57295779.5 udeg per radian (180 / pi * 1e6, written here times 10).
 */
#define UDEG_PER_DIFF_Q12 ((int32_t) (((uint64_t) NM_PER_COUNT * 4096u * 572957795u + (uint64_t) TRACK_WIDTH_UM * 5000u) / ((uint64_t) TRACK_WIDTH_UM * 10000u)))

/* Twice the center travel of one tick, in 2^-16 um, is at most 2 * MAX_STEP_COUNTS * UM_PER_COUNT_Q16. It must fit in int32. */
typedef char odom_step_fits_in_int32[(2LL * MAX_STEP_COUNTS * UM_PER_COUNT_Q16 < 2147483647LL) ? 1 : -1];

#define ACC_ONE   (1LL << 31)               /* one micrometer in the position accumulators */
#define ACC_LIMIT (ODOM_LIMIT_UM * ACC_ONE) /* 2.1e18, well inside int64 */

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

/* floor(v / 2^bits). Shifts only ever see values that are not negative. The result must fit in int32. */
static int32_t
floor_shift(int64_t v, unsigned bits) {
    if (v >= 0) {
        return (int32_t) (v >> bits);
    }
    return (int32_t) -((-v + ((1LL << bits) - 1)) >> bits);
}

/* v / 2^31 rounded to the nearest integer, halves away from zero. |v| <= ACC_LIMIT. */
static int32_t
acc_to_um(int64_t v) {
    if (v >= 0) {
        return (int32_t) ((v + (ACC_ONE / 2)) >> 31);
    }
    return (int32_t) -((-v + (ACC_ONE / 2)) >> 31);
}

static int64_t
acc_clamp(int64_t v) {
    if (v > ACC_LIMIT) {
        return ACC_LIMIT;
    }
    if (v < -ACC_LIMIT) {
        return -ACC_LIMIT;
    }
    return v;
}

void
odom_init(odom_t *o, int32_t count_l, int32_t count_r, const pose_t *start) {
    o->last_l = count_l;
    o->last_r = count_r;
    o->travel_um = 0;
    o->travel_rem = 0;
    o->clamped = 0;
    o->gyro_used = false;
    o->gyro_weight_q8 = ODOM_GYRO_WEIGHT_Q8;
    odom_set_pose(o, start);
}

void
odom_set_pose(odom_t *o, const pose_t *p) {
    int32_t x = clamp32(p->x_um, -ODOM_LIMIT_UM, ODOM_LIMIT_UM);
    int32_t y = clamp32(p->y_um, -ODOM_LIMIT_UM, ODOM_LIMIT_UM);
    int32_t th = trig_wrap(p->th_udeg);

    o->x_acc = (int64_t) x * ACC_ONE;
    o->y_acc = (int64_t) y * ACC_ONE;
    o->pose.x_um = x;
    o->pose.y_um = y;
    o->pose.th_udeg = th;
    o->enc_heading_udeg = th;
    o->gyro_heading_udeg = th;
    o->enc_rem = 0;
    o->fuse_rem = 0;
}

/* The count change since last time. Unsigned subtraction, so a counter that wrapped still gives the right difference. */
static int32_t
count_step(int32_t now, int32_t before, bool *clamped) {
    int32_t d = (int32_t) ((uint32_t) now - (uint32_t) before);

    if (d > MAX_STEP_COUNTS || d < -MAX_STEP_COUNTS) {
        *clamped = true;
        return (d > 0) ? MAX_STEP_COUNTS : -MAX_STEP_COUNTS;
    }
    return d;
}

void
odom_update(odom_t *o, int32_t count_l, int32_t count_r, int32_t yaw_mdps, bool yaw_valid) {
    bool clamped = false;
    int32_t dl = count_step(count_l, o->last_l, &clamped);
    int32_t dr = count_step(count_r, o->last_r, &clamped);

    o->last_l = count_l;
    o->last_r = count_r;
    if (clamped && o->clamped < UINT16_MAX) {
        o->clamped++;
    }

    /* Heading change from the wheels. What is below one microdegree waits in enc_rem for the next update. */
    int64_t enc_q12 = (int64_t) (dr - dl) * UDEG_PER_DIFF_Q12 + o->enc_rem;
    int32_t d_enc = floor_shift(enc_q12, 12);
    o->enc_rem = (int32_t) (enc_q12 - (int64_t) d_enc * 4096);

    /* Heading change from the gyro: a rate in mdeg/s over CONTROL_MS ms is exactly rate * CONTROL_MS udeg. */
    int32_t d_gyro = clamp32(yaw_mdps, -ODOM_MAX_YAW_MDPS, ODOM_MAX_YAW_MDPS) * (int32_t) CONTROL_MS;

    /* The heading change used: the gyro's share of the gyro, the rest from the wheels. */
    int32_t d_th = d_enc;
    o->gyro_used = yaw_valid && o->gyro_weight_q8 > 0u;
    if (o->gyro_used) {
        int32_t w = (o->gyro_weight_q8 > 256u) ? 256 : (int32_t) o->gyro_weight_q8;
        int64_t mix = (int64_t) w * d_gyro + (int64_t) (256 - w) * d_enc + o->fuse_rem;
        d_th = floor_shift(mix, 8);
        o->fuse_rem = (int32_t) (mix - (int64_t) d_th * 256);
    }
    if (yaw_valid) {
        o->gyro_heading_udeg = trig_wrap(o->gyro_heading_udeg + d_gyro);
    }
    o->enc_heading_udeg = trig_wrap(o->enc_heading_udeg + d_enc);

    /*
     * The center moves along the heading halfway through the change. ds2 is
     * twice the center travel in 2^-16 um, and times a Q14 cosine that is
     * the step in 2^-31 um, added exactly.
     */
    int32_t mid = trig_wrap(o->pose.th_udeg + d_th / 2);
    int32_t ds2 = (dl + dr) * UM_PER_COUNT_Q16;
    o->x_acc = acc_clamp(o->x_acc + (int64_t) ds2 * trig_cos(mid));
    o->y_acc = acc_clamp(o->y_acc + (int64_t) ds2 * trig_sin(mid));
    o->pose.x_um = acc_to_um(o->x_acc);
    o->pose.y_um = acc_to_um(o->y_acc);
    o->pose.th_udeg = trig_wrap(o->pose.th_udeg + d_th);

    /* |ds2| is the center travel in 2^-17 um. Whole micrometers go to travel_um, the 17 bits below wait. */
    o->travel_rem += (uint32_t) ((ds2 < 0) ? -ds2 : ds2);
    uint32_t whole = o->travel_rem >> 17;
    o->travel_rem &= 0x1ffffu;
    o->travel_um = (o->travel_um > UINT32_MAX - whole) ? UINT32_MAX : o->travel_um + whole;
}
