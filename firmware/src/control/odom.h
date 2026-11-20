/*
 * odom.h - dead reckoning: the robot's pose from the wheel encoders and the gyro.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * odom_update() runs once per 10 ms control tick, after drive_task(), with
 * the encoder counts that drive_task() latched (drive_counts()) and the
 * gyro's yaw rate. Per tick:
 *
 *   - the count changes times NM_PER_COUNT give each wheel's distance, and
 *     the robot center moves by their mean
 *   - the heading change is ODOM_GYRO_WEIGHT_Q8 / 256 of the gyro's change
 *     plus the rest from the encoders, (right - left) / TRACK_WIDTH_UM. When
 *     the gyro sample is not valid the encoders alone are used
 *   - the center advances along the heading halfway through that change
 *
 * Units: the pose is in micrometers and microdegrees in the board frame
 * (README 5.1, see geom.h). The yaw rate is in millidegrees per second,
 * counterclockwise positive: the caller applies GYRO_SIGN and decides
 * whether the sample is valid (IMU ready and the sample fresh).
 *
 * Every step is added at full resolution, and whatever is below the stored
 * resolution is carried to the next update, so thousands of small steps add
 * up to the exact sum instead of drifting away from it.
 */
#ifndef ODOM_H
#define ODOM_H

#include <stdbool.h>
#include <stdint.h>

#include "geom.h"

typedef struct {
    pose_t pose;               /* the estimate, micrometers and microdegrees. Change it with odom_set_pose(). */
    int64_t x_acc;             /* the position in 2^-31 um. pose.x_um and pose.y_um are these, rounded. */
    int64_t y_acc;             /*   (held within +/-ODOM_LIMIT_UM, so no sum can overflow) */
    int32_t enc_rem;           /* encoder heading change not applied yet, 1/4096 udeg, 0..4095 */
    int32_t fuse_rem;          /* blended heading change not applied yet, 1/256 udeg, 0..255 */
    uint32_t travel_rem;       /* center travel not counted in travel_um yet, 2^-17 um */
    int32_t last_l, last_r;    /* encoder counts at the previous update */
    int32_t enc_heading_udeg;  /* heading from the encoders alone, kept for comparison */
    int32_t gyro_heading_udeg; /* heading from the gyro alone. It holds still while the gyro is not valid. */
    uint32_t travel_um;        /* total distance driven by the center, both directions */
    uint16_t gyro_weight_q8;   /* share of the gyro in each heading change, 256 = gyro only. odom_init() sets ODOM_GYRO_WEIGHT_Q8. */
    uint16_t clamped;          /* updates where a wheel moved further than ODOM_MAX_STEP_UM, which cannot be real motion */
    bool gyro_used;            /* the last update took its heading change from the gyro */
} odom_t;

/* The position limit, far outside any board: +/-1000 m. */
#define ODOM_LIMIT_UM 1000000000L

/* Start at the pose start, with the encoder reference at the given counts. */
void odom_init(odom_t *o, int32_t count_l, int32_t count_r, const pose_t *start);

/*
 * Put the robot at a new pose, for example at HOME. Keeps the encoder
 * reference and the travel. The encoder-only and gyro-only headings restart
 * from the new heading too.
 */
void odom_set_pose(odom_t *o, const pose_t *p);

/*
 * One control tick. count_l and count_r are the latched counts. A count
 * change of more than ODOM_MAX_STEP_UM of wheel travel in one tick is
 * clamped to that and counted in clamped, so a glitch cannot overflow
 * anything. yaw_mdps is clamped to the gyro's largest range.
 */
void odom_update(odom_t *o, int32_t count_l, int32_t count_r, int32_t yaw_mdps, bool yaw_valid);

#endif
