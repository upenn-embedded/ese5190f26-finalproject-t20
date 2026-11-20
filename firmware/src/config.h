/*
 * config.h - robot constants and tuning values.
 *
 * No hardware includes here: the host tests build with this file too.
 * Pin assignments are in pins.h.
 *
 * Values marked MEASURE are estimates from datasheets. Replace them with
 * numbers from the real robot (see firmware/README.md, "First power up").
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* ---- Clock and timing ---------------------------------------------------- */

#define F_CPU_HZ   24000000ul /* internal high-frequency oscillator, set in tick.c */
#define TICK_HZ    1000u      /* TCB0 interrupt rate */
#define CONTROL_HZ 100u       /* motor control and odometry task (SRS-01) */
#define CONTROL_MS (1000u / CONTROL_HZ)
#define DEBUG_BAUD 115200ul /* USART3, the Curiosity Nano's virtual COM port */

/* ---- PWM ----------------------------------------------------------------- */

#define PWM_HZ            20000ul
#define PWM_PERIOD_COUNTS (F_CPU_HZ / PWM_HZ) /* 1200 timer counts per PWM period */

/* ---- Drivetrain ---------------------------------------------------------- */

/*
 * Encoder counts per wheel revolution with 4x decoding:
 * pulses per motor revolution per channel * 4 * gear ratio.
 * MEASURE: turn a wheel ten full turns by hand and divide the count by ten.
 */
#define ENC_PULSES_PER_MOTOR_REV 7ul
#define GEAR_RATIO               100ul /* 50 for the fallback motor (Adafruit 4638) */
#define ENC_COUNTS_PER_WHEEL_REV (ENC_PULSES_PER_MOTOR_REV * 4ul * GEAR_RATIO)

/* MEASURE: roll the robot along a ruler and compare with the reported distance. */
#define WHEEL_DIAMETER_UM 34000ul

/*
 * Wheel travel per encoder count in nanometers: pi * diameter / counts per
 * revolution, rounded. Integer math (pi as 3141592654 / 1e9) so this is a
 * constant expression with no floating point.
 */
#define NM_PER_COUNT ((uint32_t) ((3141592654ull * WHEEL_DIAMETER_UM / 1000000ull + ENC_COUNTS_PER_WHEEL_REV / 2ull) / ENC_COUNTS_PER_WHEEL_REV))

/*
 * +1 or -1. Set these so that a positive duty drives the robot forward and
 * forward motion counts up, on both wheels. The bring-up steps check this.
 */
#define MOTOR_LEFT_SIGN  (+1)
#define MOTOR_RIGHT_SIGN (+1)
#define ENC_LEFT_SIGN    (+1)
#define ENC_RIGHT_SIGN   (+1)

/* ---- Speeds (README 5.1) -------------------------------------------------- */

#define CRUISE_SPEED_MM_S 100
#define PUSH_SPEED_MM_S   60
#define MAX_SPEED_MM_S    300 /* commands above this are rejected */

/* ---- Wheel speed loop ----------------------------------------------------- */

/*
 * The window the PI loop measures speed over, in control ticks. Two ticks
 * span more than one motor revolution at the push speed, which averages out
 * the uneven edge spacing of the magnetic encoder.
 */
#define CTRL_SPEED_WINDOW_TICKS 2u
/* The window for the reported "measured wheel speed" (README 5.1): 100 ms. */
#define LOG_SPEED_WINDOW_TICKS 10u

/*
 * Default gains. Speeds are in 0.1 mm/s and duty in PWM counts (1200 = 100 %),
 * and the Q8 values are multiplied by 256.
 *
 * The loop is a plain PI with no feedforward by default. In simulation over
 * a wide range of motors (test/test_drive_sim.c) that was the most robust
 * choice: a feedforward term that is 20 % too high overshoots the SRS-02
 * band before the integrator can pull it back.
 *
 * The rule the defaults follow, with k the motor's speed per duty count:
 *   KP = PI_LOOP_GAIN / k        and        KI = KP / PI_INTEGRAL_TIME
 * The numbers below assume k = 1.4 (0.14 mm/s per duty count).
 * MEASURE: run the duty sweep ("w"). It measures k on the real robot and
 * prints the "g" command that applies this rule, with no reflash needed.
 * Copy the values back here once they work.
 */
#define PI_LOOP_GAIN_X10    20 /* loop gain 2.0 */
#define PI_INTEGRAL_TIME_MS 80
#define PI_KP_Q8            366  /* 1.43 duty counts per 0.1 mm/s */
#define PI_KI_Q8            4571 /* 17.9 duty counts per second per 0.1 mm/s */
#define PI_KFF_Q8           0
#define PI_FF_OFFSET        0

/* ---- Stall protection ------------------------------------------------------ */

/* README 5.1: a stall is a wheel below 20 % of its commanded speed for 400 ms. */
#define STALL_PERCENT 20
#define STALL_TICKS   40u

/* ---- Bench test modes ------------------------------------------------------ */

#define DEFAULT_CMD_MS      3000u /* how long "d" and "v" run if no time is given */
#define MAX_CMD_MS          30000u
#define STEP_PRE_TICKS      20u   /* at rest before the step, so the log shows the edge */
#define STEP_POST_TICKS     30u   /* after the stop */
#define STEP_HOLD_MS        2500u /* default hold: SRS-02 needs 300 ms + 2 s */
#define SWEEP_STAGES        10u   /* duty staircase steps, up to the requested maximum */
#define SWEEP_STAGE_TICKS   60u   /* 0.6 s per step */
#define SWEEP_MIN_SPEED_X10 100   /* 10 mm/s: slower points are left out of the fit */

/* ---- Straight run ---------------------------------------------------------- */

#define RUN_ACCEL_X10_PER_TICK 30  /* 300 mm/s^2 ramp up */
#define RUN_MIN_SPEED_X10      200 /* 20 mm/s: the speed at the moment of stopping */
#define RUN_TAPER_PER_S        3   /* slow down by 3 mm/s for every mm left to go */
#define RUN_SYNC_X10_PER_COUNT 2   /* 0.2 mm/s of correction per count of left/right mismatch */
#define RUN_POST_TICKS         50u
#define RUN_MAX_MM             2000

/* ---- Cliff sensors -------------------------------------------------------- */

/*
 * QRE1113 analog breakout: the less light comes back, the HIGHER the voltage.
 * A surface under the sensor reads low and an edge reads high. The values are
 * 12-bit ADC counts with VDD as the reference.
 * MEASURE on the real mat at the mounted height before any run on a table.
 * The MCU pull-ups are on, so calibrate with them on as well.
 */
#define CLIFF_TRIP_RAW  3000u /* at or above this, the sensor sees an edge */
#define CLIFF_CLEAR_RAW 2800u /* at or below this, it sees the surface again */
#define CLIFF_STALE_MS  3u    /* no fresh ADC scan for this long locks the motors */

/* ---- IMU ------------------------------------------------------------------ */

#define IMU_ADDRESS         0x6au /* Adafruit LSM6DSOX with SA0 low, 0x6b if high */
#define IMU_CAL_MS          2000ul
#define IMU_CAL_MIN_SAMPLES 200u
#define IMU_CAL_SPREAD_RAW  200 /* 1.75 deg/s peak to peak allowed during calibration */
#define IMU_STALE_MS        100ul

/* ---- Odometry (Sprint 2) ----------------------------------------------------- */

/*
 * Distance between the contact points of the two wheels. The odometry turns
 * the difference of the wheel distances into a heading change with it.
 * MEASURE: with ODOM_GYRO_WEIGHT_Q8 at 0, turn in place by ten full turns
 * ("u 3600") and scale this by the reported turn divided by the true one.
 */
#define TRACK_WIDTH_UM 140000l

/*
 * +1 or -1, so that turning the robot counterclockwise (seen from above)
 * makes the gyro rate positive. MEASURE: turn the robot by hand with "y 1"
 * running and look at the sign of the yaw rate.
 */
#define GYRO_SIGN (+1)

/*
 * How much of each heading change comes from the gyro, Q8. 256 is the gyro
 * alone, which keeps wheel slip during a push out of the heading. 0 is the
 * encoders alone. Without a calibrated gyro the encoders are always used.
 */
#define ODOM_GYRO_WEIGHT_Q8 256

/* ---- Robot and object geometry for planning (README 5.1) ------------------------ */

/*
 * All measured from the midpoint between the wheels, the point the robot
 * turns about and the point the odometry tracks.
 * MEASURE every value on the assembled robot and the reference block.
 */
#define ROBOT_RADIUS_MM  145 /* to the farthest point of the body or the blade corners */
#define BLADE_OFFSET_MM  120 /* to the front face of the blade */
#define OBJECT_HALF_MM   25  /* reference block, center to the face the blade touches */
#define OBJECT_RADIUS_MM 30  /* reference block, center to its farthest corner */
#define CLEARANCE_MM     15  /* extra room for odometry and photo errors */

/* The planners keep the robot center this far from every board edge and from every object center. */
#define EDGE_CLEARANCE_MM  (ROBOT_RADIUS_MM + CLEARANCE_MM)
#define OBSTACLE_RADIUS_MM (ROBOT_RADIUS_MM + OBJECT_RADIUS_MM + CLEARANCE_MM)

/* HOME (README 5.1): the robot center near the front left corner, facing along +y. MEASURE: the mark on the mat. */
#define HOME_X_MM        175
#define HOME_Y_MM        175
#define HOME_HEADING_DEG 90

/* ---- Path planning (SRS-05) ------------------------------------------------------ */

#define GRID_CELL_MM         50
#define PLAN_STEP_EXPANSIONS 4u    /* grid cells A* expands per pass of the main loop */
#define PLAN_TIMEOUT_MS      2000u /* SRS-05: every planning request is answered within 2 s */

/* ---- Following a route ------------------------------------------------------------ */

#define FOLLOW_TURN_RATE_DEG_S   60  /* fastest turn in place */
#define FOLLOW_TURN_ACCEL_DEG_S2 180 /* how quickly a turn speeds up and slows down */
#define FOLLOW_ACCEL_MM_S2       300 /* the same for driving straight, like the "r" run */
#define FOLLOW_MIN_SPEED_MM_S    20  /* slowest wheel speed that still moves reliably */
#define FOLLOW_TURN_TOL_MDEG     1000 /* a turn is finished within 1 degree */
#define FOLLOW_POS_TOL_MM        5    /* a point is reached within 5 mm */
#define FOLLOW_REALIGN_DEG       25   /* heading error that stops a straight leg for a turn in place */
#define FOLLOW_LOOKAHEAD_MM      80   /* how far ahead on the line the steering aims */

/* ---- Pushing (README planner states) ---------------------------------------------- */

#define APPROACH_GAP_MM 60                                  /* blade to block when the robot is lined up */
#define CONTACT_DIST_MM (BLADE_OFFSET_MM + OBJECT_HALF_MM)  /* block center to robot center while pushing */
#define STAGING_DIST_MM (CONTACT_DIST_MM + APPROACH_GAP_MM) /* block center to robot center at the staging pose */

#define PUSH_MIN_MM           10   /* a block closer than this to its target is not pushed along that axis */
#define TARGET_TOL_MM         50   /* README 5.1: the target region */
#define REPOSITION_COST_MM    400  /* what a second push segment adds to a candidate's cost */
#define BLOCK_EDGE_MARGIN_MM  (OBJECT_RADIUS_MM + 10) /* a pushed block's center to any board edge */
#define BLOCK_GAP_MM          10   /* between a pushed block and any other object */
#define APPROACH_OVERSHOOT_MM 40   /* travel past the expected contact point before giving up */
#define PUSH_LOST_MS          300u /* contact lost for this long during a push stops it */
#define RETREAT_MM            120  /* back off along the push line after a push */
#define BLOCKED_BACKOFF_MM    30   /* README planner states: back off after an overload or stall */

#if STAGING_DIST_MM < OBSTACLE_RADIUS_MM
#error "The staging pose must lie outside the block's keep-out circle"
#endif
#if CONTACT_DIST_MM + RETREAT_MM < OBSTACLE_RADIUS_MM
#error "After the retreat the robot must be outside the block's keep-out circle"
#endif

/* ---- Tracking mode of the drive (follower and mission) ------------------------------ */

#define DRIVE_TRACK_WATCHDOG_TICKS 3u /* no new setpoint for this many ticks brakes the motors */
#define DRIVE_TRACK_SLEW_X10       60 /* largest speed-up per tick in 0.1 mm/s (600 mm/s^2); slowing down is never limited */

/* ---- Blade force sensor (FSR) ------------------------------------------------------ */

/*
 * 1 reads the FSR through OP1 as a unity-gain buffer (PD4 in, PD5 out), 0
 * reads the divider on PD4 directly. The pinout guide shows both.
 */
#define FSR_USE_BUFFER 1

/*
 * The divider voltage rises with force. ADC counts at known loads on the
 * center of the blade, in mN. The values assume a 10 k resistor to GND and
 * the datasheet curve of the round FSR.
 * MEASURE (HRS-05): five readings at each load with calibrated weights.
 */
#define FSR_CAL_POINTS 5u
#define FSR_CAL_RAW    {0u, 1024u, 2048u, 2730u, 3413u}
#define FSR_CAL_MN     {0, 500, 1000, 2000, 5000}

/* README 5.1: contact at 0.5 N, overload at 2.0 N. Raw counts, each with a lower level to release. */
#define BLADE_CONTACT_RAW       1024u
#define BLADE_CONTACT_OFF_RAW   820u
#define BLADE_OVERLOAD_RAW      2730u
#define BLADE_OVERLOAD_OFF_RAW  2500u
#define BLADE_CONTACT_TICKS     2u /* ticks in a row above the level before contact is flagged (SRS-06: 100 ms) */
#define BLADE_RELEASE_TICKS     5u
#define BLADE_OVERLOAD_TICKS    3u /* SRS-11: 600 ms from 2.0 N to stopped */

/* ---- Forward IR range sensor (Sharp GP2Y0A41SK0F) ----------------------------------- */

/*
 * The sensor runs from 5 V and reaches the ADC through a 10 k / 10 k
 * divider. ADC counts at known distances from the sensor face to the
 * reference block, from near to far. Past the last point nothing is in range.
 * MEASURE (HRS-06): the block centered ahead at each distance.
 */
#define IR_CAL_POINTS 6u
#define IR_CAL_RAW    {1706u, 1272u, 807u, 558u, 434u, 279u}
#define IR_CAL_MM     {40, 60, 100, 150, 200, 300}
#define IR_TO_BLADE_MM 60 /* sensor face to the blade face along the heading. MEASURE */

/* ---- 5 V rail monitor ------------------------------------------------------------ */

#define RAIL_DIVIDER_X100 200 /* 10 k / 10 k: the rail is twice the ADC voltage */

/* ---- Mission ----------------------------------------------------------------------- */

#define MISSION_REQUIRE_GYRO   1  /* refuse to start a run before the gyro bias is calibrated */
#define MISSION_MAX_OBSTACLES  3u /* other objects ("f") the planner steers around */
#define MISSION_MAX_SEGMENTS   2u /* push segments per object */

#endif
