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

#endif
