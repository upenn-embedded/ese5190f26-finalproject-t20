/*
 * drive.h - the 100 Hz motion task: wheel speed estimate, PI loops and the
 * bench test modes used to validate SRS-02 and the 500 mm straight run.
 *
 * drive.c touches hardware only through motor.h and encoder.h, so the host
 * simulation in test/ links the same file against a motor model.
 *
 * All speeds are int16 in 0.1 mm/s ("x10"). Duties are signed PWM counts,
 * -MOTOR_DUTY_MAX .. +MOTOR_DUTY_MAX.
 */
#ifndef DRIVE_H
#define DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "pi.h"

typedef enum {
    DRIVE_IDLE = 0, /* motors braked */
    DRIVE_DUTY,     /* open loop, fixed duty */
    DRIVE_SPEED,    /* closed loop, fixed wheel speeds */
    DRIVE_STEP,     /* SRS-02 step test: rest, step to a speed, hold, stop */
    DRIVE_RUN,      /* straight run of a set distance */
    DRIVE_SWEEP,    /* open-loop duty staircase, to measure the duty-to-speed map */
} drive_mode_t;

typedef enum {
    DRIVE_EV_NONE = 0,
    DRIVE_EV_STEP_DONE,   /* a = commanded speed x10 */
    DRIVE_EV_RUN_DONE,    /* a, b = left, right distance in 0.1 mm, c = duration in ms */
    DRIVE_EV_RUN_TIMEOUT, /* the run hit its time limit: same fields as RUN_DONE */
    DRIVE_EV_SWEEP_POINT, /* a = duty, b, c = left, right speed x10 at that duty */
    DRIVE_EV_SWEEP_DONE,
    DRIVE_EV_TIMEOUT, /* a DUTY or SPEED command ran for its full time */
    DRIVE_EV_STALL,   /* a = 0 for the left wheel, 1 for the right */
    DRIVE_EV_LOCKED,  /* the motor interlock tripped while moving */
} drive_event_type_t;

typedef struct {
    drive_event_type_t type;
    int32_t a;
    int32_t b;
    int32_t c;
} drive_event_t;

typedef struct {
    uint8_t mode;      /* drive_mode_t */
    bool logging;      /* a test mode is active and wants telemetry on */
    int16_t set_l_x10; /* commanded wheel speeds, 0 in the open-loop modes */
    int16_t set_r_x10;
    int16_t spd_l_x10; /* measured wheel speeds, 100 ms average */
    int16_t spd_r_x10;
    int16_t duty_l;
    int16_t duty_r;
    int32_t pos_l; /* encoder counts since drive_zero_position() */
    int32_t pos_r;
} drive_status_t;

void drive_init(void);

/* Run once per 10 ms control tick, as early in the tick as possible. */
void drive_task(void);

/* Brake both motors and go idle. Safe to call at any time from the main loop. */
void drive_stop(void);

/*
 * Commands. Each returns false and changes nothing if an argument is out of
 * range or the motor interlock is set. A new command replaces the old one.
 */
bool drive_cmd_duty(int16_t left_permille, int16_t right_permille, uint16_t duration_ms);
bool drive_cmd_speed(int16_t left_mm_s, int16_t right_mm_s, uint16_t duration_ms);
bool drive_cmd_step(int16_t mm_s, uint16_t hold_ms);
bool drive_cmd_run(int16_t distance_mm, int16_t mm_s);
bool drive_cmd_sweep(int16_t max_permille);

void drive_zero_position(void);

const drive_status_t *drive_status(void);

/* The gains both wheels use. Edit them only while the drive is idle. */
pi_gains_t *drive_gains(void);

/* Pop the oldest pending event. Returns false if there is none. */
bool drive_poll_event(drive_event_t *ev);

#endif
