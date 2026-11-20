#include "drive.h"

#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "speed.h"

#define EVENT_QUEUE_LEN 4u /* power of two */

/* The step test and the straight run each move through phases. */
enum { PHASE_PRE = 0, PHASE_ACTIVE, PHASE_POST };

static drive_status_t st;
static pi_gains_t gains;
static pi_state_t pi_l, pi_r;
static speed_est_t est_l, est_r;

static uint8_t phase;
static uint16_t ticks_left;  /* time left in the current mode or phase */
static uint16_t ticks_run;   /* time since the current command started moving */
static int16_t target_l_x10; /* SPEED and STEP: the commanded speeds */
static int16_t target_r_x10;
static int16_t open_duty_l; /* DUTY and SWEEP: the commanded duties */
static int16_t open_duty_r;
static uint16_t hold_ticks; /* STEP: length of the hold phase */
static uint8_t stall_l, stall_r;

static int32_t origin_l, origin_r; /* encoder counts at drive_zero_position() */
static int32_t last_l, last_r;     /* encoder counts at the last control tick */

static int32_t run_start_l, run_start_r; /* RUN: counts when the run began */
static int32_t run_target_counts;        /* RUN: distance to cover, always positive */
static int8_t run_dir;                   /* RUN: +1 forward, -1 reverse */
static int16_t run_cruise_x10;
static int16_t run_v_x10; /* RUN: current ramped speed, always positive */

static uint8_t sweep_stage;
static int16_t sweep_step_duty;

static int16_t track_want_l; /* TRACK: the newest setpoints from drive_track_set(), clamped */
static int16_t track_want_r;
static uint8_t track_age; /* TRACK: drive_task() runs since the last drive_track_set() */

static drive_event_t events[EVENT_QUEUE_LEN];
static uint8_t ev_head, ev_count;

static void
push_event(drive_event_type_t type, int32_t a, int32_t b, int32_t c) {
    if (ev_count >= EVENT_QUEUE_LEN) {
        return; /* nobody is reading the events, so drop the newest */
    }
    drive_event_t *e = &events[(uint8_t) ((ev_head + ev_count) & (EVENT_QUEUE_LEN - 1u))];
    e->type = type;
    e->a = a;
    e->b = b;
    e->c = c;
    ev_count++;
}

bool
drive_poll_event(drive_event_t *ev) {
    if (ev_count == 0u) {
        return false;
    }
    *ev = events[ev_head];
    ev_head = (uint8_t) ((ev_head + 1u) & (EVENT_QUEUE_LEN - 1u));
    ev_count--;
    return true;
}

static uint16_t
ms_to_ticks(uint16_t ms) {
    return (uint16_t) (((uint32_t) ms + CONTROL_MS - 1u) / CONTROL_MS);
}

static int16_t
abs16(int16_t v) {
    return (v < 0) ? (int16_t) -v : v;
}

/* Forget everything the speed loops remember, so the next command starts from rest. */
static void
reset_loops(void) {
    pi_reset(&pi_l);
    pi_reset(&pi_r);
    stall_l = 0;
    stall_r = 0;
    st.set_l_x10 = 0;
    st.set_r_x10 = 0;
}

/* Brake, forget the loops and go idle. why is a drive_stop_t, kept in the status. */
static void
go_idle(uint8_t why) {
    motor_brake();
    reset_loops();
    st.mode = DRIVE_IDLE;
    st.logging = false;
    st.duty_l = 0;
    st.duty_r = 0;
    st.stop = why;
}

static void
start_mode(drive_mode_t mode, bool logging) {
    reset_loops();
    ticks_run = 0;
    phase = PHASE_PRE;
    st.mode = (uint8_t) mode;
    st.logging = logging;
    st.stop = DRIVE_STOP_NONE;
}

void
drive_init(void) {
    gains.kp_q8 = PI_KP_Q8;
    gains.ki_q8 = PI_KI_Q8;
    gains.kff_q8 = PI_KFF_Q8;
    gains.ff_offset = PI_FF_OFFSET;
    gains.out_max = MOTOR_DUTY_MAX;
    gains.rate_hz = CONTROL_HZ;

    encoder_get_latched(&last_l, &last_r);
    origin_l = last_l;
    origin_r = last_r;
    speed_init(&est_l, last_l, NM_PER_COUNT, CONTROL_HZ);
    speed_init(&est_r, last_r, NM_PER_COUNT, CONTROL_HZ);

    ev_head = 0;
    ev_count = 0;
    go_idle(DRIVE_STOP_NONE);
}

void
drive_stop(void) {
    /* An idle drive keeps the reason it stopped for: a stall or a lock must stay visible. */
    go_idle((st.mode != DRIVE_IDLE) ? (uint8_t) DRIVE_STOP_COMMAND : st.stop);
}

void
drive_counts(int32_t *left, int32_t *right) {
    *left = last_l;
    *right = last_r;
}

void
drive_zero_position(void) {
    origin_l = last_l;
    origin_r = last_r;
    st.pos_l = 0;
    st.pos_r = 0;
}

const drive_status_t *
drive_status(void) {
    return &st;
}

pi_gains_t *
drive_gains(void) {
    return &gains;
}

/* ---- Commands -------------------------------------------------------------- */

static bool
speed_ok(int16_t mm_s) {
    return mm_s >= -MAX_SPEED_MM_S && mm_s <= MAX_SPEED_MM_S;
}

static int16_t
permille_to_duty(int16_t permille) {
    return (int16_t) (((int32_t) permille * MOTOR_DUTY_MAX) / 1000);
}

bool
drive_cmd_duty(int16_t left_permille, int16_t right_permille, uint16_t duration_ms) {
    if (motor_locked() || left_permille < -1000 || left_permille > 1000 || right_permille < -1000 || right_permille > 1000 || duration_ms == 0u || duration_ms > MAX_CMD_MS) {
        return false;
    }
    start_mode(DRIVE_DUTY, false);
    open_duty_l = permille_to_duty(left_permille);
    open_duty_r = permille_to_duty(right_permille);
    ticks_left = ms_to_ticks(duration_ms);
    return true;
}

bool
drive_cmd_speed(int16_t left_mm_s, int16_t right_mm_s, uint16_t duration_ms) {
    if (motor_locked() || !speed_ok(left_mm_s) || !speed_ok(right_mm_s) || duration_ms == 0u || duration_ms > MAX_CMD_MS) {
        return false;
    }
    start_mode(DRIVE_SPEED, false);
    target_l_x10 = (int16_t) (left_mm_s * 10);
    target_r_x10 = (int16_t) (right_mm_s * 10);
    ticks_left = ms_to_ticks(duration_ms);
    return true;
}

bool
drive_cmd_step(int16_t mm_s, uint16_t hold_ms) {
    if (motor_locked() || !speed_ok(mm_s) || mm_s == 0 || hold_ms == 0u || hold_ms > MAX_CMD_MS) {
        return false;
    }
    start_mode(DRIVE_STEP, true);
    target_l_x10 = (int16_t) (mm_s * 10);
    target_r_x10 = target_l_x10;
    hold_ticks = ms_to_ticks(hold_ms);
    ticks_left = STEP_PRE_TICKS;
    return true;
}

bool
drive_cmd_run(int16_t distance_mm, int16_t mm_s) {
    if (motor_locked() || distance_mm == 0 || distance_mm < -RUN_MAX_MM || distance_mm > RUN_MAX_MM || mm_s <= 0 || mm_s > MAX_SPEED_MM_S) {
        return false;
    }
    start_mode(DRIVE_RUN, true);
    run_dir = (distance_mm > 0) ? 1 : -1;
    run_target_counts = speed_mm_to_counts((int32_t) abs16(distance_mm), NM_PER_COUNT);
    run_cruise_x10 = (int16_t) (mm_s * 10);
    run_v_x10 = 0;
    run_start_l = last_l;
    run_start_r = last_r;
    ticks_left = ms_to_ticks(MAX_CMD_MS);
    phase = PHASE_ACTIVE;
    return true;
}

bool
drive_cmd_sweep(int16_t max_permille) {
    if (motor_locked() || max_permille < (int16_t) SWEEP_STAGES || max_permille > 1000) {
        return false;
    }
    start_mode(DRIVE_SWEEP, true);
    sweep_step_duty = (int16_t) (permille_to_duty(max_permille) / (int16_t) SWEEP_STAGES);
    sweep_stage = 1;
    open_duty_l = sweep_step_duty;
    open_duty_r = sweep_step_duty;
    ticks_left = SWEEP_STAGE_TICKS;
    return true;
}

bool
drive_cmd_track(void) {
    if (motor_locked()) {
        return false;
    }
    if (st.mode == DRIVE_TRACK) {
        return true; /* keep the running loops, or the wheels would lose their integrators mid-move */
    }
    start_mode(DRIVE_TRACK, false);
    track_want_l = 0;
    track_want_r = 0;
    track_age = 0;
    return true;
}

static int16_t
clamp_track_x10(int16_t v) {
    if (v > MAX_SPEED_MM_S * 10) {
        return MAX_SPEED_MM_S * 10;
    }
    if (v < -MAX_SPEED_MM_S * 10) {
        return -MAX_SPEED_MM_S * 10;
    }
    return v;
}

bool
drive_track_set(int16_t left_x10, int16_t right_x10) {
    if (st.mode != DRIVE_TRACK) {
        return false;
    }
    track_want_l = clamp_track_x10(left_x10);
    track_want_r = clamp_track_x10(right_x10);
    track_age = 0;
    return true;
}

/* ---- The control task ------------------------------------------------------- */

static void
set_open_loop(int16_t duty_l, int16_t duty_r) {
    st.duty_l = duty_l;
    st.duty_r = duty_r;
    motor_set(duty_l, duty_r);
}

/* True if this wheel has been below STALL_PERCENT of its setpoint for STALL_TICKS. */
static bool
stalled(uint8_t *counter, int16_t setpoint_x10, int16_t measured_x10) {
    bool slow;

    if (setpoint_x10 == 0) {
        *counter = 0;
        return false;
    }
    /* A wheel turning the wrong way counts as slow too. */
    if (setpoint_x10 > 0) {
        slow = (int32_t) measured_x10 * 100 < (int32_t) setpoint_x10 * STALL_PERCENT;
    } else {
        slow = (int32_t) measured_x10 * 100 > (int32_t) setpoint_x10 * STALL_PERCENT;
    }
    if (!slow) {
        *counter = 0;
        return false;
    }
    if (*counter < 255u) {
        (*counter)++;
    }
    return *counter >= STALL_TICKS;
}

/* Run both PI loops. Returns false if a stall ended the command. */
static bool
set_closed_loop(int16_t set_l, int16_t set_r, int16_t ctrl_l, int16_t ctrl_r) {
    st.set_l_x10 = set_l;
    st.set_r_x10 = set_r;

    if (set_l == 0 && set_r == 0) {
        pi_reset(&pi_l);
        pi_reset(&pi_r);
        stall_l = 0;
        stall_r = 0;
        st.duty_l = 0;
        st.duty_r = 0;
        motor_brake();
        return true;
    }

    bool stall_left = stalled(&stall_l, set_l, st.spd_l_x10);
    bool stall_right = stalled(&stall_r, set_r, st.spd_r_x10);
    if (stall_left || stall_right) {
        go_idle(DRIVE_STOP_STALL);
        push_event(DRIVE_EV_STALL, stall_left ? 0 : 1, 0, 0);
        return false;
    }

    st.duty_l = pi_update(&pi_l, &gains, set_l, ctrl_l);
    st.duty_r = pi_update(&pi_r, &gains, set_r, ctrl_r);
    motor_set(st.duty_l, st.duty_r);
    return true;
}

static void
task_step(int16_t ctrl_l, int16_t ctrl_r) {
    switch (phase) {
    case PHASE_PRE:
        set_closed_loop(0, 0, ctrl_l, ctrl_r);
        if (--ticks_left == 0u) {
            phase = PHASE_ACTIVE;
            ticks_left = hold_ticks;
        }
        break;
    case PHASE_ACTIVE:
        if (!set_closed_loop(target_l_x10, target_r_x10, ctrl_l, ctrl_r)) {
            break; /* stalled, already idle */
        }
        if (--ticks_left == 0u) {
            phase = PHASE_POST;
            ticks_left = STEP_POST_TICKS;
        }
        break;
    default:
        set_closed_loop(0, 0, ctrl_l, ctrl_r);
        if (--ticks_left == 0u) {
            go_idle(DRIVE_STOP_DONE);
            push_event(DRIVE_EV_STEP_DONE, target_l_x10, 0, 0);
        }
        break;
    }
}

static void
task_run(int16_t ctrl_l, int16_t ctrl_r) {
    /* Distance each wheel has covered in the direction of the run. */
    int32_t done_l = (last_l - run_start_l) * run_dir;
    int32_t done_r = (last_r - run_start_r) * run_dir;

    if (phase == PHASE_POST) {
        set_closed_loop(0, 0, ctrl_l, ctrl_r);
        if (--ticks_left == 0u) {
            go_idle(DRIVE_STOP_DONE);
            push_event(DRIVE_EV_RUN_DONE, speed_counts_to_mm_x10(done_l * run_dir, NM_PER_COUNT), speed_counts_to_mm_x10(done_r * run_dir, NM_PER_COUNT), (int32_t) ticks_run * (int32_t) CONTROL_MS);
        }
        return;
    }

    int32_t remaining = run_target_counts - (done_l + done_r) / 2;
    if (remaining <= 0) {
        set_closed_loop(0, 0, ctrl_l, ctrl_r);
        phase = PHASE_POST;
        ticks_left = RUN_POST_TICKS;
        return;
    }
    /* Even slow progress above the stall threshold must not run forever. */
    if (ticks_left == 0u) {
        go_idle(DRIVE_STOP_TIMEOUT);
        push_event(DRIVE_EV_RUN_TIMEOUT, speed_counts_to_mm_x10(done_l * run_dir, NM_PER_COUNT), speed_counts_to_mm_x10(done_r * run_dir, NM_PER_COUNT), (int32_t) ticks_run * (int32_t) CONTROL_MS);
        return;
    }
    ticks_left--;
    ticks_run++;

    /*
     * Speed limit near the target: the minimum speed plus RUN_TAPER_PER_S
     * for every 0.1 mm still to go. The clamp keeps the product in 32 bits.
     * 10000 counts is hundreds of millimeters, far past where the taper
     * stops mattering.
     */
    int32_t rem = (remaining > 10000) ? 10000 : remaining;
    int32_t rem_mm_x10 = (rem * (int32_t) NM_PER_COUNT) / 100000;
    int32_t limit = (int32_t) RUN_MIN_SPEED_X10 + rem_mm_x10 * RUN_TAPER_PER_S;
    if (limit > run_cruise_x10) {
        limit = run_cruise_x10;
    }

    /*
     * Ramp up, but not while a motor is already at full duty. Past that
     * point a higher setpoint cannot make the wheel go faster, and the
     * left/right correction below would stop working. Holding the speed
     * there lets the slower wheel keep up, so the robot stays straight.
     */
    int32_t v = run_v_x10;
    if (!pi_l.saturated && !pi_r.saturated) {
        v += RUN_ACCEL_X10_PER_TICK;
    }
    if (v > limit) {
        v = limit;
    }
    run_v_x10 = (int16_t) v;

    /* Slow the wheel that is ahead and speed up the one behind, so the robot tracks straight. */
    int32_t corr = (done_l - done_r) * RUN_SYNC_X10_PER_COUNT;
    int32_t corr_max = v / 4;
    if (corr > corr_max) {
        corr = corr_max;
    }
    if (corr < -corr_max) {
        corr = -corr_max;
    }

    int16_t set_l = (int16_t) ((v - corr) * run_dir);
    int16_t set_r = (int16_t) ((v + corr) * run_dir);
    set_closed_loop(set_l, set_r, ctrl_l, ctrl_r);
}

static void
task_sweep(void) {
    set_open_loop(open_duty_l, open_duty_r);
    if (--ticks_left != 0u) {
        return;
    }
    push_event(DRIVE_EV_SWEEP_POINT, open_duty_l, st.spd_l_x10, st.spd_r_x10);
    if (sweep_stage >= SWEEP_STAGES) {
        go_idle(DRIVE_STOP_DONE);
        push_event(DRIVE_EV_SWEEP_DONE, 0, 0, 0);
        return;
    }
    sweep_stage++;
    open_duty_l = (int16_t) (sweep_step_duty * (int16_t) sweep_stage);
    open_duty_r = open_duty_l;
    ticks_left = SWEEP_STAGE_TICKS;
}

/*
 * TRACK: move one setpoint toward the request. Speeding up is limited to
 * DRIVE_TRACK_SLEW_X10 per tick. Slowing down happens at once, because
 * braking is never the unsafe direction. A change of direction drops to
 * zero at once and then speeds up under the limit like a start from rest.
 */
static int16_t
track_slew_x10(int16_t now, int16_t want) {
    if ((now > 0 && want < 0) || (now < 0 && want > 0)) {
        now = 0;
    }
    int16_t mag_now = abs16(now);
    int16_t mag_want = abs16(want);
    if (mag_want <= mag_now) {
        return want;
    }
    if (mag_want - mag_now > DRIVE_TRACK_SLEW_X10) {
        mag_want = (int16_t) (mag_now + DRIVE_TRACK_SLEW_X10);
    }
    return (want < 0) ? (int16_t) -mag_want : mag_want;
}

static void
task_track(int16_t ctrl_l, int16_t ctrl_r) {
    /* In normal use drive_track_set() comes once between two runs of this task, so track_age is 0 here. */
    if (track_age >= DRIVE_TRACK_WATCHDOG_TICKS) {
        go_idle(DRIVE_STOP_WATCHDOG);
        return;
    }
    track_age++;
    /* st.set_*_x10 still hold what the loops ran on last tick (0 after a start or a brake). */
    (void) set_closed_loop(track_slew_x10(st.set_l_x10, track_want_l), track_slew_x10(st.set_r_x10, track_want_r), ctrl_l, ctrl_r);
}

void
drive_task(void) {
    encoder_get_latched(&last_l, &last_r);
    speed_push(&est_l, last_l);
    speed_push(&est_r, last_r);

    st.pos_l = last_l - origin_l;
    st.pos_r = last_r - origin_r;
    st.spd_l_x10 = speed_window_x10(&est_l, LOG_SPEED_WINDOW_TICKS);
    st.spd_r_x10 = speed_window_x10(&est_r, LOG_SPEED_WINDOW_TICKS);

    int16_t ctrl_l = speed_window_x10(&est_l, CTRL_SPEED_WINDOW_TICKS);
    int16_t ctrl_r = speed_window_x10(&est_r, CTRL_SPEED_WINDOW_TICKS);

    if (motor_locked()) {
        if (st.mode != DRIVE_IDLE) {
            go_idle(DRIVE_STOP_LOCKED);
            push_event(DRIVE_EV_LOCKED, 0, 0, 0);
        }
        return;
    }

    switch ((drive_mode_t) st.mode) {
    case DRIVE_DUTY:
        if (ticks_left == 0u) {
            go_idle(DRIVE_STOP_TIMEOUT);
            push_event(DRIVE_EV_TIMEOUT, 0, 0, 0);
        } else {
            set_open_loop(open_duty_l, open_duty_r);
            ticks_left--;
        }
        break;
    case DRIVE_SPEED:
        if (ticks_left == 0u) {
            go_idle(DRIVE_STOP_TIMEOUT);
            push_event(DRIVE_EV_TIMEOUT, 0, 0, 0);
        } else if (set_closed_loop(target_l_x10, target_r_x10, ctrl_l, ctrl_r)) {
            ticks_left--;
        }
        break;
    case DRIVE_STEP:
        task_step(ctrl_l, ctrl_r);
        break;
    case DRIVE_RUN:
        task_run(ctrl_l, ctrl_r);
        break;
    case DRIVE_SWEEP:
        task_sweep();
        break;
    case DRIVE_TRACK:
        task_track(ctrl_l, ctrl_r);
        break;
    case DRIVE_IDLE:
    default:
        break;
    }
}
