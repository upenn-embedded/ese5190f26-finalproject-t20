/*
 * test_analog.c - laptop tests for the blade force sensor (blade.c), the IR
 * range sensor (range.c) and the rail conversion in adc.h.
 *
 * The timing tests feed the modules the way the firmware does: the ADC
 * samples every input once per millisecond, and every 10 ms the control
 * tick gets the rounded average of the last ten samples from
 * adc_take_analog(). A change in force can land anywhere inside such a
 * window, so every offset is tried and the worst case is reported.
 *
 * No libm: the references below use plain double arithmetic only.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "adc.h"
#include "blade.h"
#include "config.h"
#include "range.h"
#include "test.h"

#define SCANS_PER_TICK 10 /* 1 ms scans per 10 ms control tick */
#define TICK_MS        10

/* The debounce counts as plain ints, for loops and comparisons. */
#define CONTACT_TICKS  ((int) BLADE_CONTACT_TICKS)
#define RELEASE_TICKS  ((int) BLADE_RELEASE_TICKS)
#define OVERLOAD_TICKS ((int) BLADE_OVERLOAD_TICKS)

static const uint16_t fsr_raw[] = FSR_CAL_RAW;
static const int32_t fsr_mn[] = FSR_CAL_MN;
static const uint16_t ir_raw[] = IR_CAL_RAW;
static const int16_t ir_mm[] = IR_CAL_MM;

#define FSR_N ((int) (sizeof fsr_raw / sizeof fsr_raw[0]))
#define IR_N  ((int) (sizeof ir_raw / sizeof ir_raw[0]))

/* A small fixed pseudo-random sequence, so every run checks the same cases. */
static uint32_t rng_state = 20261120u;

static uint32_t
rng(void) {
    rng_state = rng_state * 1103515245u + 12345u;
    return rng_state >> 1;
}

/* A whole number from lo to hi, both included. */
static int
rng_range(int lo, int hi) {
    return lo + (int) (rng() % (uint32_t) (hi - lo + 1));
}

static double
absd(double v) {
    return v < 0.0 ? -v : v;
}

/*
 * The largest error rounding to the nearest whole number may leave: half a
 * unit. The firmware rounds exact ties up, and a floating point reference
 * can land a hair above the tie (1396 counts is exactly 52.5 mm), hence the
 * small allowance.
 */
#define HALF_UNIT (0.5 + 1e-9)

static uint16_t
clamp_raw(int v) {
    if (v < 0) {
        return 0;
    }
    if (v > 4095) {
        return 4095;
    }
    return (uint16_t) v;
}

/* ---- The calibration tables in config.h --------------------------------------------- */

static void
test_config_tables(void) {
    /* The counts in config.h match the tables, and the tables are in the order the code relies on. */
    CHECK_EQ(FSR_N, FSR_CAL_POINTS);
    CHECK_EQ(IR_N, IR_CAL_POINTS);
    for (int i = 0; i + 1 < FSR_N; i++) {
        CHECK(fsr_raw[i] < fsr_raw[i + 1]);
        CHECK(fsr_mn[i] <= fsr_mn[i + 1]);
    }
    CHECK(fsr_raw[FSR_N - 1] <= 4095u);
    CHECK(fsr_mn[0] >= 0);
    for (int i = 0; i + 1 < IR_N; i++) {
        CHECK(ir_raw[i] > ir_raw[i + 1]); /* near to far: the voltage falls */
        CHECK(ir_mm[i] < ir_mm[i + 1]);
    }
    CHECK(ir_raw[0] <= 4095u);
    CHECK(ir_mm[0] > 0);
    CHECK(ir_mm[IR_N - 1] <= 1000); /* range.c keeps its products in 32 bits up to here */

    /*
     * The blade levels are raw counts, so they have to move with the table:
     * contact is 0.5 N and overload 2.0 N (README 5.1). Both release levels
     * are below their set levels.
     */
    CHECK(blade_force_mn(BLADE_CONTACT_RAW) >= 495 && blade_force_mn(BLADE_CONTACT_RAW) <= 505);
    CHECK(blade_force_mn(BLADE_OVERLOAD_RAW) >= 1990 && blade_force_mn(BLADE_OVERLOAD_RAW) <= 2010);
    CHECK(BLADE_CONTACT_OFF_RAW < BLADE_CONTACT_RAW);
    CHECK(BLADE_OVERLOAD_OFF_RAW < BLADE_OVERLOAD_RAW);
    /* An overload is a harder contact: both of its levels are above the contact ones, so it releases before the contact does. */
    CHECK(BLADE_CONTACT_RAW < BLADE_OVERLOAD_RAW);
    CHECK(BLADE_CONTACT_OFF_RAW < BLADE_OVERLOAD_OFF_RAW);
}

/* ---- Blade: the force table ----------------------------------------------------------- */

/* The same interpolation in floating point, before rounding. */
static double
ref_force_mn(uint16_t raw) {
    if (raw < fsr_raw[0]) {
        return 0.0;
    }
    if (raw > 4095u) {
        raw = (uint16_t) 4095u;
    }
    int i = 0;
    while (i + 2 < FSR_N && raw >= fsr_raw[i + 1]) {
        i++;
    }
    return (double) fsr_mn[i] + (double) (raw - fsr_raw[i]) * (double) (fsr_mn[i + 1] - fsr_mn[i]) / (double) (fsr_raw[i + 1] - fsr_raw[i]);
}

static void
test_blade_force_table(void) {
    /* Exact at every point of the table. */
    for (int i = 0; i < FSR_N; i++) {
        CHECK_EQ(blade_force_mn(fsr_raw[i]), fsr_mn[i]);
    }
    /* Nothing below the first point (none with the default table, which starts at 0 counts). */
    for (uint16_t raw = 0; raw < fsr_raw[0]; raw++) {
        CHECK_EQ(blade_force_mn(raw), 0);
    }

    /* Never decreasing, and the nearest whole mN of the straight lines, over every possible reading. */
    int32_t prev = blade_force_mn(0);
    double worst = 0.0;
    for (uint32_t raw = 0; raw <= 65535u; raw++) {
        int32_t f = blade_force_mn((uint16_t) raw);
        CHECK(f >= prev);
        prev = f;
        double err = absd((double) f - ref_force_mn((uint16_t) raw));
        if (err > worst) {
            worst = err;
        }
    }
    CHECK(worst <= HALF_UNIT);

#if FSR_CAL_POINTS == 5u
    /*
     * Literal values for the default table {0, 1024, 2048, 2730, 3413} -> {0, 500, 1000, 2000, 5000} mN,
     * checked only while config.h still holds all of it: a recalibrated point changes these numbers.
     */
    static const uint16_t default_raw[] = {0u, 1024u, 2048u, 2730u, 3413u};
    static const int32_t default_mn[] = {0, 500, 1000, 2000, 5000};
    if (sizeof fsr_raw == sizeof default_raw && memcmp(fsr_raw, default_raw, sizeof default_raw) == 0 && memcmp(fsr_mn, default_mn, sizeof default_mn) == 0) {
        CHECK_EQ(blade_force_mn(512), 250);
        CHECK_EQ(blade_force_mn(1536), 750);
        CHECK_EQ(blade_force_mn(2389), 1500);
        /* Past the last point the last slope (3000 mN over 683 counts) carries on: 5000 + 682 * 3000 / 683. */
        CHECK_EQ(blade_force_mn(4095), 7996);
        /* A reading above 12 bits cannot happen; it counts as full scale. */
        CHECK_EQ(blade_force_mn(4096), 7996);
        CHECK_EQ(blade_force_mn(65535), 7996);
    }
#endif
}

/* ---- Blade: the flags ----------------------------------------------------------------- */

static void
test_blade_init(void) {
    blade_t b;

    blade_init(&b);
    CHECK(!b.contact);
    CHECK(!b.overload);
    CHECK_EQ(b.raw, 0);
    CHECK_EQ(b.force_mn, 0);
    CHECK_EQ(b.contact_on, BLADE_CONTACT_RAW);
    CHECK_EQ(b.contact_off, BLADE_CONTACT_OFF_RAW);
    CHECK_EQ(b.overload_on, BLADE_OVERLOAD_RAW);
    CHECK_EQ(b.overload_off, BLADE_OVERLOAD_OFF_RAW);

    /* One update records the reading and its force. */
    blade_update(&b, fsr_raw[1]);
    CHECK_EQ(b.raw, fsr_raw[1]);
    CHECK_EQ(b.force_mn, fsr_mn[1]);
}

/* n ticks of the same reading. */
static void
blade_hold(blade_t *b, uint16_t raw, int n) {
    for (int i = 0; i < n; i++) {
        blade_update(b, raw);
    }
}

/*
 * The firmware's view of a step of the FSR voltage from "before" to
 * "after": the step reaches the ADC at millisecond step_ms, every
 * millisecond gives one sample, and each 10 ms tick hands blade_update() the
 * rounded average of its ten samples. Returns the time from the step to the
 * tick at which *flag first equals want, or -1 if that takes longer than a
 * second. The blade must already be settled at "before".
 */
static int
blade_step_ms(blade_t *b, uint16_t before, uint16_t after, int step_ms, const bool *flag, bool want) {
    for (int tick = 0; tick < 100; tick++) {
        uint32_t sum = 0;
        for (int k = 0; k < SCANS_PER_TICK; k++) {
            int ms = tick * TICK_MS + k;
            sum += (ms < step_ms) ? before : after;
        }
        blade_update(b, (uint16_t) ((sum + SCANS_PER_TICK / 2) / SCANS_PER_TICK));
        if (*flag == want) {
            return (tick + 1) * TICK_MS - step_ms; /* the tick runs when its window ends */
        }
    }
    return -1;
}

/* The worst delay over every offset of the step inside a tick window, and the delay of a step on a window boundary. */
static int
blade_worst_step_ms(uint16_t settle, uint16_t after, bool overload, bool want, int *aligned) {
    int worst = 0;
    for (int offset = 0; offset < TICK_MS; offset++) {
        blade_t b;
        blade_init(&b);
        blade_hold(&b, settle, 20);
        const bool *flag = overload ? &b.overload : &b.contact;
        CHECK(*flag != want);
        int ms = blade_step_ms(&b, settle, after, 50 + offset, flag, want);
        CHECK(ms > 0);
        if (offset == 0) {
            *aligned = ms;
        }
        if (ms > worst) {
            worst = ms;
        }
    }
    return worst;
}

static void
test_blade_contact_timing(void) {
    blade_t b;
    int aligned = 0;

    /*
     * A step from no load to exactly the contact level is the slowest case:
     * a window that holds even one sample from before the step averages
     * below the level and does not count. A step on a window boundary takes
     * exactly BLADE_CONTACT_TICKS ticks.
     */
    int worst = blade_worst_step_ms(0, BLADE_CONTACT_RAW, false, true, &aligned);
    CHECK_EQ(aligned, CONTACT_TICKS * TICK_MS);
    CHECK(worst <= (CONTACT_TICKS + 1) * TICK_MS - 1);
    CHECK(worst <= 100); /* SRS-06 */
    int worst_contact = worst;

    /* A harder push is never slower. */
    int aligned_big = 0;
    int worst_big = blade_worst_step_ms(0, 4095, false, true, &aligned_big);
    CHECK(worst_big <= worst);
    CHECK(aligned_big <= aligned);

    /* One count under the level never sets it. */
    blade_init(&b);
    blade_hold(&b, (uint16_t) (BLADE_CONTACT_RAW - 1u), 1000);
    CHECK(!b.contact);

    /* Exactly the count: not after BLADE_CONTACT_TICKS - 1 ticks, but after BLADE_CONTACT_TICKS. */
    blade_init(&b);
    blade_hold(&b, BLADE_CONTACT_RAW, CONTACT_TICKS - 1);
    CHECK(!b.contact);
    blade_hold(&b, BLADE_CONTACT_RAW, 1);
    CHECK(b.contact);

    /* "In a row": a tick between the two levels starts the count over, it does not just pause it. */
    blade_init(&b);
    for (int i = 0; i < 200; i++) {
        blade_hold(&b, BLADE_CONTACT_RAW, CONTACT_TICKS - 1);
        blade_hold(&b, (uint16_t) (BLADE_CONTACT_RAW - 1u), 1);
    }
    CHECK(!b.contact);

    /* Release: exactly BLADE_RELEASE_TICKS ticks at or below the lower level, the same "in a row" rule. */
    blade_init(&b);
    blade_hold(&b, 4095, 10);
    CHECK(b.contact);
    blade_hold(&b, BLADE_CONTACT_OFF_RAW, RELEASE_TICKS - 1);
    CHECK(b.contact);
    blade_hold(&b, (uint16_t) (BLADE_CONTACT_OFF_RAW + 1u), 1); /* between the levels: the count starts over */
    blade_hold(&b, BLADE_CONTACT_OFF_RAW, RELEASE_TICKS - 1);
    CHECK(b.contact);
    blade_hold(&b, BLADE_CONTACT_OFF_RAW, 1);
    CHECK(!b.contact);
    /* Anywhere between the levels keeps the state, in both directions. */
    blade_hold(&b, (uint16_t) (BLADE_CONTACT_RAW - 1u), 1000);
    CHECK(!b.contact);
    blade_hold(&b, BLADE_CONTACT_RAW, CONTACT_TICKS);
    blade_hold(&b, (uint16_t) (BLADE_CONTACT_OFF_RAW + 1u), 1000);
    CHECK(b.contact);

    /* The worst release, from well above the contact level down to exactly the lower level. */
    int aligned_release = 0;
    int worst_release = blade_worst_step_ms((uint16_t) (BLADE_CONTACT_RAW + 200u), BLADE_CONTACT_OFF_RAW, false, false, &aligned_release);
    CHECK_EQ(aligned_release, RELEASE_TICKS * TICK_MS);
    CHECK(worst_release <= (RELEASE_TICKS + 1) * TICK_MS - 1);
    CHECK(worst_release < (int) PUSH_LOST_MS); /* a lost contact is noticed long before a push gives up on it */

    printf("  contact: worst %d ms from a step to the level until the flag (SRS-06: 100 ms), %d ms on a tick boundary; release worst %d ms\n", worst_contact, aligned, worst_release);
}

/* Ticks of noise centered on a level. Returns how often *flag changed; *bare gets how often a plain comparator at "level" would have. */
static int
blade_noise_changes(blade_t *b, uint16_t center, int amp, int ticks, const bool *flag, uint16_t level, int *bare) {
    int changes = 0;
    bool last = *flag;
    bool bare_last = false;

    *bare = 0;
    for (int i = 0; i < ticks; i++) {
        uint16_t raw = clamp_raw((int) center + rng_range(-amp, amp));
        blade_update(b, raw);
        if (*flag != last) {
            changes++;
            last = *flag;
        }
        bool bare_now = raw >= level;
        if (i > 0 && bare_now != bare_last) {
            (*bare)++;
        }
        bare_last = bare_now;
    }
    return changes;
}

static void
test_blade_no_chatter(void) {
    blade_t b;
    int bare = 0;

    /*
     * Noise that reaches almost half way across the gap between the two
     * levels, centered on either one: the flag may change once, and then
     * never again, because the noise cannot reach the other level.
     */
    int amp = (int) (BLADE_CONTACT_RAW - BLADE_CONTACT_OFF_RAW) / 2 - 1;
    blade_init(&b);
    int c1 = blade_noise_changes(&b, BLADE_CONTACT_RAW, amp, 10000, &b.contact, BLADE_CONTACT_RAW, &bare);
    CHECK(c1 <= 1);
    CHECK(bare > 1000); /* the same noise does flip a bare comparator back and forth */
    int bare_contact = bare;

    blade_init(&b);
    blade_hold(&b, 4095, 10);
    CHECK(b.contact);
    int c2 = blade_noise_changes(&b, BLADE_CONTACT_OFF_RAW, amp, 10000, &b.contact, BLADE_CONTACT_OFF_RAW, &bare);
    CHECK(c2 <= 1);

    int oamp = (int) (BLADE_OVERLOAD_RAW - BLADE_OVERLOAD_OFF_RAW) / 2 - 1;
    blade_init(&b);
    int c3 = blade_noise_changes(&b, BLADE_OVERLOAD_RAW, oamp, 10000, &b.overload, BLADE_OVERLOAD_RAW, &bare);
    CHECK(c3 <= 1);
    CHECK(b.contact); /* that much force is a contact the whole time */

    blade_init(&b);
    blade_hold(&b, 4095, 10);
    CHECK(b.overload);
    int c4 = blade_noise_changes(&b, BLADE_OVERLOAD_OFF_RAW, oamp, 10000, &b.overload, BLADE_OVERLOAD_OFF_RAW, &bare);
    CHECK(c4 <= 1);

    printf("  chatter: %d, %d, %d, %d changes over 10000 noisy ticks at each level (+/-%d counts; a bare comparator: %d)\n", c1, c2, c3, c4, amp, bare_contact);
}

static void
test_blade_overload(void) {
    blade_t b;
    int aligned = 0;

    /* A step to the overload level: contact first, then overload after its own count. */
    blade_init(&b);
    blade_hold(&b, BLADE_OVERLOAD_RAW, 1);
    for (int t = 1; t <= 10; t++) {
        CHECK_EQ(b.contact, t >= CONTACT_TICKS);
        CHECK_EQ(b.overload, t >= OVERLOAD_TICKS);
        blade_hold(&b, BLADE_OVERLOAD_RAW, 1);
    }

    /* Between the overload levels it stays; it releases after BLADE_RELEASE_TICKS at or below the lower one. */
    blade_hold(&b, (uint16_t) (BLADE_OVERLOAD_OFF_RAW + 1u), 1000);
    CHECK(b.overload);
    blade_hold(&b, BLADE_OVERLOAD_OFF_RAW, RELEASE_TICKS - 1);
    CHECK(b.overload);
    blade_hold(&b, BLADE_OVERLOAD_OFF_RAW, 1);
    CHECK(!b.overload);
    CHECK(b.contact); /* still pushing hard: the end of an overload is not the end of the contact */
    blade_hold(&b, (uint16_t) (BLADE_OVERLOAD_RAW - 1u), 1000);
    CHECK(!b.overload);

    /* A short spike of force shorter than the count is not an overload. */
    blade_init(&b);
    blade_hold(&b, BLADE_CONTACT_RAW, 10);
    for (int i = 0; i < 100; i++) {
        blade_hold(&b, 4095, OVERLOAD_TICKS - 1);
        blade_hold(&b, BLADE_CONTACT_RAW, 1);
    }
    CHECK(!b.overload);
    CHECK(b.contact);

    /*
     * SRS-11: never an overload during a normal push. A push of the
     * reference block at up to 1.5 N with noise on top, never reaching 2 N.
     */
    blade_init(&b);
    int max_force = 0;
    for (int i = 0; i < 20000; i++) {
        uint16_t raw = clamp_raw(rng_range((int) BLADE_CONTACT_RAW, (int) BLADE_OVERLOAD_RAW - 1));
        blade_update(&b, raw);
        CHECK(!b.overload);
        if (b.force_mn > max_force) {
            max_force = (int) b.force_mn;
        }
    }
    CHECK(max_force < 2000);

    /* The worst delay from 0 N to exactly the overload level, for SRS-11's 600 ms to stopped. */
    int worst = blade_worst_step_ms(0, BLADE_OVERLOAD_RAW, true, true, &aligned);
    CHECK_EQ(aligned, OVERLOAD_TICKS * TICK_MS);
    CHECK(worst <= (OVERLOAD_TICKS + 1) * TICK_MS - 1);
    CHECK(worst <= 600);
    printf("  overload: worst %d ms from a step to the level until the flag, %d ms on a tick boundary (SRS-11: 600 ms to stopped)\n", worst, aligned);
}

static void
test_blade_setters(void) {
    blade_t b;

    blade_init(&b);
    /* Refused: the lower level must be below the upper one, and the upper one at most 4095. */
    CHECK(!blade_set_contact(&b, 1000, 1000));
    CHECK(!blade_set_contact(&b, 1000, 1200));
    CHECK(!blade_set_contact(&b, 4096, 100));
    CHECK(!blade_set_contact(&b, 0, 0));
    CHECK(!blade_set_contact(&b, 65535, 65534));
    CHECK(!blade_set_overload(&b, 2000, 2000));
    CHECK(!blade_set_overload(&b, 2000, 3000));
    CHECK(!blade_set_overload(&b, 4096, 4095));
    /* A refused change leaves everything as it was. */
    CHECK_EQ(b.contact_on, BLADE_CONTACT_RAW);
    CHECK_EQ(b.contact_off, BLADE_CONTACT_OFF_RAW);
    CHECK_EQ(b.overload_on, BLADE_OVERLOAD_RAW);
    CHECK_EQ(b.overload_off, BLADE_OVERLOAD_OFF_RAW);

    /* The limits themselves are allowed. */
    CHECK(blade_set_contact(&b, 4095, 4094));
    CHECK(blade_set_contact(&b, 1, 0));
    CHECK(blade_set_overload(&b, 4095, 0));
    CHECK_EQ(b.contact_on, 1);
    CHECK_EQ(b.contact_off, 0);
    CHECK_EQ(b.overload_on, 4095);
    CHECK_EQ(b.overload_off, 0);

    /* New levels are used, with literal numbers so this does not depend on config.h. */
    blade_init(&b);
    CHECK(blade_set_contact(&b, 2000, 1500));
    CHECK(blade_set_overload(&b, 3500, 3000));
    blade_hold(&b, 1999, 100);
    CHECK(!b.contact);
    blade_hold(&b, 2000, CONTACT_TICKS);
    CHECK(b.contact);
    blade_hold(&b, 1501, 100);
    CHECK(b.contact);
    blade_hold(&b, 1500, RELEASE_TICKS);
    CHECK(!b.contact);
    blade_hold(&b, 3499, 100);
    CHECK(!b.overload);
    blade_hold(&b, 3500, OVERLOAD_TICKS);
    CHECK(b.overload);
    blade_hold(&b, 3001, 100);
    CHECK(b.overload);
    blade_hold(&b, 3000, RELEASE_TICKS);
    CHECK(!b.overload);

    /* A change keeps the flag but starts a count in progress over. */
    blade_init(&b);
    blade_hold(&b, BLADE_CONTACT_RAW, CONTACT_TICKS - 1);
    CHECK(blade_set_contact(&b, BLADE_CONTACT_RAW, BLADE_CONTACT_OFF_RAW));
    blade_hold(&b, BLADE_CONTACT_RAW, CONTACT_TICKS - 1);
    CHECK(!b.contact);
    blade_hold(&b, BLADE_CONTACT_RAW, 1);
    CHECK(b.contact);
    CHECK(blade_set_contact(&b, 3000, 2900)); /* the reading is now far below the new levels */
    CHECK(b.contact);
    blade_hold(&b, BLADE_CONTACT_RAW, RELEASE_TICKS);
    CHECK(!b.contact);
}

/* ---- Range ------------------------------------------------------------------------------ */

/* Linear interpolation in 1 / distance, in floating point. Only for raw within the table. */
static double
ref_range_mm(uint16_t raw) {
    int i = 0;
    while (i + 2 < IR_N && raw < ir_raw[i + 1]) {
        i++;
    }
    double t = (double) (ir_raw[i] - raw) / (double) (ir_raw[i] - ir_raw[i + 1]);
    double inv = (1.0 - t) / (double) ir_mm[i] + t / (double) ir_mm[i + 1];
    return 1.0 / inv;
}

/* The reading the calibration curve gives for a distance inside the table, rounded. */
static uint16_t
ideal_raw(double mm) {
    int i = 0;
    while (i + 2 < IR_N && mm > (double) ir_mm[i + 1]) {
        i++;
    }
    double t = (1.0 / (double) ir_mm[i] - 1.0 / mm) / (1.0 / (double) ir_mm[i] - 1.0 / (double) ir_mm[i + 1]);
    return (uint16_t) ((double) ir_raw[i] - t * (double) (ir_raw[i] - ir_raw[i + 1]) + 0.5);
}

static void
test_range_table(void) {
    /* Exact at every point of the table. */
    for (int i = 0; i < IR_N; i++) {
        CHECK_EQ(range_raw_to_mm(ir_raw[i]), ir_mm[i]);
    }

    /* Past the far end nothing is in range, from one count below the last point down to 0. */
    for (uint16_t raw = 0; raw < ir_raw[IR_N - 1]; raw++) {
        CHECK_EQ(range_raw_to_mm(raw), RANGE_NONE);
    }

    /* At or above the nearest point: the nearest distance, all the way to full scale and beyond. */
    for (uint32_t raw = ir_raw[0]; raw <= 65535u; raw++) {
        CHECK_EQ(range_raw_to_mm((uint16_t) raw), ir_mm[0]);
    }

    /* In range: never increasing as the reading rises, inside the table's span, and the nearest mm of the 1 / d line. */
    int16_t prev = range_raw_to_mm(ir_raw[IR_N - 1]);
    double worst = 0.0;
    for (uint16_t raw = ir_raw[IR_N - 1]; raw <= ir_raw[0]; raw++) {
        int16_t mm = range_raw_to_mm(raw);
        CHECK(mm <= prev);
        CHECK(mm >= ir_mm[0] && mm <= ir_mm[IR_N - 1]);
        prev = mm;
        double err = absd((double) mm - ref_range_mm(raw));
        if (err > worst) {
            worst = err;
        }
    }
    CHECK(worst <= HALF_UNIT);

    /*
     * It really is linear in 1 / d, not in d: halfway between two points in
     * counts the distance is the harmonic mean of the two distances, which
     * is below their average.
     */
    for (int i = 0; i + 1 < IR_N; i++) {
        uint16_t mid = (uint16_t) ((ir_raw[i] + ir_raw[i + 1] + 1) / 2);
        double linear_d = (double) ir_mm[i] + (double) (ir_raw[i] - mid) * (double) (ir_mm[i + 1] - ir_mm[i]) / (double) (ir_raw[i] - ir_raw[i + 1]);
        if (linear_d - ref_range_mm(mid) > 1.5) {
            CHECK(range_raw_to_mm(mid) < (int16_t) linear_d);
        }
    }

#if IR_CAL_POINTS == 6u
    /*
     * Literal values for the default table {1706, 1272, 807, 558, 434, 279} -> {40, 60, 100, 150, 200, 300} mm,
     * checked only while config.h still holds all of it: the near and far points are used below too.
     */
    static const uint16_t default_raw[] = {1706u, 1272u, 807u, 558u, 434u, 279u};
    static const int16_t default_mm[] = {40, 60, 100, 150, 200, 300};
    if (sizeof ir_raw == sizeof default_raw && memcmp(ir_raw, default_raw, sizeof default_raw) == 0 && memcmp(ir_mm, default_mm, sizeof default_mm) == 0) {
        CHECK_EQ(range_raw_to_mm(683), 120); /* 1 / d halfway: 120 mm, where a straight line in d would say 125 */
        CHECK_EQ(range_raw_to_mm(1706), 40);
        CHECK_EQ(range_raw_to_mm(279), 300);
        CHECK_EQ(range_raw_to_mm(278), RANGE_NONE);
    }
#endif
}

static void
test_range_median(void) {
    range_t r;
    uint16_t at100 = ideal_raw(100.0);
    uint16_t at150 = ideal_raw(150.0);

    range_init(&r);
    CHECK_EQ(r.mm, RANGE_NONE);
    CHECK_EQ(r.raw, 0);

    /* The history starts as "nothing in range", so the first reading needs two ticks to come through. */
    range_update(&r, at100);
    CHECK_EQ(r.mm, RANGE_NONE);
    range_update(&r, at100);
    CHECK_EQ(r.raw, at100);
    CHECK_EQ(r.mm, 100);

    /* A spike on the very first tick never comes through. */
    range_init(&r);
    range_update(&r, 4095);
    CHECK_EQ(r.mm, RANGE_NONE);
    range_update(&r, at100);
    CHECK_EQ(r.raw, at100);
    CHECK_EQ(r.mm, 100);
    range_update(&r, at100);
    CHECK_EQ(r.mm, 100);

    /* A spike of one tick, up or down, is removed completely. */
    range_update(&r, 4095);
    CHECK_EQ(r.raw, at100);
    CHECK_EQ(r.mm, 100);
    range_update(&r, at100);
    range_update(&r, at100);
    range_update(&r, 0);
    CHECK_EQ(r.raw, at100);
    CHECK_EQ(r.mm, 100);
    range_update(&r, at100);
    range_update(&r, at100);

    /* A real change shows one tick later. */
    range_update(&r, at150);
    CHECK_EQ(r.mm, 100);
    range_update(&r, at150);
    CHECK_EQ(r.mm, 150);

    /* The target goes away: nothing in range, again after two ticks. */
    range_update(&r, 0);
    CHECK_EQ(r.mm, 150);
    range_update(&r, 0);
    CHECK_EQ(r.mm, RANGE_NONE);

    /* Two spikes in three ticks are no longer a single spike: the median lets them through. That is the limit of the filter. */
    range_init(&r);
    range_update(&r, at100);
    range_update(&r, at100);
    range_update(&r, at100);
    range_update(&r, 4095);
    range_update(&r, at100);
    range_update(&r, 4095);
    CHECK_EQ(r.raw, 4095);

    /* A struct that skipped range_init() still never writes outside its history. */
    r.next = 200;
    range_update(&r, at150);
    CHECK(r.next < RANGE_MEDIAN_TICKS);
}

static void
test_range_noisy(void) {
    /*
     * HRS-06 distances, each with uniform noise of +/-20 counts on every
     * tick and a spike of one tick (+1500 or -400 counts) at random, at
     * least three ticks apart. After the first two ticks every report must
     * be within the 15 mm of HRS-06.
     */
    static const int distances[] = {60, 100, 150, 200};
    int worst[4] = {0, 0, 0, 0};
    int spikes = 0;

    for (int d = 0; d < 4; d++) {
        range_t r;
        uint16_t truth = ideal_raw((double) distances[d]);
        int since_spike = 3;

        range_init(&r);
        for (int t = 0; t < 5000; t++) {
            int v = (int) truth + rng_range(-20, 20);
            if (since_spike >= 3 && rng_range(0, 9) == 0) {
                v += rng_range(0, 1) ? 1500 : -400;
                since_spike = 0;
                spikes++;
            } else {
                since_spike++;
            }
            range_update(&r, clamp_raw(v));
            if (t >= 2) {
                CHECK(r.mm != RANGE_NONE);
                int err = r.mm - distances[d];
                if (err < 0) {
                    err = -err;
                }
                if (err > worst[d]) {
                    worst[d] = err;
                }
            }
        }
        CHECK(worst[d] <= 15);
    }
    printf("  range: worst error %d / %d / %d / %d mm at 60 / 100 / 150 / 200 mm, +/-20 counts of noise and %d spikes (HRS-06: 15 mm)\n", worst[0], worst[1], worst[2], worst[3], spikes);
}

/* ---- The rail -------------------------------------------------------------------------- */

static void
test_rail_mv(void) {
    /* The Q16 factor in adc.h is the nearest whole number to the exact one. */
    CHECK(absd((double) ADC_RAIL_MV_Q16 - (double) ADC_VREF_MV * RAIL_DIVIDER_X100 * 16.0 / 100.0) <= 0.5);

    /*
     * Against the exact value for every possible reading: VDD / 4096 per
     * count, times the divider. When the factor itself had to be rounded
     * (not with the default constants), that may add 4095 * 0.5 / 65536 mV.
     */
#if (ADC_VREF_MV * RAIL_DIVIDER_X100 * 16u) % 100u == 0u
    const double tol = HALF_UNIT;
#else
    const double tol = HALF_UNIT + 4095.0 * 0.5 / 65536.0;
#endif
    double worst = 0.0;
    for (uint16_t raw = 0; raw <= 4095u; raw++) {
        double want = (double) raw * ADC_VREF_MV / 4096.0 * RAIL_DIVIDER_X100 / 100.0;
        double err = absd((double) adc_rail_mv(raw) - want);
        if (err > worst) {
            worst = err;
        }
    }
    CHECK(worst <= tol);

    /* Above full scale counts as full scale, and the result never wraps. */
    CHECK_EQ(adc_rail_mv(4096), adc_rail_mv(4095));
    CHECK_EQ(adc_rail_mv(65535), adc_rail_mv(4095));

#if ADC_VREF_MV == 3300u && RAIL_DIVIDER_X100 == 200
    /* Literal values for 3.3 V and the 10 k / 10 k divider. */
    CHECK_EQ(ADC_RAIL_MV_Q16, 105600);
    CHECK_EQ(adc_rail_mv(0), 0);
    CHECK_EQ(adc_rail_mv(1), 2);       /* 1.61 mV */
    CHECK_EQ(adc_rail_mv(2048), 3300); /* half scale is VDD at the rail */
    CHECK_EQ(adc_rail_mv(2948), 4750); /* the HRS-09 band, 4.75 V to 5.25 V */
    CHECK_EQ(adc_rail_mv(3103), 5000);
    CHECK_EQ(adc_rail_mv(3258), 5250);
    CHECK_EQ(adc_rail_mv(4095), 6598);
#endif
}

int
main(void) {
    test_config_tables();
    test_blade_force_table();
    test_blade_init();
    test_blade_contact_timing();
    test_blade_no_chatter();
    test_blade_overload();
    test_blade_setters();
    test_range_table();
    test_range_median();
    test_range_noisy();
    test_rail_mv();
    return test_result("test_analog");
}
