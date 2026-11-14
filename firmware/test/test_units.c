/*
 * test_units.c - host tests for the hardware-free modules:
 * quad.c, speed.c, pi.c, fmt.c and cmd.c.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "cmd.h"
#include "config.h"
#include "fit.h"
#include "fmt.h"
#include "looptime.h"
#include "pi.h"
#include "quad.h"
#include "speed.h"
#include "test.h"

/* ---- quad ------------------------------------------------------------------ */

static void
test_quad(void) {
    static const uint8_t fwd[5] = {0, 2, 3, 1, 0};
    static const uint8_t rev[5] = {0, 1, 3, 2, 0};

    for (int i = 0; i < 4; i++) {
        CHECK_EQ(quad_step(fwd[i], fwd[i + 1]), +1);
        CHECK_EQ(quad_step(rev[i], rev[i + 1]), -1);
    }
    for (uint8_t s = 0; s < 4; s++) {
        CHECK_EQ(quad_step(s, s), 0);
        CHECK_EQ(quad_step(s, (uint8_t) (s ^ 3u)), QUAD_INVALID);
    }

    /* Every table entry against the definition: the Gray-code position moves by one. */
    static const int8_t pos_of_state[4] = {0, 3, 1, 2}; /* 00, 01, 10, 11 along the forward cycle */
    for (uint8_t p = 0; p < 4; p++) {
        for (uint8_t c = 0; c < 4; c++) {
            int d = (pos_of_state[c] - pos_of_state[p] + 4) % 4;
            int want = (d == 0) ? 0 : (d == 1) ? +1 : (d == 3) ? -1 : QUAD_INVALID;
            CHECK_EQ(quad_step(p, c), want);
        }
    }

    /* A random walk of single steps must land where the reference says. */
    srand(1);
    int ref = 0;
    int32_t count = 0;
    uint8_t state = 0;
    for (int i = 0; i < 100000; i++) {
        int dir = (rand() & 1) ? 1 : -1;
        ref += dir;
        uint8_t next = fwd[((ref % 4) + 4) % 4];
        int8_t d = quad_step(state, next);
        CHECK(d == 1 || d == -1);
        count += d;
        state = next;
    }
    CHECK_EQ(count, ref);

    /* Bits above the two state bits are ignored. */
    CHECK_EQ(quad_step(0xFCu, 0xFEu), +1);
}

/* ---- speed ----------------------------------------------------------------- */

static void
test_speed(void) {
    speed_est_t s;
    const uint32_t nm = 38148; /* 34 mm wheel, 2800 counts per revolution */

    speed_init(&s, 1000, nm, 100);
    for (uint8_t w = 0; w <= 20; w++) {
        CHECK_EQ(speed_window_x10(&s, w), 0);
    }

    /* 26 counts per 10 ms tick = 2600 counts/s * 38148 nm = 99.18 mm/s. */
    int32_t c = 1000;
    for (int i = 0; i < 20; i++) {
        c += 26;
        speed_push(&s, c);
    }
    CHECK_EQ(speed_window_x10(&s, 1), 992);
    CHECK_EQ(speed_window_x10(&s, 2), 992);
    CHECK_EQ(speed_window_x10(&s, 10), 992);
    CHECK_EQ(speed_window_x10(&s, 15), 992);
    CHECK_EQ(speed_window_x10(&s, 200), 992); /* clamped to the longest window */

    /* A step in rate shows up in the short window first. */
    for (int i = 0; i < 2; i++) {
        c += 52;
        speed_push(&s, c);
    }
    CHECK_EQ(speed_window_x10(&s, 2), 1984);
    /* (8 * 26 + 2 * 52) counts in 100 ms */
    CHECK_EQ(speed_window_x10(&s, 10), (int16_t) ((312LL * 38148 * 100 + 500000) / 1000000));

    /* Reverse is the mirror image. */
    speed_init(&s, 0, nm, 100);
    c = 0;
    for (int i = 0; i < 20; i++) {
        c -= 26;
        speed_push(&s, c);
    }
    CHECK_EQ(speed_window_x10(&s, 10), -992);
    CHECK_EQ(speed_window_x10(&s, 1), -992);

    /* One count per 100 ms: 0.38 mm/s rounds to 4 (0.4 mm/s). */
    speed_init(&s, 0, nm, 100);
    speed_push(&s, 1);
    CHECK_EQ(speed_window_x10(&s, 10), 4);

    /* Absurd rates saturate instead of wrapping. */
    speed_init(&s, 0, nm, 100);
    speed_push(&s, 2000000);
    CHECK_EQ(speed_window_x10(&s, 1), INT16_MAX);
    speed_push(&s, -2000000);
    CHECK_EQ(speed_window_x10(&s, 1), INT16_MIN);
    speed_init(&s, 0, nm, 100);
    speed_push(&s, 9000); /* 3433 mm/s: inside 32-bit math, outside int16 */
    CHECK_EQ(speed_window_x10(&s, 1), INT16_MAX);

    /*
     * A jump the 32-bit maths can hold but int16 cannot: 1000 counts in one
     * tick is 3815 mm/s. It saturates in both directions.
     */
    speed_init(&s, 0, nm, 100);
    speed_push(&s, 1000);
    CHECK_EQ(speed_window_x10(&s, 1), INT16_MAX);
    speed_init(&s, 0, nm, 100);
    speed_push(&s, -1000);
    CHECK_EQ(speed_window_x10(&s, 1), INT16_MIN);
    /* Just inside the range for comparison: 850 counts is 3242.6 mm/s. */
    speed_init(&s, 0, nm, 100);
    speed_push(&s, 850);
    CHECK_EQ(speed_window_x10(&s, 1), 32426);

    /*
     * Absurd calibration values must not break the estimator. A wheel that
     * moves 1 nm per count gives a scale factor that rounds to zero, which
     * is raised to the smallest usable one. A huge one is capped.
     */
    speed_init(&s, 0, 1, 1);
    CHECK_EQ(s.k_q12, 1);
    speed_push(&s, 4096);
    CHECK_EQ(speed_window_x10(&s, 1), 1);
    speed_init(&s, 0, 4000000000u, 65535);
    CHECK_EQ(s.k_q12, INT32_MAX / 2);
    CHECK_EQ(s.delta_max, 1);
    speed_push(&s, 5);
    CHECK_EQ(speed_window_x10(&s, 1), INT16_MAX);

    /* The count wrapping past INT32_MAX does not disturb the difference. */
    speed_init(&s, INT32_MAX - 10, nm, 100);
    speed_push(&s, (int32_t) ((uint32_t) (INT32_MAX - 10) + 26u));
    CHECK_EQ(speed_window_x10(&s, 1), 992);

    /* Every reachable speed agrees with exact 64-bit math to within rounding. */
    for (uint32_t n = 20000; n <= 80000; n += 7919) {
        for (int32_t per_tick = -80; per_tick <= 80; per_tick += 3) {
            for (uint8_t w = 1; w <= 15; w++) {
                speed_init(&s, 0, n, 100);
                int32_t cc = 0;
                for (int i = 0; i < 16; i++) {
                    cc += per_tick;
                    speed_push(&s, cc);
                }
                long long exact = (long long) per_tick * n * 100;
                long long want = (exact >= 0) ? (exact + 50000) / 100000 : -((-exact + 50000) / 100000);
                if (want > INT16_MAX || want < INT16_MIN) {
                    continue;
                }
                long long got = speed_window_x10(&s, w);
                CHECK(got - want <= 1 && want - got <= 1);
            }
        }
    }

    CHECK_EQ(speed_counts_to_mm_x10(2800, 38148), 1068); /* one revolution = 106.8 mm */
    CHECK_EQ(speed_counts_to_mm_x10(-2800, 38148), -1068);
    CHECK_EQ(speed_counts_to_mm_x10(0, 38148), 0);
    CHECK_EQ(speed_mm_to_counts(500, 38148), 13107);
    CHECK_EQ(speed_mm_to_counts(-500, 38148), -13107);
    CHECK_EQ(speed_mm_to_counts(500, 0), 0);
    CHECK_EQ(speed_counts_to_mm_x10(INT32_MAX, 4000000000u), INT32_MAX);
    CHECK_EQ(speed_counts_to_mm_x10(INT32_MIN, 4000000000u), INT32_MIN);

    /* The compile-time constant in config.h matches the formula. */
    long long want_nm = (long long) (3.14159265358979 * (double) WHEEL_DIAMETER_UM * 1000.0 / (double) ENC_COUNTS_PER_WHEEL_REV + 0.5);
    CHECK(NM_PER_COUNT - want_nm <= 1 && want_nm - NM_PER_COUNT <= 1);
}

/* ---- pi -------------------------------------------------------------------- */

static void
test_pi(void) {
    pi_state_t s;
    pi_gains_t g = {.kp_q8 = 256, .ki_q8 = 256, .kff_q8 = 128, .ff_offset = 100, .out_max = 1200, .rate_hz = 100};

    pi_reset(&s);

    /* No error: only the feedforward. 0.5 * 600 + 100. */
    CHECK_EQ(pi_update(&s, &g, 600, 600), 400);
    CHECK_EQ(s.integ_q8, 0);
    CHECK_EQ(pi_update(&s, &g, -600, -600), -400);

    /* Proportional: kp = 1.0, error = +50. */
    pi_reset(&s);
    g.ki_q8 = 0;
    CHECK_EQ(pi_update(&s, &g, 600, 550), 450);
    CHECK_EQ(pi_update(&s, &g, 600, 650), 350);
    CHECK_EQ(pi_update(&s, &g, -600, -550), -450);

    /* Integral: ki = 1.0 per second, error 100 at 100 Hz adds one duty count per tick. */
    pi_reset(&s);
    g.kp_q8 = 0;
    g.ki_q8 = 256;
    for (int i = 1; i <= 10; i++) {
        CHECK_EQ(pi_update(&s, &g, 600, 500), 400 + i);
    }
    CHECK_EQ(s.integ_q8, 10 * 256);

    /* A zero setpoint returns 0 and forgets the integral. */
    CHECK_EQ(pi_update(&s, &g, 0, 500), 0);
    CHECK_EQ(s.integ_q8, 0);

    /* Saturation clamps, and the integrator does not wind up behind the clamp. */
    pi_reset(&s);
    g.kp_q8 = 2560; /* 10.0 */
    g.ki_q8 = 25600;
    for (int i = 0; i < 500; i++) {
        CHECK_EQ(pi_update(&s, &g, 1000, 0), 1200);
        CHECK_EQ(s.saturated, 1);
    }
    CHECK_EQ(s.integ_q8, 0);
    /* The moment the error reverses, the output comes straight off the limit. */
    CHECK(pi_update(&s, &g, 1000, 1100) < 1200);
    CHECK_EQ(s.saturated, 0);

    pi_reset(&s);
    for (int i = 0; i < 500; i++) {
        CHECK_EQ(pi_update(&s, &g, -1000, 0), -1200);
    }
    CHECK_EQ(s.integ_q8, 0);

    /* Saturated low is flagged just like saturated high. */
    pi_reset(&s);
    g.kp_q8 = 2560;
    g.ki_q8 = 25600;
    CHECK_EQ(pi_update(&s, &g, -1000, 0), -1200);
    CHECK_EQ(s.saturated, 1);

    /*
     * While the output sits on a limit, the integrator may still move away
     * from that limit. A large feedforward pins the output high here while
     * the wheel is too fast, so the error is negative and the integrator
     * comes down: error -1000 with ki = 100 per second at 100 Hz is a step
     * of -1000 duty counts, from +600 to -400.
     */
    pi_reset(&s);
    g.kp_q8 = 0;
    g.kff_q8 = 2560; /* the feedforward alone asks for 10000 */
    g.ff_offset = 0;
    s.integ_q8 = (int32_t) 600 * 256;
    CHECK_EQ(pi_update(&s, &g, 1000, 2000), 1200);
    CHECK_EQ(s.saturated, 1);
    CHECK_EQ(s.integ_q8, -(int32_t) 400 * 256);
    /* The mirror image: pinned low, wheel too slow in reverse, the integrator comes up. */
    s.integ_q8 = -(int32_t) 600 * 256;
    CHECK_EQ(pi_update(&s, &g, -1000, -2000), -1200);
    CHECK_EQ(s.integ_q8, (int32_t) 400 * 256);
    /* It never moves further into the limit the output is pinned against. */
    s.integ_q8 = (int32_t) 600 * 256;
    CHECK_EQ(pi_update(&s, &g, 1000, 0), 1200);
    CHECK_EQ(s.integ_q8, (int32_t) 600 * 256);
    s.integ_q8 = -(int32_t) 600 * 256;
    CHECK_EQ(pi_update(&s, &g, -1000, 0), -1200);
    CHECK_EQ(s.integ_q8, -(int32_t) 600 * 256);

    /*
     * The integrator has its own bound of out_max, in both directions, even
     * when the output is not on a limit. A negative feedforward gain holds
     * the output down here, so only that bound stops the integrator.
     */
    pi_reset(&s);
    g.kp_q8 = 0;
    g.ki_q8 = 25600;
    g.kff_q8 = -2560; /* -10 per unit: the feedforward alone asks for -10000 */
    g.ff_offset = 0;
    for (int i = 0; i < 200; i++) {
        (void) pi_update(&s, &g, 1000, 0);
    }
    CHECK_EQ(s.integ_q8, (int32_t) 1200 * 256);
    pi_reset(&s);
    for (int i = 0; i < 200; i++) {
        (void) pi_update(&s, &g, -1000, 0);
    }
    CHECK_EQ(s.integ_q8, -(int32_t) 1200 * 256);

    /*
     * One step of the integrator is bounded too. With the largest gain, the
     * largest error and a 1 Hz rate a single step would be 2.1e9, which
     * added to an integrator that is already full would overflow 32 bits.
     */
    g.ki_q8 = 32767;
    g.rate_hz = 1;
    s.integ_q8 = (int32_t) 1200 * 256;
    (void) pi_update(&s, &g, INT16_MAX, INT16_MIN);
    CHECK_EQ(s.integ_q8, (int32_t) 1200 * 256);
    s.integ_q8 = -(int32_t) 1200 * 256;
    (void) pi_update(&s, &g, INT16_MIN, INT16_MAX);
    CHECK_EQ(s.integ_q8, -(int32_t) 1200 * 256);
    g.rate_hz = 100;
    g.kff_q8 = 128;
    g.ff_offset = 100;

    /* The integrator is bounded even when the output is not saturated by it alone. */
    pi_reset(&s);
    g.kp_q8 = 0;
    g.kff_q8 = 0;
    g.ff_offset = 0;
    g.ki_q8 = 32767;
    for (int i = 0; i < 2000; i++) {
        (void) pi_update(&s, &g, 3000, -3000);
    }
    CHECK(s.integ_q8 <= (int32_t) 1200 * 256);
    for (int i = 0; i < 4000; i++) {
        (void) pi_update(&s, &g, -3000, 3000);
    }
    CHECK(s.integ_q8 >= -(int32_t) 1200 * 256);

    /* Extreme inputs with extreme gains stay inside the limits (run under UBSan). */
    static const int16_t ext[] = {INT16_MIN, -3000, -1, 1, 3000, INT16_MAX};
    static const int16_t gext[] = {INT16_MIN, -1, 0, 1, INT16_MAX};
    for (size_t a = 0; a < 6; a++) {
        for (size_t b = 0; b < 6; b++) {
            for (size_t k = 0; k < 5; k++) {
                for (uint16_t rate = 1; rate <= 1000; rate = (uint16_t) (rate * 10)) {
                    pi_gains_t x = {.kp_q8 = gext[k], .ki_q8 = gext[k], .kff_q8 = gext[k], .ff_offset = gext[k], .out_max = 1200, .rate_hz = rate};
                    pi_reset(&s);
                    for (int i = 0; i < 50; i++) {
                        int16_t out = pi_update(&s, &x, ext[a], ext[b]);
                        CHECK(out >= -1200 && out <= 1200);
                    }
                }
            }
        }
    }

    /* Bad configuration is refused rather than dividing by zero. */
    pi_gains_t bad = g;
    bad.rate_hz = 0;
    CHECK_EQ(pi_update(&s, &bad, 500, 0), 0);
    bad = g;
    bad.out_max = 0;
    CHECK_EQ(pi_update(&s, &bad, 500, 0), 0);
}

/* ---- fmt ------------------------------------------------------------------- */

static const char *
fmt_done(fmt_t *f) {
    static char out[64];
    memcpy(out, f->buf, f->len);
    out[f->len] = '\0';
    return out;
}

static void
test_fmt(void) {
    char buf[40];
    char want[40];
    fmt_t f;

    static const uint32_t u32s[] = {0,      1,       9,        10,        99,        100,        999,        1000,        9999,        10000,       65535, 65536,     99999,      100000,      100001,
                                    999999, 1000000, 10000000, 100000000, 999999999, 1000000000, 2147483647, 2147483648u, 4294967295u, 4000000000u, 70000, 123456789, 1000000001, 3000000000u, 65537};
    for (size_t i = 0; i < sizeof u32s / sizeof u32s[0]; i++) {
        fmt_init(&f, buf, sizeof buf);
        fmt_u32(&f, u32s[i]);
        snprintf(want, sizeof want, "%lu", (unsigned long) u32s[i]);
        CHECK(strcmp(fmt_done(&f), want) == 0);

        fmt_init(&f, buf, sizeof buf);
        fmt_i32(&f, (int32_t) u32s[i]);
        snprintf(want, sizeof want, "%ld", (long) (int32_t) u32s[i]);
        CHECK(strcmp(fmt_done(&f), want) == 0);

        fmt_init(&f, buf, sizeof buf);
        fmt_i32(&f, (int32_t) (0u - u32s[i]));
        snprintf(want, sizeof want, "%ld", (long) (int32_t) (0u - u32s[i]));
        CHECK(strcmp(fmt_done(&f), want) == 0);
    }

    for (uint32_t v = 0; v <= 65535; v++) {
        fmt_init(&f, buf, sizeof buf);
        fmt_u16(&f, (uint16_t) v);
        snprintf(want, sizeof want, "%u", (unsigned) v);
        CHECK(strcmp(fmt_done(&f), want) == 0);

        fmt_init(&f, buf, sizeof buf);
        fmt_i16(&f, (int16_t) v);
        snprintf(want, sizeof want, "%d", (int) (int16_t) v);
        CHECK(strcmp(fmt_done(&f), want) == 0);
    }

    srand(2);
    for (int i = 0; i < 200000; i++) {
        uint32_t v = ((uint32_t) rand() << 16) ^ (uint32_t) rand();
        if (i & 1) {
            v >>= (rand() % 32);
        }
        fmt_init(&f, buf, sizeof buf);
        fmt_u32(&f, v);
        snprintf(want, sizeof want, "%lu", (unsigned long) v);
        CHECK(strcmp(fmt_done(&f), want) == 0);
    }

    static const struct {
        int32_t v;
        const char *s;
    } x10[] = {{0, "0.0"}, {5, "0.5"}, {-5, "-0.5"}, {1234, "123.4"}, {-1234, "-123.4"}, {10, "1.0"}, {INT32_MIN, "-214748364.8"}, {INT32_MAX, "214748364.7"}};
    for (size_t i = 0; i < sizeof x10 / sizeof x10[0]; i++) {
        fmt_init(&f, buf, sizeof buf);
        fmt_i32_x10(&f, x10[i].v);
        CHECK(strcmp(fmt_done(&f), x10[i].s) == 0);
    }

    /* A full buffer drops the rest and says so, without writing past the end. */
    char small[8];
    memset(small, '#', sizeof small);
    fmt_init(&f, small, 4);
    fmt_str(&f, "ab");
    fmt_u32(&f, 123456);
    CHECK_EQ(f.len, 4);
    CHECK_EQ(f.overflow, 1);
    CHECK(memcmp(small, "ab12####", 8) == 0);

    fmt_init(&f, buf, sizeof buf);
    fmt_str(&f, "D,");
    fmt_i16(&f, -32768);
    fmt_ch(&f, ',');
    fmt_u16(&f, 0);
    CHECK(strcmp(fmt_done(&f), "D,-32768,0") == 0);
    CHECK_EQ(f.overflow, 0);
}

/* ---- cmd ------------------------------------------------------------------- */

static void
test_cmd(void) {
    cmd_t c;

    CHECK(cmd_parse("", &c) && c.letter == 0 && c.argc == 0);
    CHECK(cmd_parse("   ", &c) && c.letter == 0);
    CHECK(cmd_parse("x", &c) && c.letter == 'x' && c.argc == 0);
    CHECK(cmd_parse("v 100 -100 2000", &c) && c.letter == 'v' && c.argc == 3 && c.argv[0] == 100 && c.argv[1] == -100 && c.argv[2] == 2000);
    CHECK(cmd_parse("  g,384,5120 ,179,  +120  ", &c) && c.letter == 'g' && c.argc == 4 && c.argv[3] == 120);
    CHECK(cmd_parse("s\t60", &c) && c.letter == 's' && c.argc == 1 && c.argv[0] == 60);
    CHECK(cmd_parse("r 999999999", &c) && c.argv[0] == 999999999);
    CHECK(cmd_parse("r -999999999", &c) && c.argv[0] == -999999999);
    CHECK(cmd_parse("a 1 2 3 4 5", &c) && c.argc == 5);

    CHECK(!cmd_parse("stop", &c));  /* a command is one letter */
    CHECK(!cmd_parse("v 10x", &c)); /* trailing junk */
    CHECK(!cmd_parse("v abc", &c));
    CHECK(!cmd_parse("v -", &c));
    CHECK(!cmd_parse("v --5", &c));
    CHECK(!cmd_parse("v 1.5", &c));
    CHECK(!cmd_parse("r 1000000000", &c)); /* too many digits */
    CHECK(!cmd_parse("r 99999999999999", &c));
    CHECK(!cmd_parse("a 1 2 3 4 5 6", &c)); /* too many arguments */

    /* Line assembly. */
    cmd_line_t l;
    cmd_line_init(&l);
    const char *in = "v 60 60";
    for (const char *p = in; *p; p++) {
        CHECK(!cmd_line_feed(&l, *p));
    }
    CHECK(cmd_line_feed(&l, '\r'));
    CHECK(strcmp(l.buf, "v 60 60") == 0 && !l.overflow);
    cmd_line_init(&l);
    /* The \n of a \r\n pair arrives as an empty line. */
    CHECK(cmd_line_feed(&l, '\n'));
    CHECK(l.buf[0] == '\0' && l.len == 0);

    /* An over-long line is discarded whole, and the one after it is intact. */
    cmd_line_init(&l);
    for (int i = 0; i < 200; i++) {
        CHECK(!cmd_line_feed(&l, '9'));
    }
    CHECK(cmd_line_feed(&l, '\n'));
    CHECK(l.overflow && l.buf[0] == '\0');
    cmd_line_init(&l);
    CHECK(!cmd_line_feed(&l, 'x'));
    CHECK(cmd_line_feed(&l, '\n'));
    CHECK(strcmp(l.buf, "x") == 0 && !l.overflow);

    /* The longest line that fits is kept. */
    cmd_line_init(&l);
    for (unsigned i = 0; i < CMD_LINE_MAX - 1u; i++) {
        CHECK(!cmd_line_feed(&l, 'a'));
    }
    CHECK(cmd_line_feed(&l, '\n'));
    CHECK(!l.overflow && strlen(l.buf) == CMD_LINE_MAX - 1u);
}

/* ---- fit ------------------------------------------------------------------- */

static void
test_fit(void) {
    fit_points_t p;
    fit_result_t r;

    /* An exact line: speed = 1.5 * (duty - 100). */
    fit_clear(&p);
    for (int16_t d = 120; d <= 1200; d = (int16_t) (d + 120)) {
        fit_add(&p, d, (int16_t) ((d > 100) ? (3 * (d - 100)) / 2 : 0));
    }
    CHECK(fit_line(&p, 100, &r));
    CHECK_EQ(r.k_q8, 384);
    CHECK_EQ(r.deadband, 100);
    CHECK_EQ(r.used, 9); /* the 120 point is 30, below the 100 threshold */

    /* Points inside the deadband read zero and must not drag the line down. */
    fit_clear(&p);
    for (int16_t d = 120; d <= 1200; d = (int16_t) (d + 120)) {
        fit_add(&p, d, (int16_t) ((d > 400) ? 2 * (d - 400) : 0));
    }
    CHECK(fit_line(&p, 100, &r));
    CHECK_EQ(r.k_q8, 512);
    CHECK_EQ(r.deadband, 400);
    CHECK_EQ(r.used, 7);

    /* Too little data, or data that is not a rising line, is refused. */
    fit_clear(&p);
    CHECK(!fit_line(&p, 100, &r));
    fit_add(&p, 600, 500);
    fit_add(&p, 1200, 1400);
    CHECK(!fit_line(&p, 100, &r));
    fit_add(&p, 900, 50); /* below the threshold, so still only two points */
    CHECK(!fit_line(&p, 100, &r));
    CHECK_EQ(r.used, 2);

    fit_clear(&p);
    for (int16_t d = 120; d <= 1200; d = (int16_t) (d + 120)) {
        fit_add(&p, d, 0); /* motors unpowered: nothing moved */
    }
    CHECK(!fit_line(&p, 100, &r));
    CHECK_EQ(r.used, 0);

    fit_clear(&p);
    for (int16_t d = 120; d <= 1200; d = (int16_t) (d + 120)) {
        fit_add(&p, d, 800); /* flat: slope zero */
    }
    CHECK(!fit_line(&p, 100, &r));

    fit_clear(&p);
    for (int16_t d = 120; d <= 1200; d = (int16_t) (d + 120)) {
        fit_add(&p, d, (int16_t) (2000 - d)); /* falling */
    }
    CHECK(!fit_line(&p, 100, &r));

    /* A point exactly at the speed threshold counts. A failed fit reports zeros, not leftovers. */
    fit_clear(&p);
    fit_add(&p, 240, 100);
    fit_add(&p, 360, 300);
    fit_add(&p, 480, 500);
    CHECK(fit_line(&p, 100, &r));
    CHECK_EQ(r.used, 3);
    CHECK(!fit_line(&p, 101, &r)); /* one point drops out, and two are not enough */
    CHECK_EQ(r.used, 2);
    CHECK_EQ(r.k_q8, 0);
    CHECK_EQ(r.deadband, 0);

    /* Exactly three usable points are enough, and they give the exact line. */
    fit_clear(&p);
    fit_add(&p, 400, 300);
    fit_add(&p, 600, 600);
    fit_add(&p, 800, 900);
    CHECK(fit_line(&p, 100, &r));
    CHECK_EQ(r.k_q8, 384); /* 1.5 per count */
    CHECK_EQ(r.deadband, 200);
    CHECK_EQ(r.used, 3);

    /* Every point at the same duty has no slope to fit. It must be refused, not divided by zero. */
    fit_clear(&p);
    for (int i = 0; i < 5; i++) {
        fit_add(&p, 600, (int16_t) (500 + i * 10));
    }
    CHECK(!fit_line(&p, 100, &r));
    CHECK_EQ(r.k_q8, 0);

    /*
     * A nearly flat line far above zero. The slope rounds to 3 / 256 and the
     * point where it would cross zero speed lies millions of counts below
     * zero, so the reported deadband saturates at the smallest int16.
     */
    fit_clear(&p);
    fit_add(&p, 100, 30000);
    fit_add(&p, 200, 30001);
    fit_add(&p, 300, 30002);
    CHECK(fit_line(&p, 100, &r));
    CHECK_EQ(r.k_q8, 3);
    CHECK_EQ(r.deadband, INT16_MIN);

    /* A slope too small to express (under 1 / 512 per count) is refused, since gains from it would be absurd. */
    fit_clear(&p);
    fit_add(&p, 0, 500);
    fit_add(&p, 500, 500);
    fit_add(&p, 1000, 501);
    CHECK(!fit_line(&p, 100, &r));
    CHECK_EQ(r.k_q8, 0);
    CHECK_EQ(r.used, 3);

    /* Adding past the capacity is ignored. */
    fit_clear(&p);
    for (int i = 0; i < 40; i++) {
        fit_add(&p, (int16_t) (100 + i * 10), (int16_t) (200 + i * 10));
    }
    CHECK_EQ(p.n, FIT_MAX_POINTS);

    /* Gains: kp = 2.0 / 1.4 = 1.4286 -> 366 in Q8, ki = kp / 0.08 s -> 4575. */
    int16_t kp, ki;
    fit_gains(358, 20, 80, &kp, &ki); /* k = 358 / 256 = 1.398 */
    CHECK_EQ(kp, 366);
    CHECK_EQ(ki, 4575);
    /* The defaults in config.h follow the same rule for k = 1.4. */
    CHECK(abs(PI_KP_Q8 - kp) <= 2);
    CHECK(abs(PI_KI_Q8 - ki) <= 25);

    fit_gains(0, 20, 80, &kp, &ki);
    CHECK(kp == 0 && ki == 0);
    fit_gains(358, 20, 0, &kp, &ki);
    CHECK(kp == 0 && ki == 0);
    fit_gains(1, 255, 1, &kp, &ki); /* absurd inputs saturate */
    CHECK(kp == INT16_MAX && ki == INT16_MAX);
}

/* ---- looptime --------------------------------------------------------------- */

static void
test_looptime(void) {
    looptime_t t;

    looptime_reset(&t);
    CHECK_EQ(looptime_average_us(&t), 0);
    CHECK_EQ(t.count, 0);

    CHECK_EQ(looptime_period(&t, 10000), 10000);
    CHECK_EQ(looptime_period(&t, 9990), 9990);
    CHECK_EQ(looptime_period(&t, 10020), 10020);
    CHECK_EQ(t.count, 3);
    CHECK_EQ(t.min_us, 9990);
    CHECK_EQ(t.max_us, 10020);
    CHECK_EQ(t.out_of_band, 0);
    CHECK_EQ(looptime_average_us(&t), 10003); /* 30010 / 3, rounded */

    /* An average below 10 ms rounds to the nearest microsecond too: 9998 and 9999 give 9998.5, which rounds to 9998. */
    looptime_reset(&t);
    (void) looptime_period(&t, 9998);
    (void) looptime_period(&t, 9999);
    CHECK_EQ(looptime_average_us(&t), 9998);
    (void) looptime_period(&t, 9999);
    CHECK_EQ(looptime_average_us(&t), 9999); /* 9998.67 */

    /* The band is 9000 to 11000 us inclusive. */
    looptime_reset(&t);
    (void) looptime_period(&t, 9000);
    (void) looptime_period(&t, 11000);
    CHECK_EQ(t.out_of_band, 0);
    (void) looptime_period(&t, 8999);
    (void) looptime_period(&t, 11001);
    CHECK_EQ(t.out_of_band, 2);

    /* A very long gap is clamped for the telemetry line but still counted as out of band. */
    looptime_reset(&t);
    CHECK_EQ(looptime_period(&t, 70000), 65535);
    CHECK_EQ(t.max_us, 65535);
    CHECK_EQ(t.out_of_band, 1);

    /* Two hours at 100 Hz: the average must still be right. A plain sum of periods wraps after 71 minutes. */
    looptime_reset(&t);
    for (uint32_t i = 0; i < 720000u; i++) {
        (void) looptime_period(&t, (i & 1u) ? 10004u : 9998u);
    }
    CHECK_EQ(t.count, 720000);
    CHECK_EQ(looptime_average_us(&t), 10001);
    CHECK(t.min_us <= looptime_average_us(&t) && looptime_average_us(&t) <= t.max_us);

    /* Persistently late periods saturate the sum and never overflow it (run under UBSan). */
    looptime_reset(&t);
    for (uint32_t i = 0; i < 200000u; i++) {
        (void) looptime_period(&t, 65535);
    }
    CHECK(looptime_average_us(&t) > 60000 && looptime_average_us(&t) <= 65535);
    looptime_reset(&t);
    for (uint32_t i = 0; i < 400000u; i++) {
        (void) looptime_period(&t, 0);
    }
    CHECK_EQ(looptime_average_us(&t), 0);
    CHECK_EQ(t.min_us, 0);

    /* The two counters stop at their largest value. They never wrap back to a small, innocent looking number. */
    looptime_reset(&t);
    for (uint32_t i = 0; i < 65540u; i++) {
        (void) looptime_period(&t, 12000);
        looptime_overrun(&t);
    }
    CHECK_EQ(t.out_of_band, 65535);
    CHECK_EQ(t.overruns, 65535);

    looptime_reset(&t);
    looptime_exec(&t, 180);
    looptime_exec(&t, 395);
    looptime_exec(&t, 200);
    CHECK_EQ(t.exec_max_us, 395);
    looptime_exec(&t, 99999);
    CHECK_EQ(t.exec_max_us, 65535);
    looptime_overrun(&t);
    looptime_overrun(&t);
    CHECK_EQ(t.overruns, 2);
}

int
main(void) {
    test_quad();
    test_speed();
    test_pi();
    test_fmt();
    test_cmd();
    test_fit();
    test_looptime();
    return test_result("test_units");
}
