#include "trig.h"

/*
 * sin() over the first quadrant in 128 steps of 0.703125 degrees, Q14.
 * Straight lines between neighbouring entries stay within 0.4 counts of the
 * true curve, so with the rounding of the entries and of the interpolation
 * every result is within 2 counts.
 */
#define SIN_STEPS 128u

static const int16_t sin_table[SIN_STEPS + 1u] = {
    0,     201,   402,   603,   804,   1005,  1205,  1406,  1606,  1806,  2006,  2205,  2404,  2603,  2801,  2999,  3196,  3393,  3590,  3786,  3981,  4176,
    4370,  4563,  4756,  4948,  5139,  5330,  5520,  5708,  5897,  6084,  6270,  6455,  6639,  6823,  7005,  7186,  7366,  7545,  7723,  7900,  8076,  8250,
    8423,  8595,  8765,  8935,  9102,  9269,  9434,  9598,  9760,  9921,  10080, 10238, 10394, 10549, 10702, 10853, 11003, 11151, 11297, 11442, 11585, 11727,
    11866, 12004, 12140, 12274, 12406, 12537, 12665, 12792, 12916, 13039, 13160, 13279, 13395, 13510, 13623, 13733, 13842, 13949, 14053, 14155, 14256, 14354,
    14449, 14543, 14635, 14724, 14811, 14896, 14978, 15059, 15137, 15213, 15286, 15357, 15426, 15493, 15557, 15619, 15679, 15736, 15791, 15843, 15893, 15941,
    15986, 16029, 16069, 16107, 16143, 16176, 16207, 16235, 16261, 16284, 16305, 16324, 16340, 16353, 16364, 16373, 16379, 16383, 16384,
};

/*
 * atan(2^-i) as a fraction of a full turn (2^32 = 360 degrees), for the
 * CORDIC loop in trig_atan2(). After 18 steps what is left is below
 * atan(2^-17), about 0.0004 degrees.
 */
#define CORDIC_STEPS 18u

static const uint32_t cordic_atan[CORDIC_STEPS] = {
    536870912ul, 316933406ul, 167458907ul, 85004756ul, 42667331ul, 21354465ul, 10679838ul, 5340245ul, 2670163ul,
    1335087ul,   667544ul,    333772ul,    166886ul,   83443ul,    41722ul,    20861ul,    10430ul,   5215ul,
};

#define QUARTER_TURN 0x40000000ul /* 90 degrees as a fraction of a turn */
#define HALF_TURN    0x80000000ul

int32_t
trig_wrap(int32_t udeg) {
    if (udeg > -TRIG_HALF_TURN && udeg <= TRIG_HALF_TURN) {
        return udeg; /* the usual case, and the only one without a division */
    }
    udeg %= TRIG_FULL_TURN; /* now strictly between -360 and +360 degrees */
    if (udeg > TRIG_HALF_TURN) {
        udeg -= TRIG_FULL_TURN;
    } else if (udeg <= -TRIG_HALF_TURN) {
        udeg += TRIG_FULL_TURN;
    }
    return udeg;
}

/* The angle as a binary fraction of a turn, 2^32 = 360 degrees. */
static uint32_t
to_turns(int32_t udeg) {
    int32_t w = trig_wrap(udeg);
    uint32_t u = (w < 0) ? (uint32_t) (w + TRIG_FULL_TURN) : (uint32_t) w; /* 0 to just under 360 degrees */

    /* 2^56 / 360e6 = 200159983.4, so this is u * 2^32 / 360e6 without a division. */
    return (uint32_t) (((uint64_t) u * 200159983ull) >> 24);
}

/* sin over the first quadrant. p runs from 0 to QUARTER_TURN (0 to 90 degrees). */
static int16_t
quarter_sin(uint32_t p) {
    uint32_t i = p >> 23; /* 2^30 / 128 steps = 2^23 per step */

    if (i >= SIN_STEPS) {
        return sin_table[SIN_STEPS];
    }
    uint32_t frac = (p >> 7) & 0xffffu; /* where p lies between entry i and i + 1, 16 bits */
    uint32_t step = (uint32_t) (sin_table[i + 1u] - sin_table[i]); /* never negative in the first quadrant */
    return (int16_t) (sin_table[i] + (int16_t) ((step * frac + 0x8000u) >> 16));
}

static int16_t
sin_turns(uint32_t a) {
    uint32_t p = a & (QUARTER_TURN - 1u); /* position inside the quadrant */

    switch (a >> 30) {
    case 0:
        return quarter_sin(p);
    case 1:
        return quarter_sin(QUARTER_TURN - p);
    case 2:
        return (int16_t) -quarter_sin(p);
    default:
        return (int16_t) -quarter_sin(QUARTER_TURN - p);
    }
}

int16_t
trig_sin(int32_t udeg) {
    return sin_turns(to_turns(udeg));
}

int16_t
trig_cos(int32_t udeg) {
    /* cos(a) = sin(a + 90 degrees). Adding in turns wraps around by itself. */
    return sin_turns(to_turns(udeg) + QUARTER_TURN);
}

static int64_t
abs64(int64_t v) {
    return (v < 0) ? -v : v;
}

int32_t
trig_atan2(int32_t y, int32_t x) {
    if (x == 0 && y == 0) {
        return 0;
    }

    /*
     * CORDIC in vectoring mode: rotate the vector onto the +x axis in ever
     * smaller steps and add up the step angles. It converges for vectors
     * within about 99 degrees of +x, so the left half-plane is first turned
     * by 180 degrees. int64 keeps the negation of INT32_MIN in range.
     */
    int64_t xs = x;
    int64_t ys = y;
    uint32_t angle = 0; /* fraction of a turn */

    if (xs < 0) {
        xs = -xs;
        ys = -ys;
        angle = HALF_TURN;
    }

    /*
     * Scale so the larger component lies in [2^28, 2^29). That leaves enough
     * bits for every step, and even after the CORDIC gain of 1.65 the values
     * stay below 2^31.
     */
    int64_t big = (xs > abs64(ys)) ? xs : abs64(ys);
    while (big >= (1ll << 29)) {
        xs /= 2;
        ys /= 2;
        big /= 2;
    }
    while (big < (1ll << 28)) {
        xs *= 2;
        ys *= 2;
        big *= 2;
    }

    int32_t xi = (int32_t) xs;
    int32_t yi = (int32_t) ys;
    for (uint8_t i = 0; i < CORDIC_STEPS; i++) {
        /* Shifts only ever see values that are not negative, so each one is well defined. */
        int32_t dx = xi >> i; /* xi stays positive */
        int32_t dy = (yi >= 0) ? (yi >> i) : -((-yi) >> i);
        if (yi > 0) {
            xi += dy;
            yi -= dx;
            angle += cordic_atan[i];
        } else {
            xi -= dy;
            yi += dx;
            angle -= cordic_atan[i];
        }
    }

    /* Back to signed microdegrees, rounded: 360e6 / 2^32 microdegrees per unit. */
    int64_t turns = (angle >= HALF_TURN) ? (int64_t) angle - (1ll << 32) : (int64_t) angle;
    int64_t prod = turns * TRIG_FULL_TURN;
    int64_t udeg = (prod >= 0) ? (prod + (1ll << 31)) / (1ll << 32) : (prod - (1ll << 31)) / (1ll << 32);
    if (udeg <= -TRIG_HALF_TURN) {
        udeg += TRIG_FULL_TURN; /* -180 degrees is written as +180 */
    }
    return (int32_t) udeg;
}

uint16_t
trig_isqrt(uint32_t v) {
    uint32_t r = 0;
    uint32_t bit = 1ul << 30;

    while (bit > v) {
        bit >>= 2;
    }
    while (bit != 0u) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t) r;
}
