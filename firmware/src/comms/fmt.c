#include "fmt.h"

void
fmt_init(fmt_t *f, char *buf, uint16_t cap) {
    f->buf = buf;
    f->len = 0;
    f->cap = cap;
    f->overflow = 0;
}

void
fmt_ch(fmt_t *f, char c) {
    if (f->len < f->cap) {
        f->buf[f->len++] = c;
    } else {
        f->overflow = 1;
    }
}

void
fmt_str(fmt_t *f, const char *s) {
    while (*s != '\0') {
        fmt_ch(f, *s++);
    }
}

void
fmt_u16(fmt_t *f, uint16_t v) {
    static const uint16_t pow10[4] = {10000u, 1000u, 100u, 10u};
    uint8_t started = 0;

    for (uint8_t i = 0; i < 4u; i++) {
        uint16_t p = pow10[i];
        char digit = '0';
        while (v >= p) {
            v = (uint16_t) (v - p);
            digit++;
        }
        if (digit != '0' || started) {
            fmt_ch(f, digit);
            started = 1;
        }
    }
    fmt_ch(f, (char) ('0' + v));
}

void
fmt_u32(fmt_t *f, uint32_t v) {
    static const uint32_t pow10[5] = {1000000000ul, 100000000ul, 10000000ul, 1000000ul, 100000ul};
    uint8_t started = 0;

    if (v <= UINT16_MAX) {
        fmt_u16(f, (uint16_t) v);
        return;
    }

    /* Leading digits one at a time in 32 bits, until what is left is below 100000. */
    for (uint8_t i = 0; i < 5u; i++) {
        uint32_t p = pow10[i];
        char digit = '0';
        while (v >= p) {
            v -= p;
            digit++;
        }
        if (digit != '0' || started) {
            fmt_ch(f, digit);
            started = 1;
        }
    }

    /*
     * The last five digits, zero padded. v < 100000 here. Padding is right
     * even when the loop above printed nothing, because the original value
     * was above 65535 and so its ten-thousands digit is not a leading zero.
     */
    (void) started;
    static const uint32_t low10[4] = {10000ul, 1000ul, 100ul, 10ul};
    for (uint8_t i = 0; i < 4u; i++) {
        uint32_t p = low10[i];
        char digit = '0';
        while (v >= p) {
            v -= p;
            digit++;
        }
        fmt_ch(f, digit);
    }
    fmt_ch(f, (char) ('0' + (uint8_t) v));
}

void
fmt_i16(fmt_t *f, int16_t v) {
    if (v < 0) {
        fmt_ch(f, '-');
        /* Negate in unsigned so INT16_MIN does not overflow. */
        fmt_u16(f, (uint16_t) (0u - (uint16_t) v));
    } else {
        fmt_u16(f, (uint16_t) v);
    }
}

void
fmt_i32(fmt_t *f, int32_t v) {
    if (v < 0) {
        fmt_ch(f, '-');
        fmt_u32(f, (uint32_t) (0ul - (uint32_t) v));
    } else {
        fmt_u32(f, (uint32_t) v);
    }
}

void
fmt_i32_x10(fmt_t *f, int32_t v) {
    uint32_t mag;

    if (v < 0) {
        fmt_ch(f, '-');
        mag = (uint32_t) (0ul - (uint32_t) v);
    } else {
        mag = (uint32_t) v;
    }
    fmt_u32(f, mag / 10u);
    fmt_ch(f, '.');
    fmt_ch(f, (char) ('0' + (uint8_t) (mag % 10u)));
}
