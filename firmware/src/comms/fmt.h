/*
 * fmt.h - build short text lines without printf.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * printf on the AVR costs several hundred microseconds per telemetry line
 * and pulls in a few kilobytes of code. These helpers convert integers by
 * repeated subtraction of powers of ten, which needs no division.
 *
 * A fmt_t never writes past its buffer. If a line does not fit, the extra
 * characters are dropped and `overflow` is set.
 */
#ifndef FMT_H
#define FMT_H

#include <stdint.h>

typedef struct {
    char *buf;
    uint16_t len;
    uint16_t cap;
    uint8_t overflow;
} fmt_t;

void fmt_init(fmt_t *f, char *buf, uint16_t cap);
void fmt_ch(fmt_t *f, char c);
void fmt_str(fmt_t *f, const char *s);
void fmt_u16(fmt_t *f, uint16_t v);
void fmt_i16(fmt_t *f, int16_t v);
void fmt_u32(fmt_t *f, uint32_t v);
void fmt_i32(fmt_t *f, int32_t v);

/* Fixed point with one decimal: 1234 -> "123.4", -5 -> "-0.5". */
void fmt_i32_x10(fmt_t *f, int32_t v);

#endif
