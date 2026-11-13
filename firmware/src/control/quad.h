/*
 * quad.h - 4x quadrature decoding table.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * A state is two bits, (A << 1) | B. Each valid transition changes exactly
 * one bit and is worth one count:
 *
 *   forward: 00 -> 10 -> 11 -> 01 -> 00   (+1 each)
 *   reverse: 00 -> 01 -> 11 -> 10 -> 00   (-1 each)
 *
 * A transition where both bits change means an edge was missed. It returns
 * QUAD_INVALID so the caller can count it instead of guessing a direction.
 */
#ifndef QUAD_H
#define QUAD_H

#include <stdint.h>

#define QUAD_INVALID 2

/* Index: (previous state << 2) | current state. */
extern const int8_t quad_lut[16];

static inline int8_t
quad_step(uint8_t prev, uint8_t curr) {
    return quad_lut[(uint8_t) (((prev & 3u) << 2) | (curr & 3u))];
}

#endif
