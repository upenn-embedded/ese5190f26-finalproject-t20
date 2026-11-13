#include "quad.h"

#define INV QUAD_INVALID

const int8_t quad_lut[16] = {
    /* current:  00   01   10   11 */
    /* prev 00 */ 0,   -1,  +1,  INV,
    /* prev 01 */ +1,  0,   INV, -1,
    /* prev 10 */ -1,  INV, 0,   +1,
    /* prev 11 */ INV, +1,  -1,  0,
};
