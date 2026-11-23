#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include <stdbool.h>

#define INTERRUPTS_PER_WHEEL_ROTATION 2800U  // 14 * 100 * 2
#define WHEEL_RADIUS 1.43 //cm

extern volatile int32_t interrupts_since_last_rotation[2];

void init_motor_encoder();

#endif
