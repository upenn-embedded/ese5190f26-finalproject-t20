/* Motor PWM and direction control and the encoder tick counters. */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

// Measured with encoder power on: five output-wheel revolutions produced
// 6154 left and 6041 right A-edge interrupts (1231 and 1208 per turn).
// Their midpoint is about 1220. The datasheet's 12 counts per motor turn
// and 34:1 gearbox would imply 816 with our A-both-edges decoding, but that
// does not match the installed motors.
#define INTERRUPTS_PER_WHEEL_ROTATION 1220U
extern volatile int32_t interrupts_since_last_rotation[2];

void init_motor_encoder(void);
void init_motor_driver(void);

void set_left_motor_duty(uint8_t speed, uint8_t direction);
void set_right_motor_duty(uint8_t speed, uint8_t direction);
void set_left_motor_speed(double speed);
void set_right_motor_speed(double speed);

#endif
