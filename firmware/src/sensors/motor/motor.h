#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include <stdbool.h>

#define INTERRUPTS_PER_WHEEL_ROTATION 2800U  // 14 * 100 * 2
extern volatile int32_t interrupts_since_last_rotation[2];

void init_motor_encoder();
void init_motor_driver();

void set_left_motor_duty(uint8_t speed, uint8_t direction); 
void set_right_motor_duty(uint8_t speed, uint8_t direction); 
void set_left_motor_speed(double speed); 
void set_right_motor_speed(double speed); 

#endif
