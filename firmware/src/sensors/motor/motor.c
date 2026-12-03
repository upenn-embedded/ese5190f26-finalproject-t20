#include <sensors/motor/motor.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdbool.h>
#include <debug_uart/debug_uart.h>
#include <stdlib.h>
#include <math.h>
#include <constants.h>

//DRIVERS
#define RIGHT_ENABLE_PIN PIN3_bm
#define LEFT_ENABLE_PIN PIN2_bm

#define RIGHT_YELLOW_DRIVER_PIN PIN3_bm
#define RIGHT_GREEN_DRIVER_PIN PIN2_bm
#define LEFT_YELLOW_DRIVER_PIN PIN0_bm
#define LEFT_GREEN_DRIVER_PIN PIN1_bm

//ENCODERS
#define RIGHT_YELLOW_ENCODER_PIN PIN0_bm
#define RIGHT_GREEN_ENCODER_PIN PIN1_bm

#define LEFT_YELLOW_ENCODER_PIN PIN2_bm
#define LEFT_GREEN_ENCODER_PIN PIN3_bm

volatile int32_t interrupts_since_last_rotation[2] = {0,0};
//0 is left, 1 is right


void init_motor_driver()
{
    // ========DRIVER==========
    //set output
    PORTC.DIRSET = RIGHT_YELLOW_DRIVER_PIN
                | RIGHT_GREEN_DRIVER_PIN
                | LEFT_YELLOW_DRIVER_PIN
                | LEFT_GREEN_DRIVER_PIN;
    
    PORTB.DIRSET = RIGHT_ENABLE_PIN 
                | LEFT_ENABLE_PIN;
    
    //enable the two motors
    PORTC.OUTSET = RIGHT_ENABLE_PIN | LEFT_ENABLE_PIN;

    // Enable split mode so we can use lower 8 bits of timer for 1 motor and higher 8 bits for other motor
    // We are using TCA1 timer because it output to Port B
    TCA1.SPLIT.CTRLD = TCA_SPLIT_SPLITM_bm;
    // Set period
    TCA1.SPLIT.LPER = 255;
    TCA1.SPLIT.HPER = 255;

    // Enable output compare for lower bits and higher bits
    TCA1.SPLIT.CTRLB = TCA_SPLIT_LCMP2EN_bm | TCA_SPLIT_HCMP0EN_bm; //by default LCMP2 goes to PB2 and HCMP0 goes to PB3

    // Start timer
    TCA1.SPLIT.CTRLA = TCA_SPLIT_ENABLE_bm;
}

void set_left_motor_duty(uint8_t speed, uint8_t direction)
{
    TCA1.SPLIT.LCMP2 = abs(speed);
    
    if(direction == 0){ //TODO: Check direction
        PORTC.OUTSET = LEFT_YELLOW_DRIVER_PIN; 
        PORTC.OUTCLR = LEFT_GREEN_DRIVER_PIN;
    }else{     
        PORTC.OUTSET = LEFT_GREEN_DRIVER_PIN;
        PORTC.OUTCLR = LEFT_YELLOW_DRIVER_PIN;
    }
}

void set_right_motor_duty(uint8_t speed, uint8_t direction)
{
    TCA1.SPLIT.HCMP0 = speed;

    if(direction == 0){ //TODO: Check direction
        PORTC.OUTSET = RIGHT_YELLOW_DRIVER_PIN;
        PORTC.OUTCLR = RIGHT_GREEN_DRIVER_PIN;
    }else{         
        PORTC.OUTSET = RIGHT_GREEN_DRIVER_PIN;
        PORTC.OUTCLR = RIGHT_YELLOW_DRIVER_PIN;
    }
}

void set_left_motor_speed(double speed){
    uint8_t compare = floor((speed / WHEEL_TOP_SPEED_CM_S) * 255);
    set_left_motor_duty(compare, speed < 0); //TODO: Check condition
}

void set_right_motor_speed(double speed){
    uint8_t compare = floor((speed / WHEEL_TOP_SPEED_CM_S) * 255);
    set_right_motor_duty(compare, speed < 0); //TODO: Check condition
}

void init_motor_encoder()
{
    // ========ENCODER==========
    //set PD0 and PD1 as input
    PORTD.DIRCLR = RIGHT_YELLOW_ENCODER_PIN | RIGHT_GREEN_ENCODER_PIN;

    //set PA2 and PA3 as input
    PORTA.DIRCLR = LEFT_YELLOW_ENCODER_PIN | LEFT_GREEN_ENCODER_PIN;

    //enable interrupt on PD0 = YELLOW
    PORTD.PIN0CTRL = PORT_ISC_BOTHEDGES_gc;

    //enable interrupt on PA2 = YELLOW
    PORTA.PIN2CTRL = PORT_ISC_BOTHEDGES_gc;

    //enable timer (https://onlinedocs.microchip.com/oxy/GUID-8FC17F92-806A-426E-8A7C-60D2F975DE7F-en-US-7/GUID-596AE9D1-8AA4-46A8-B011-3843D89649FF.html)
    // TCB0.CCMP = 0xFFFF; //setup TOP. Count till all 16 bits CONSUMED
    // TCB0.CTRLA = 1; //enables timer
}

void encoder_interrupt_handler(bool yellow, bool green, uint8_t motor)
{
    if(yellow == green){
       interrupts_since_last_rotation[motor]++; //clockwise
    }else{
       interrupts_since_last_rotation[motor]--; //anticlockwise
    }
}

//measuring right wheel encoding
ISR(PORTD_PORT_vect)
{
    if(PORTD.INTFLAGS & RIGHT_YELLOW_ENCODER_PIN){
        bool yellow = (PORTD.IN & RIGHT_YELLOW_ENCODER_PIN) != 0;
        bool green = (PORTD.IN & RIGHT_GREEN_ENCODER_PIN) != 0;
        encoder_interrupt_handler(yellow, green, 1); //1 is right
    }

    PORTD.INTFLAGS = RIGHT_YELLOW_ENCODER_PIN;
}

//measuring left wheel encoding
ISR(PORTA_PORT_vect)
{
    if(PORTA.INTFLAGS & LEFT_YELLOW_ENCODER_PIN){
        bool yellow = (PORTA.IN & LEFT_YELLOW_ENCODER_PIN) != 0;
        bool green = (PORTA.IN & LEFT_GREEN_ENCODER_PIN) != 0;
        encoder_interrupt_handler(yellow, green, 0); //0 is left
    }

    PORTA.INTFLAGS = LEFT_YELLOW_ENCODER_PIN;
}
