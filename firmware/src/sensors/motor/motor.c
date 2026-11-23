#include <sensors/motor/motor.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdbool.h>
#include <debug_uart/debug_uart.h>

#define RIGHT_YELLOW_PIN PIN0_bm
#define RIGHT_GREEN_PIN PIN1_bm

#define LEFT_YELLOW_PIN PIN2_bm
#define LEFT_GREEN_PIN PIN3_bm

volatile int32_t interrupts_since_last_rotation[2] = {0,0};
//0 is left, 1 is right

void init_motor_encoder()
{
    //set PD0 and PD1 as input
    PORTD.DIRCLR = RIGHT_YELLOW_PIN | RIGHT_GREEN_PIN;

    //set PA2 and PA3 as input
    PORTA.DIRCLR = LEFT_YELLOW_PIN | LEFT_GREEN_PIN;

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

ISR(PORTD_PORT_vect)
{
    if(PORTD.INTFLAGS & RIGHT_YELLOW_PIN){
        bool yellow = (PORTD.IN & RIGHT_YELLOW_PIN) != 0;
        bool green = (PORTD.IN & RIGHT_GREEN_PIN) != 0;
        encoder_interrupt_handler(yellow, green, 1); //1 is right
    }

    PORTD.INTFLAGS = RIGHT_YELLOW_PIN;
}

ISR(PORTA_PORT_vect)
{
    if(PORTA.INTFLAGS & LEFT_YELLOW_PIN){
        bool yellow = (PORTA.IN & LEFT_YELLOW_PIN) != 0;
        bool green = (PORTA.IN & LEFT_GREEN_PIN) != 0;
        encoder_interrupt_handler(yellow, green, 0); //0 is left
    }

    PORTA.INTFLAGS = LEFT_YELLOW_PIN;
}
