#include <sensors/motor/motor.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdbool.h>
#include <debug_uart/debug_uart.h>

#define YELLOW_PIN PIN0_bm
#define GREEN_PIN PIN1_bm

volatile bool is_first_reading = true;
volatile int32_t interrupts_since_last_rotation = 0;

void init_motor_encoder()
{
    //set PD0 and PD1 as input
    PORTD.DIRCLR = YELLOW_PIN | GREEN_PIN;

    //enable interrupt on PD0
    PORTD.PIN0CTRL = PORT_ISC_BOTHEDGES_gc;

    //enable timer (https://onlinedocs.microchip.com/oxy/GUID-8FC17F92-806A-426E-8A7C-60D2F975DE7F-en-US-7/GUID-596AE9D1-8AA4-46A8-B011-3843D89649FF.html)
    // TCB0.CCMP = 0xFFFF; //setup TOP. Count till all 16 bits CONSUMED
    // TCB0.CTRLA = 1; //enables timer
}

void encoder_interrupt_handler()
{
    if(is_first_reading){
        is_first_reading = false;
        return;
    }

    bool yellow = (PORTD.IN & YELLOW_PIN) != 0;
    bool green = (PORTD.IN & GREEN_PIN) != 0;

    if(yellow == green){
       interrupts_since_last_rotation++; //clockwise
    }else{
        interrupts_since_last_rotation--; //anticlockwise
    }

}

ISR(PORTD_PORT_vect)
{
    if(PORTD.INTFLAGS & YELLOW_PIN){
        PORTD.INTFLAGS = YELLOW_PIN;
        encoder_interrupt_handler();
    }
}
