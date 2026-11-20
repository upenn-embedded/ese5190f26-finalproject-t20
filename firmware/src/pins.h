/*
 * pins.h - which pin of the AVR128DB48 Curiosity Nano does what.
 *
 * AVR only: this file includes <avr/io.h>. The same pin map, with wiring
 * notes, is in firmware/README.md.
 *
 *   PB0  USART3 TX -> on-board debugger virtual COM port (board label "CDC RX")
 *   PB1  USART3 RX <- on-board debugger virtual COM port (board label "CDC TX")
 *   PB2  SW0, the on-board button, active low: STOP
 *   PB3  LED0, the on-board LED, active low: heartbeat
 *   PB4  TB6612 STBY (needs the external 1 k pull-down to GND, HRS-10)
 *   PC0  TB6612 PWMA   TCA0 WO0, left motor
 *   PC1  TB6612 PWMB   TCA0 WO1, right motor
 *   PC2  TB6612 AIN1   PC3  TB6612 AIN2
 *   PC6  TB6612 BIN1   PC7  TB6612 BIN2
 *   PE3  control-task timing pin, toggles at every 10 ms task start (SRS-01)
 *   PC4  USART1 TX -> ESP32-C3 RX    PC5 USART1 RX <- ESP32-C3 TX
 *   PA2  TWI0 SDA                   PA3 TWI0 SCL (external pull-ups)
 *   PD0..PD3 four QRE1113 analog outputs; PD4 raw FSR divider and OP1 IN+
 *   PD5  OP1 OUT, the buffered FSR  PD6 Sharp IR range sensor (divider)
 *   PD7  5 V rail monitor (divider)
 *   PF2  left encoder, one channel     PF3  left encoder, the other channel
 *   PF4  right encoder, one channel    PF5  right encoder, the other channel
 *
 * Why these pins:
 *   - PORTC is the only place TCA0 can drive PWM without landing on the
 *     crystals (PA0/PA1), the debug UART (PB0/PB1), TWI0 (PA2/PA3) or the
 *     analog pins (PORTD, PORTE).
 *   - All four direction pins are on one port, so an interrupt can brake
 *     both motors with a single register write (see motor_isr.h).
 *   - PC4 and PC5 are left free: with PC0/PC1 used for PWM, the Wi-Fi bridge
 *     goes on USART1's alternate pins there.
 *
 * Which encoder wire is "A" does not matter. Swapping the two channels of a
 * wheel only flips the count direction, which ENC_*_SIGN in config.h fixes.
 */
#ifndef PINS_H
#define PINS_H

#include <avr/io.h>

/* ---- Debug UART (USART3, default pins) ------------------------------------- */

#define DBG_USART      USART3
#define DBG_PORT       PORTB
#define DBG_TX_bm      PIN0_bm
#define DBG_RX_bm      PIN1_bm
#define DBG_RX_PINCTRL PORTB.PIN1CTRL
#define DBG_DRE_vect   USART3_DRE_vect
#define DBG_RXC_vect   USART3_RXC_vect

/* ---- On-board button and LED ------------------------------------------------ */

#define SW0_PORT      PORTB
#define SW0_bm        PIN2_bm
#define SW0_PINCTRL   PORTB.PIN2CTRL
#define SW0_PORT_vect PORTB_PORT_vect

#define LED0_PORT PORTB
#define LED0_bm   PIN3_bm

/* ---- TB6612FNG ---------------------------------------------------------------- */

#define MOTOR_PORT      PORTC
#define MOTOR_PWMA_bm   PIN0_bm /* TCA0 WO0, left */
#define MOTOR_PWMB_bm   PIN1_bm /* TCA0 WO1, right */
#define MOTOR_AIN1_bm   PIN2_bm
#define MOTOR_AIN2_bm   PIN3_bm
#define MOTOR_BIN1_bm   PIN6_bm
#define MOTOR_BIN2_bm   PIN7_bm
#define MOTOR_IN_ALL_bm (MOTOR_AIN1_bm | MOTOR_AIN2_bm | MOTOR_BIN1_bm | MOTOR_BIN2_bm)
#define MOTOR_TCA_ROUTE PORTMUX_TCA0_PORTC_gc

#define MOTOR_STBY_PORT PORTB
#define MOTOR_STBY_bm   PIN4_bm

/* ---- Wheel encoders ------------------------------------------------------------ */

/* The two channels of a wheel must be on neighbouring pins: the ISR shifts and masks. */
#define ENC_PORT        PORTF
#define ENC_VPORT       VPORTF
#define ENC_PORT_vect   PORTF_PORT_vect
#define ENC_LEFT_SHIFT  2 /* PF2, PF3 */
#define ENC_RIGHT_SHIFT 4 /* PF4, PF5 */
#define ENC_ALL_bm      ((uint8_t) ((3u << ENC_LEFT_SHIFT) | (3u << ENC_RIGHT_SHIFT)))
#define ENC_PINCTRL(n)  (*(&PORTF.PIN0CTRL + (n)))

/* ---- Control-task timing pin (SRS-01) ------------------------------------------- */

#define TIMING_PORT PORTE
#define TIMING_bm   PIN3_bm

/*
 * In the CONTACT_PROBE build (make flash-contact-probe) the same pin copies
 * the blade contact flag instead, for the SRS-06 oscilloscope test. Every
 * other header pin is already taken in the pinout guide.
 */
#define PROBE_PORT TIMING_PORT
#define PROBE_bm   TIMING_bm

/* ---- Analog inputs on PORTD (ADC0, see adc.c) ------------------------------------ */

/*
 * AINn is PDn for n = 0..7, so the scan in adc.c steps through MUXPOS 0..7.
 *   PD0..PD3  the four cliff sensors
 *   PD4       the raw FSR divider, which is also OP1's positive input
 *   PD5       OP1's output: the FSR through a unity-gain buffer (FSR_USE_BUFFER)
 *   PD6       the Sharp IR range sensor through a 10 k / 10 k divider
 *   PD7       the 5 V rail through a 10 k / 10 k divider
 */
#define ANALOG_PORT PORTD

#endif
