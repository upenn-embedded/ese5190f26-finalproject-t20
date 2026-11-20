/*
 * A stand-in for <avr/io.h> so the register level drivers compile on a laptop.
 *
 * It includes Microchip's real AVR128DB48 header, which gives the exact
 * register structs and bit masks the firmware is built with. It then points
 * every peripheral the firmware uses at ordinary memory, so a unit test can
 * set a register, call a driver function or an interrupt handler, and look
 * at what the driver wrote.
 *
 * What this does NOT imitate is the behavior of the hardware. A fake
 * register is just a variable:
 *   - writing a 1 to an interrupt flag does not clear it
 *   - OUTSET, OUTCLR and OUTTGL do not change OUT, they just hold the last
 *     value written to them
 *   - VPORTF.IN and PORTF.IN are separate variables
 * Tests therefore check what a driver wrote and how it reacts to the values
 * a test puts in. Whether the real chip behaves the way the driver assumes
 * can only be checked on the board.
 */
#ifndef FAKE_AVR_IO_H
#define FAKE_AVR_IO_H

#include <stdint.h>

#define _AVR_IO_H_          /* the device header insists on being included through <avr/io.h> */
#define _SFR_MEM8(address)  (*(volatile uint8_t *) (address))
#define _SFR_MEM16(address) (*(volatile uint16_t *) (address))
#define _VECTOR(number)     __vector_##number
#define BADISR_vect         __vector_default

#include "ioavr128db48.h" /* found through -isystem $(DFP)/include/avr, see the Makefile */

/* ---- Fake storage for every register the firmware touches ------------------------ */

extern volatile uint8_t fake_SREG;
extern volatile uint8_t fake_CCP;
extern PORT_t fake_PORTA, fake_PORTB, fake_PORTC, fake_PORTD, fake_PORTE, fake_PORTF;
extern VPORT_t fake_VPORTF;
extern TCA_t fake_TCA0;
extern TCB_t fake_TCB0;
extern USART_t fake_USART1, fake_USART3;
extern ADC_t fake_ADC0;
extern TWI_t fake_TWI0;
extern CLKCTRL_t fake_CLKCTRL;
extern PORTMUX_t fake_PORTMUX;
extern VREF_t fake_VREF;
extern RSTCTRL_t fake_RSTCTRL;
extern MVIO_t fake_MVIO;
extern OPAMP_t fake_OPAMP;

#undef SREG
#undef CCP
#undef PORTA
#undef PORTB
#undef PORTC
#undef PORTD
#undef PORTE
#undef PORTF
#undef VPORTF
#undef TCA0
#undef TCB0
#undef USART1
#undef USART3
#undef ADC0
#undef TWI0
#undef CLKCTRL
#undef PORTMUX
#undef VREF
#undef RSTCTRL
#undef MVIO
#undef OPAMP

#define SREG    fake_SREG
#define CCP     fake_CCP
#define PORTA   fake_PORTA
#define PORTB   fake_PORTB
#define PORTC   fake_PORTC
#define PORTD   fake_PORTD
#define PORTE   fake_PORTE
#define PORTF   fake_PORTF
#define VPORTF  fake_VPORTF
#define TCA0    fake_TCA0
#define TCB0    fake_TCB0
#define USART1  fake_USART1
#define USART3  fake_USART3
#define ADC0    fake_ADC0
#define TWI0    fake_TWI0
#define CLKCTRL fake_CLKCTRL
#define PORTMUX fake_PORTMUX
#define VREF    fake_VREF
#define RSTCTRL fake_RSTCTRL
#define MVIO    fake_MVIO
#define OPAMP   fake_OPAMP

/* On the chip this unlocks a protected register first. Here it is a plain write. */
#define _PROTECTED_WRITE(reg, value) ((reg) = (value))

/* Bit 7 of SREG is the global interrupt enable. */
#define FAKE_SREG_I 0x80u

/* Zero every fake register and turn "interrupts" on, as after sei(). Call at the start of each test. */
void fake_avr_reset(void);

#endif
