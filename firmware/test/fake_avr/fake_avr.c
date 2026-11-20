#include <avr/io.h>

#include <string.h>

volatile uint8_t fake_SREG;
volatile uint8_t fake_CCP;
PORT_t fake_PORTA, fake_PORTB, fake_PORTC, fake_PORTD, fake_PORTE, fake_PORTF;
VPORT_t fake_VPORTF;
TCA_t fake_TCA0;
TCB_t fake_TCB0;
USART_t fake_USART1, fake_USART3;
ADC_t fake_ADC0;
TWI_t fake_TWI0;
CLKCTRL_t fake_CLKCTRL;
PORTMUX_t fake_PORTMUX;
VREF_t fake_VREF;
RSTCTRL_t fake_RSTCTRL;
MVIO_t fake_MVIO;
OPAMP_t fake_OPAMP;

#define CLEAR(reg) memset((void *) &(reg), 0, sizeof(reg))

void
fake_avr_reset(void) {
    CLEAR(fake_PORTA);
    CLEAR(fake_PORTB);
    CLEAR(fake_PORTC);
    CLEAR(fake_PORTD);
    CLEAR(fake_PORTE);
    CLEAR(fake_PORTF);
    CLEAR(fake_VPORTF);
    CLEAR(fake_TCA0);
    CLEAR(fake_TCB0);
    CLEAR(fake_USART1);
    CLEAR(fake_USART3);
    CLEAR(fake_ADC0);
    CLEAR(fake_TWI0);
    CLEAR(fake_CLKCTRL);
    CLEAR(fake_PORTMUX);
    CLEAR(fake_VREF);
    CLEAR(fake_RSTCTRL);
    CLEAR(fake_MVIO);
    CLEAR(fake_OPAMP);
    fake_CCP = 0;
    fake_SREG = FAKE_SREG_I;
}
