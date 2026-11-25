#include <uart/uart.h>
#include <avr/io.h>
#include <math.h>
#include <processor/processor.h>

void initialise_UART(){
    PORTF.DIRCLR = UART_RX_PIN;
    PORTMUX.USARTROUTEA = (PORTMUX.USARTROUTEA & (uint8_t)~PORTMUX_USART2_gm)
                        | PORTMUX_USART2_ALT1_gc; // ALT1 routes USART2 RX to PF5.
    
    // Baud rate (normal asynchronous mode)
    uint32_t SAMPLING_RATE = (UART_BAUD * 16); //RX samples 16 times for each bit
    double TICKS_PER_SAMPLE = (double)F_CPU / SAMPLING_RATE;
    USART2.BAUD = (uint16_t)round(TICKS_PER_SAMPLE * 64); //hardware stores (ticks * 2**6)


    // Asynchronous, no parity, 1 stop bit, 8 data bits
    USART2.CTRLC =    USART_CMODE_ASYNCHRONOUS_gc |
                      USART_PMODE_DISABLED_gc |
                      USART_SBMODE_1BIT_gc |
                      USART_CHSIZE_8BIT_gc;

    USART2.CTRLB = USART_RXEN_bm;
}

uint8_t uart_receive(void)
{
    // Wait until a byte has arrived
    while (!(USART2.STATUS & USART_RXCIF_bm)) { }

    // Read the received byte
    return USART2.RXDATAL;
}
