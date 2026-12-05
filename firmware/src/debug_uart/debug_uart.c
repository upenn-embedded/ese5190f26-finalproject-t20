/* printf console on USART3, the Curiosity Nano USB serial port. */
#include <processor/processor.h>

#include <avr/io.h>
#include <stdio.h>

#include <debug_uart/debug_uart.h>
#include <uart/uart.h>

static int
debug_uart_write(char c, FILE *stream) {
    (void) stream;

    /* Make terminal output readable with either LF or CRLF line endings. */
    if (c == '\n') {
        while (!(USART3.STATUS & USART_DREIF_bm)) {
        }
        USART3.TXDATAL = '\r';
    }

    while (!(USART3.STATUS & USART_DREIF_bm)) {
    }
    USART3.TXDATAL = (uint8_t) c;
    return 0;
}

void
debug_uart_init(void) {
    /* Curiosity Nano virtual COM: USART3 default route, TX=PB0, RX=PB1. */
    PORTMUX.USARTROUTEA &= (uint8_t) ~PORTMUX_USART3_gm;
    PORTB.DIRSET = PIN0_bm;
    PORTB.DIRCLR = PIN1_bm;

    /* AVR DB normal asynchronous mode: BAUD = 4 * F_CPU / baud. */
    USART3.BAUD = (uint16_t) ((4UL * F_CPU + UART_BAUD / 2) / UART_BAUD);
    USART3.CTRLC = USART_CMODE_ASYNCHRONOUS_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc | USART_CHSIZE_8BIT_gc;
    USART3.CTRLB = USART_RXEN_bm | USART_TXEN_bm;

    __init_stdout(debug_uart_write);
}
