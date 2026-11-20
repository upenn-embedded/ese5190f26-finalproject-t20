#include "bridge_uart.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "config.h"

#define BRIDGE_BAUD     115200ul
#define BRIDGE_BAUD_REG ((uint16_t) ((4ul * F_CPU_HZ + BRIDGE_BAUD / 2ul) / BRIDGE_BAUD))
#define RX_SIZE         128u
#define TX_SIZE         128u

static uint8_t rx_data[RX_SIZE];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile bool rx_fault;
static volatile uint16_t rx_errors;
static uint8_t tx_data[TX_SIZE];
static volatile uint8_t tx_head;
static volatile uint8_t tx_tail;
static uint16_t tx_dropped;

void
bridge_uart_init(void) {
    USART1.CTRLA = 0;
    USART1.CTRLB = 0;
    PORTMUX.USARTROUTEA = (uint8_t) ((PORTMUX.USARTROUTEA & (uint8_t) ~PORTMUX_USART1_gm) | PORTMUX_USART1_ALT1_gc);
    PORTC.OUTSET = PIN4_bm;
    PORTC.DIRSET = PIN4_bm;
    PORTC.DIRCLR = PIN5_bm;
    PORTC.PIN5CTRL = PORT_PULLUPEN_bm;
    rx_head = 0;
    rx_tail = 0;
    rx_fault = false;
    rx_errors = 0;
    tx_head = 0;
    tx_tail = 0;
    tx_dropped = 0;
    USART1.BAUD = BRIDGE_BAUD_REG;
    USART1.CTRLC = USART_CMODE_ASYNCHRONOUS_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc | USART_CHSIZE_8BIT_gc;
    USART1.CTRLB = USART_RXEN_bm | USART_TXEN_bm | USART_RXMODE_NORMAL_gc;
    USART1.CTRLA = USART_RXCIE_bm;
}

ISR(USART1_RXC_vect) {
    /* Status belongs to this byte only when read before RXDATAL. */
    uint8_t status = USART1.RXDATAH;
    uint8_t byte = USART1.RXDATAL;
    uint8_t next = (uint8_t) ((rx_head + 1u) & (RX_SIZE - 1u));
    if ((status & (USART_BUFOVF_bm | USART_FERR_bm | USART_PERR_bm)) || next == rx_tail) {
        rx_errors++;
        rx_fault = true;
    }
    if (!rx_fault) {
        rx_data[rx_head] = byte;
        rx_head = next;
    }
}

ISR(USART1_DRE_vect) {
    uint8_t tail = tx_tail;
    if (tail == tx_head) {
        USART1.CTRLA &= (uint8_t) ~USART_DREIE_bm;
        return;
    }
    USART1.TXDATAL = tx_data[tail];
    tx_tail = (uint8_t) ((tail + 1u) & (TX_SIZE - 1u));
}

int16_t
bridge_uart_read(void) {
    uint8_t sreg = SREG;
    cli();
    if (rx_fault) {
        rx_tail = rx_head;
        rx_fault = false;
        SREG = sreg;
        return -2;
    }
    uint8_t tail = rx_tail;
    if (tail == rx_head) {
        SREG = sreg;
        return -1;
    }
    uint8_t byte = rx_data[tail];
    rx_tail = (uint8_t) ((tail + 1u) & (RX_SIZE - 1u));
    SREG = sreg;
    return (int16_t) byte;
}

bool
bridge_uart_write(const char *data, uint8_t length) {
    uint8_t free_bytes = (uint8_t) ((uint8_t) (tx_tail - tx_head - 1) & (TX_SIZE - 1u));
    if (length > free_bytes) {
        tx_dropped++;
        return false;
    }
    uint8_t head = tx_head;
    for (uint8_t i = 0; i < length; ++i) {
        tx_data[head] = (uint8_t) data[i];
        head = (uint8_t) ((head + 1u) & (TX_SIZE - 1u));
    }
    __asm__ __volatile__("" ::: "memory"); /* tx_data is not volatile: keep its writes before the publish */
    tx_head = head;
#ifndef SIM_BUILD
    uint8_t sreg = SREG;
    cli();
    USART1.CTRLA |= USART_DREIE_bm;
    SREG = sreg;
#endif
    return true;
}

uint16_t
bridge_uart_rx_errors(void) {
    uint8_t sreg = SREG;
    cli();
    uint16_t errors = rx_errors;
    SREG = sreg;
    return errors;
}

uint16_t
bridge_uart_tx_dropped(void) {
    return tx_dropped;
}
