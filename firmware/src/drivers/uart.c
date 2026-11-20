#include "uart.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#include "config.h"
#include "pins.h"

/* 256 so the uint8_t indices wrap on their own. One slot stays empty. */
#define TX_SIZE 256u
#define RX_SIZE 64u /* power of two */

/* Normal-speed asynchronous mode: BAUD = 64 * f_clk / (16 * baud), rounded. */
#define BAUD_REG ((uint16_t) ((4ul * F_CPU_HZ + DEBUG_BAUD / 2ul) / DEBUG_BAUD))

static uint8_t tx_buf[TX_SIZE];
static volatile uint8_t tx_head; /* next slot to fill, written by the main loop */
static volatile uint8_t tx_tail; /* next slot to send, written by the ISR */

static uint8_t rx_buf[RX_SIZE];
static volatile uint8_t rx_head; /* written by the ISR */
static volatile uint8_t rx_tail; /* written by the main loop */

static uint16_t tx_dropped;
static volatile uint16_t rx_overruns;
static volatile uint8_t rx_fault;
static uint8_t rx_discard; /* ISR only */

void
uart_init(void) {
    /* TX idles high, and must be an output: the USART does not set the direction. */
    DBG_PORT.OUTSET = DBG_TX_bm;
    DBG_PORT.DIRSET = DBG_TX_bm;

    /*
     * The debugger does not drive our RX line until a terminal opens the
     * port, and the board has no pull-up there. Without this one the pin
     * floats and receives garbage.
     */
    DBG_PORT.DIRCLR = DBG_RX_bm;
    DBG_RX_PINCTRL = PORT_PULLUPEN_bm;

    DBG_USART.BAUD = BAUD_REG;
    DBG_USART.CTRLC = USART_CMODE_ASYNCHRONOUS_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc | USART_CHSIZE_8BIT_gc;
    DBG_USART.CTRLB = USART_RXEN_bm | USART_TXEN_bm | USART_RXMODE_NORMAL_gc;
    DBG_USART.CTRLA = USART_RXCIE_bm;
}

ISR(DBG_DRE_vect) {
    uint8_t tail = tx_tail;

    if (tail == tx_head) {
        /* Nothing left. This interrupt fires for as long as the register is empty, so turn it off. */
        DBG_USART.CTRLA &= (uint8_t) ~USART_DREIE_bm;
        return;
    }
    DBG_USART.TXDATAL = tx_buf[tail];
    tx_tail = (uint8_t) (tail + 1u);
}

ISR(DBG_RXC_vect) {
    uint8_t status = DBG_USART.RXDATAH; /* status belongs to the byte read below */
    uint8_t c = DBG_USART.RXDATAL;      /* reading clears the interrupt flag */
    uint8_t head = rx_head;
    uint8_t next = (uint8_t) ((head + 1u) & (RX_SIZE - 1u));

    if ((status & (USART_FERR_bm | USART_PERR_bm | USART_BUFOVF_bm)) || next == rx_tail) {
        rx_overruns++;
        rx_fault = 1;
        rx_discard = 1;
        rx_head = rx_tail; /* flush bytes belonging to the damaged line */
    }
    if (rx_discard) {
        if (c == '\n' || c == '\r') {
            rx_discard = 0;
        }
        return;
    }
    rx_buf[head] = c;
    rx_head = next;
}

uint8_t
uart_tx_free(void) {
    /* tx_tail is one byte, so reading it while the ISR runs is safe. */
    return (uint8_t) (tx_tail - tx_head - 1u);
}

static void
tx_kick(void) {
#ifndef SIM_BUILD
    /* CTRLA is also changed by the ISR, so this read-modify-write needs interrupts off. */
    uint8_t sreg = SREG;
    cli();
    DBG_USART.CTRLA |= USART_DREIE_bm;
    SREG = sreg;
#endif
    /*
     * SIM_BUILD: the MPLAB X simulator delivers this interrupt to the wrong
     * vector, so a simulator build leaves it off and nothing is transmitted.
     */
}

bool
uart_write(const char *data, uint8_t len) {
    if (len > uart_tx_free()) {
        tx_dropped++;
        return false;
    }
    uint8_t head = tx_head;
    for (uint8_t i = 0; i < len; i++) {
        tx_buf[head] = (uint8_t) data[i];
        head = (uint8_t) (head + 1u);
    }
    __asm__ __volatile__("" ::: "memory"); /* tx_buf is not volatile: keep its writes before the publish */
    tx_head = head; /* publish only after the bytes are in place */
    tx_kick();
    return true;
}

void
uart_write_blocking(const char *s) {
    while (*s != '\0') {
        while (uart_tx_free() == 0u) {
            /* The ISR drains the buffer. Interrupts must be on when this is called. */
        }
        uint8_t head = tx_head;
        tx_buf[head] = (uint8_t) *s++;
        __asm__ __volatile__("" ::: "memory");
        tx_head = (uint8_t) (head + 1u);
        tx_kick();
    }
}

int16_t
uart_read(void) {
    uint8_t sreg = SREG;
    cli();
    if (rx_fault) {
        rx_fault = 0;
        SREG = sreg;
        return -2;
    }
    uint8_t tail = rx_tail;

    if (tail == rx_head) {
        SREG = sreg;
        return -1;
    }
    uint8_t c = rx_buf[tail];
    rx_tail = (uint8_t) ((tail + 1u) & (RX_SIZE - 1u));
    SREG = sreg;
    return (int16_t) c;
}

uint16_t
uart_tx_dropped(void) {
    return tx_dropped;
}

uint16_t
uart_rx_overruns(void) {
    uint8_t sreg = SREG;
    cli();
    uint16_t n = rx_overruns;
    SREG = sreg;
    return n;
}
