/*
 * uart.h - interrupt-driven debug UART (USART3, 115200 8N1) to the
 * Curiosity Nano's virtual COM port.
 *
 * Transmit never blocks the control loop: uart_write() queues a whole
 * message or drops it and counts the drop. At 115200 baud the link carries
 * 11520 bytes per second, so a 100 Hz telemetry line must stay under about
 * 100 characters.
 *
 * The laptop's terminal must assert DTR or the on-board debugger passes
 * nothing in either direction.
 */
#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stdint.h>

void uart_init(void);

/* Queue len bytes, all or nothing. Returns false if they did not fit. */
bool uart_write(const char *data, uint8_t len);

/* Bytes that can be queued right now without being dropped. */
uint8_t uart_tx_free(void);

/* Queue a string, waiting for space. Only for the boot banner, before the control loop starts. */
void uart_write_blocking(const char *s);

/* Next received byte, -1 if empty, or -2 on lost/corrupt input. Reset the
 * line/packet parsers on -2; the driver discards through the next newline. */
int16_t uart_read(void);

/* Messages dropped by uart_write() and received bytes lost to a full buffer. */
uint16_t uart_tx_dropped(void);
uint16_t uart_rx_overruns(void);

#endif
