/*
 * bridge_uart.h - USART1 on PC4 (TX) and PC5 (RX) to the ESP32-C3 Wi-Fi bridge.
 *
 * 115200 8N1 with interrupt driven buffers, so nothing here waits for the
 * radio or the main loop. The ESP-AT module must already be in passthrough
 * mode. No network names or passwords belong in this code.
 */
#ifndef BRIDGE_UART_H
#define BRIDGE_UART_H

#include <stdbool.h>
#include <stdint.h>

void bridge_uart_init(void);
bool bridge_uart_write(const char *data, uint8_t length);

/* 0..255 byte, -1 empty, -2 stream corruption (UART error or queue overflow).
 * On -2 reset the packet parser and send NAK. Pending bytes are discarded;
 * parsing resumes only at a new @ frame marker. */
int16_t bridge_uart_read(void);
uint16_t bridge_uart_rx_errors(void);
uint16_t bridge_uart_tx_dropped(void);

#endif
