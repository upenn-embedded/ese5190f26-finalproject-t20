#ifndef UART_H
#define UART_H

#include <stdint.h>

#define UART_BAUD 115200UL
#define DATA_BITS	8
#define PARITY	0
#define STOP_BITS	1
#define FLOW_CONTROL	0
#define UART_RX_PIN PIN5_bm

void initialise_UART(void);
uint8_t uart_receive(void);

#endif
