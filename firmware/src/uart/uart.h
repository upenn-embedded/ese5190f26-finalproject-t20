#define UART_BAUD 115200UL
#define DATA_BITS	8
#define PARITY	0
#define STOP_BITS	1
#define FLOW_CONTROL	0
#define UART_RX_PIN PIN1_bm

#ifndef UART_H
#define UART_H

void initialise_UART();
uint8_t uart_receive();

#endif
