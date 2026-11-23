#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#include <stdio.h>  /* Declares printf(); debug_uart_init() routes stdout to USART3. */

/* Initialize USART3 on PB0/PB1 and send stdout to the Nano USB serial port.
 * Call after setting the CPU clock and before the first printf().
 * This also keeps USART3 receive enabled for uart_receive().
 */
void debug_uart_init(void);

#endif
