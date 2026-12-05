/* printf console on USART3, the Curiosity Nano USB serial port. */
#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#include <stdio.h> /* Declares printf(). debug_uart_init() routes stdout to USART3. */

/* Initialize USART3 on PB0/PB1 and send stdout to the Nano USB serial port.
 * Call after setting the CPU clock and before the first printf().
 * USART3 receive is also enabled so diagnostics can read console keys.
 * The ESP link uart_receive() uses USART2, not this port.
 */
void debug_uart_init(void);

#endif
