# Debug UART

`debug_uart_init()` enables USART3 on PB0 (TX) and PB1 (RX) and routes C
`stdout` to the Curiosity Nano USB virtual COM port. ESP32 path packets are
received separately on USART2 RX (PF5).

Call it after configuring the 4 MHz CPU clock, then use standard `printf`:

```c
#include <debug_uart/debug_uart.h>
#include <stdio.h>

debug_uart_init();
printf("ticks=%u\n", (unsigned)ticks);
```

Open the Nano's USB virtual COM port in a serial terminal or MPLAB Data
Visualizer at **115200 baud, 8 data bits, no parity, 1 stop bit**. Each
`printf` blocks while bytes are transmitted. Avoid calling it from an ISR or
time-critical control code. Integer formats work by default; floating-point
formatting may require additional XC8 linker support and program memory.

The ESP32 TX wire must connect to PF5, not PB1. PB1 remains connected to the
on-board debugger's CDC TX line.
