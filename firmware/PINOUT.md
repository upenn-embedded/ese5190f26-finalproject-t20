# AVR128DB48 pin diagram

![AVR128DB48 48-pin package pinout with encoder, motor driver, and ESP UART receive wiring](../images/avr128db48-pinout.svg)

| MCU port | Package pin | Firmware signal | Peripheral connection |
| --- | ---: | --- | --- |
| PA4 | 48 | SPI0 MOSI | Display data input |
| PA6 | 2 | SPI0 SCK | Display clock |
| PA7 | 3 | Display chip select | Display CS |
| PC4 | 16 | Display reset | Display reset |
| PC5 | 17 | Display data/command | Display D/C |
| PA2 | 46 | Left encoder yellow, edge interrupt | Left encoder yellow wire |
| PA3 | 47 | Left encoder green, sampled | Left encoder green wire |
| PD0 | 20 | Right encoder yellow, edge interrupt | Right encoder yellow wire |
| PD1 | 21 | Right encoder green, sampled | Right encoder green wire |
| PC0 | 10 | Left direction yellow | Left motor driver direction input 1* |
| PC1 | 11 | Left direction green | Left motor driver direction input 2* |
| PC3 | 13 | Right direction yellow | Right motor driver direction input 1* |
| PC2 | 12 | Right direction green | Right motor driver direction input 2* |
| PB2 | 6 | TCA1 WO2, left PWM | Left motor driver PWM input* |
| PB3 | 7 | TCA1 WO3, right PWM | Right motor driver PWM input* |
| PB0 | 4 | USART3 TX | On-board USB serial bridge |
| PB1 | 5 | USART3 RX | On-board USB serial bridge |
| PF5 | 39 | USART2 RX (ALT1 route) | ESP32-C3 `TXI` / `Serial1` TX (GPIO21) |
| PF4 | 38 | USART2 TX (ALT1 route) | ESP32-C3 `RXI` / `Serial1` RX (GPIO20) |

## ESP32 to AVR UART wiring

- ESP32-C3 `TXI` (GPIO21) → AVR128DB48 Curiosity Nano `PF5` (USART2 RX).
- AVR128DB48 Curiosity Nano `PF4` (USART2 TX) → ESP32-C3 `RXI` (GPIO20).
- ESP32-C3 `GND` → Curiosity Nano `GND`.
- Configure USART2 with the ALT1 route to use PF4/PF5, at 115200 baud, 8 data bits, no parity, and 1 stop bit.
- AVR `PB0`/`PB1` remain connected to the on-board USB serial bridge for debug output.
