# AVR128DB48 pin diagram

![AVR128DB48 48-pin package pinout with encoder, motor driver, and ESP UART receive wiring](../images/avr128db48-pinout.svg)

| MCU port | Package pin | Firmware signal | Peripheral connection |
| --- | ---: | --- | --- |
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
| PF5 | 39 | USART2 RX (ALT1 route) | Feather ESP32-S3 `TX` / `Serial1` TX1 (GPIO39) |

## ESP32 to AVR UART wiring

- Feather ESP32-S3 `TX` (GPIO39) → AVR128DB48 Curiosity Nano `PF5` (USART2 RX).
- Feather `GND` → Curiosity Nano `GND`.
- Configure USART2 with the ALT1 route to use PF5, at 115200 baud, 8 data bits, no parity, and 1 stop bit.
- AVR `PB0`/`PB1` remain connected to the on-board USB serial bridge for debug output. The current waypoint upload is one-way; no AVR TX → ESP RX wire is used.
