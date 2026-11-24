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
| PB1 | 5 | USART3 RX | ESP `Serial1` TX1; also on-board USB serial bridge |
