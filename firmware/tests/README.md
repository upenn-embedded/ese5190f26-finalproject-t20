# DeskDozer component diagnostics

These standalone programs target the **AVR128DB48 Curiosity Nano**. Build with
`make -C firmware/tests`; the three AVR HEX files appear in
`firmware/tests/build/`. Flash **one at a time** using MPLAB X / PICkit or the
Curiosity Nano programmer. Each uses the Nano virtual COM port at **115200 8N1**
for output. Build paths in the Makefile match the XC8 and AVR-Dx pack versions
installed on this machine; override `XC8`, `OBJCOPY`, or `DFP` if needed.

The image supplied with this request labels a Feather ESP32-S3. The link test
instead targets the corrected **SparkFun ESP32-C3 MINI-1 / Pro Micro** board:
its **TXI / GPIO21** connects through the indicated 2.2 kΩ series resistor to
AVR **PF5**; grounds must be common. The diagnostic needs only this one data
wire. Do not connect the ESP to the Nano's PB1 USB debug RX pin. The ESP test
sketch is `esp32_c3_uart/esp32_c3_uart.ino`. Select the matching SparkFun
ESP32-C3 board and enable **USB CDC On Boot** so `Serial` uses USB; upload it,
open its USB serial monitor at 115200, and type `t`. The AVR should report
`Packet count=2`, then float32 words `(3F800000,40000000,00000000,type 0)`
and `(40400000,40800000,3FC90FDA,type 2)`, then `Packet complete`. The words
represent `(1,2,0)` and `(3,4,~1.570796)` respectively. This verifies the
actual little-endian waypoint format,
not just a text UART echo. The current one-way protocol has no AVR ACK.
Flash the rebuilt `build/uart_protocol.hex` to the AVR before retrying; the
diagnostic now buffers both points before printing so USB console output cannot
overflow the 115200-baud receive stream. If a packet fails partway through,
reset the AVR before the next attempt because this wire format has no sync byte.

For **IMU**, flash `imu.hex`. The LSM6DSOX breakout needs 3.3 V, GND,
SDA→**PF2**, SCL→**PF3** and I2C pullups. The AVR uses **TWI1** for these pins.
The monitor should show `WHO_AM_I=0x6C` and changing raw gyro/accel values
as the board moves. Address `0x6A` assumes SA0 low; edit `IMU_ADDR` to `0x6B`
if the breakout's address strap is high. Raw values are signed 16-bit counts,
with no calibration or physical-unit conversion.

For **motor and encoder**, flash `motor_encoder.hex`. Keep the wheels off the
desk for this test. Power the TB6612 logic and encoders from 3.3 V, connect
driver STBY to 3.3 V, and supply VM from the separate motor battery with a
common ground. The AVR pins are PWM **PB2/PB3**, direction **PC0/PC1** and
**PC3/PC2**, left encoder **PA2/PA3**, right encoder **PD0/PD1**. Type `l`,
`r`, or `b` into the Nano USB serial monitor to run the chosen motor(s) for
one second at 25% duty. It prints signed cumulative encoder counts every
100 ms and stops automatically. Type `s` to stop between runs. If a wheel
spins but its count stays zero, inspect its A/B wiring and encoder power.
The sign depends on motor and encoder wire order; these diagnostics do not
calibrate forward direction.
