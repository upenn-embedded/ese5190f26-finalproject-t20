# DeskDozer component diagnostics

These standalone programs target the **AVR128DB48 Curiosity Nano**. Build with
`make -C firmware/tests`. The six AVR HEX files appear in
`firmware/tests/build/`. Flash **one at a time** using MPLAB X / PICkit or the
Curiosity Nano programmer. Each uses the Nano virtual COM port at **115200 8N1**
for output. Build paths in the Makefile match the XC8 and AVR-Dx pack versions
installed on this machine. Override `XC8`, `OBJCOPY`, or `DFP` if needed.

The link test targets the **SparkFun ESP32-C3 MINI-1 / Pro Micro** board:
its **TXI / GPIO21** connects through a 2.2 kΩ series resistor to
AVR **PF5**. Grounds must be common. The diagnostic needs only this one data
wire. Do not connect the ESP to the Nano's PB1 USB debug RX pin. The ESP test
sketch is `esp32_c3_uart/esp32_c3_uart.ino`. Select the matching SparkFun
ESP32-C3 board and enable **USB CDC On Boot** so `Serial` uses USB. Upload it,
open its USB serial monitor at 115200, and type `t`. The AVR should report
`Packet count=2`, then float32 words `(3F800000,40000000,eventType 0)`
and `(40400000,40800000,eventType 2)`, then `Packet complete`. The words
represent `GO_TO(1,2)` and `GO_TO(3,4)` respectively. This verifies the
actual little-endian command format,
not just a text UART echo. The current one-way protocol has no AVR ACK.
Each UART packet starts with `A5 5A C3 3D`, followed by the two-byte command count.
Flash the rebuilt `build/uart_protocol.hex` to the AVR before retrying. The
diagnostic now buffers both commands before printing so USB console output cannot
overflow the 115200-baud receive stream. If a packet fails partway through,
reset the AVR before the next attempt. The marker lets it skip startup noise,
but an incomplete packet still has no timeout.

For **IMU**, flash `imu.hex`. The LSM6DSOX breakout needs 3.3 V, GND,
SDA→**PF2**, SCL→**PF3** and I2C pullups. The AVR uses **TWI1** for these pins.
The monitor should show `WHO_AM_I=0x6C` and changing raw gyro/accel values
as the board moves. Address `0x6A` assumes SA0 low. Edit `IMU_ADDR` to `0x6B`
if the breakout's address strap is high. Raw values are signed 16-bit counts,
with no calibration or physical-unit conversion.

For **motor and encoder**, flash `motor_encoder.hex`. Keep the wheels off the
desk for this test. Power the TB6612 logic and encoders from 3.3 V, connect
driver STBY to 3.3 V, and supply VM from the separate motor battery with a
common ground. The AVR pins are PWM **PB2/PB3**, direction **PC0/PC1** and
**PC3/PC2**, left encoder **PA2/PA3**, right encoder **PD0/PD1**. Type `l`,
`r`, or `b` into the Nano USB serial monitor to run the chosen motor(s) for
one second at 50% duty. It prints signed cumulative encoder counts every
100 ms and stops automatically. Type `s` to stop between runs. If a wheel
spins but its count stays zero, inspect its A/B wiring and encoder power.
The sign depends on motor and encoder wire order. These diagnostics do not
calibrate forward direction.
With motors stopped, type `z` to zero the counts, move the robot straight by
one measured wheel circumference, then type `p` to print both raw counts.

For **wheel top speed**, flash `motor_top_speed.hex`. Both motors start stopped.
With both wheels lifted, type `l` or `r` to run just that wheel forward at full
PWM for three seconds. For robot speed on a clear floor, type `b` to run both
wheels forward at full PWM for two seconds. The program prints encoder ticks
for each one-second interval after stopping automatically. `s` stops it early.
Use the later interval after acceleration. With the current 6.5 cm wheel
diameter and the current measured 1220 interrupts per wheel revolution,
speed in cm/s is `ticks_per_second * pi * 6.5 / 1220`. Test at the motor battery voltage you
expect to use. For the floor test, also measure how far the robot actually
travels: encoder speed can be high if a wheel slips, and the two wheel speeds
may differ.

For the minimum reliable in-place turn speed, flash `motor_turn_floor.hex`.
Place the robot on a clear floor away from edges with its normal motor battery.
The motors remain stopped until a command arrives. Send `a` through `i` for
clockwise trials at commanded wheel speeds from 1.0 to 5.0 cm/s in 0.5 cm/s
steps. Uppercase `A` through `I` repeats them counterclockwise. Each trial
stops after 750 ms and reports left and right encoder ticks. `s` stops early.
Use `j`/`J` for 1.25 cm/s and `k`/`K` for 1.75 cm/s when narrowing the threshold.
Start with `i` and `I`, then step downward until either wheel fails to move
reliably. Confirm the body actually turns: encoder ticks alone cannot detect
wheel slip. Restore the production firmware after testing.

For the minimum reliable forward speed, flash `motor_forward_floor.hex` and
place the robot on a clear floor with its normal motor battery. The motors stay
stopped until commanded. Send `a` through `i` for 1.0 to 5.0 cm/s in 0.5 cm/s
steps, `j` for 1.25 cm/s, or `k` for 1.75 cm/s. Each trial moves both wheels
forward for at most 750 ms, then stops and prints each wheel's encoder ticks.
Send `s` to stop early. Check that the robot body actually advances, and repeat
near the lowest speed before choosing a controller minimum. Restore the
production firmware after testing.

## Requirement checks over Wi-Fi

`bridge_checks.py` runs on a laptop on the same network as the robot and talks only to the ESP32
bridge. It needs Python 3 and nothing else. Pass the IP address the ESP32 prints at boot.

`python3 bridge_checks.py IP gaps --seconds 120` records pose packets while you run a route from the
app and prints the largest gap between them (SRS-13, limit 500 ms).

`python3 bridge_checks.py IP deliver --count 100` sends 100 one point routes at the robot's own
position, so it barely moves. A route counts only when the AVR reads it whole and reports back
(HRS-08, at least 99 of 100). Stand 3 m from the robot for this one.

`python3 bridge_checks.py IP drive --cm 50` and `python3 bridge_checks.py IP turn --deg 90` send one
straight drive or one turn for SRS-03. Measure the real result on the floor with a ruler.
