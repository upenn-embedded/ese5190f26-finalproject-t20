# DeskDozer bare-Nano bench test

November 18, 2026. The only connected hardware was the USB-powered AVR128DB48 Curiosity Nano. The board reported 3.3 V. The normal firmware was rebuilt from `a907a75` with XC8 v3.10's AVR GCC and AVR-Dx device pack 2.4.286. The programmer read back and verified all 27,026 programmed bytes. SHA-256 of the Intel HEX file was `25e250cc3ad36e181d8920df3681d4f5be132935c78c1ffcbf09229f40fdaf3c`.

| Board check | Observation |
| --- | --- |
| Startup and USB console | The normal startup banner reported locked motors. The configuration reported a 100 Hz control loop. Help, configuration, gains, encoder and ADC commands answered over USB at 115200 baud. [Boot capture](boot.log) · [Console transcript](console.log) |
| LED0 heartbeat | The operator observed LED0 blinking on its own while the firmware was running. The blink period was not timed. |
| SW0 input | The operator pressed and released SW0. The firmware emitted `# STOP button` over USB. The following ADC report showed that the motor lock was still set. [Button capture](sw0.log) |
| Disconnected cliff inputs | PD0–PD3 each read 4095. All four valid and unsafe bits were set. The scan count advanced, the sampled frame age was 0–1 ms, and the firmware rejected both unlock and fixed-duty commands. [Console transcript](console.log) |
| Motion interlock and settings | The board refused all five motion commands while locked. PI gains and each channel's cliff thresholds could be changed, read back and restored. [Controls transcript](controls.log) |
| Missing peripherals | With no encoders attached, counts and decode errors were zero. With no IMU attached, the gyro log reported fault state 3 and zero samples. PD4 was open, so its ADC value has no force interpretation. [Console transcript](console.log) |
| USB task upload | 100 of 100 valid packets received the matching ACK and coordinates. All 20 packets with deliberately bad checksums and different task data received NAK. An explicit read after each rejection returned the preceding valid task. Host send-to-ACK time ranged from 9.199 to 13.875 ms, with a median of 11.919 ms. All four UART error/drop counters were zero at the end. [Console transcript](console.log) |
| Partial packet recovery | A packet deliberately left unfinished timed out and received NAK. The console discarded the rest of that unfinished line. After a newline, the previous task read back intact and a new packet at the coordinate limits was accepted. [Controls transcript](controls.log) · [Recovery transcript](packet-recovery.log) |
| Idle control loop | 6,146 consecutive periods spanned 61.460 s at zero commanded duty. The minimum was 9.980 ms and maximum was 10.018 ms. The firmware reported zero overruns, out-of-band periods and dropped lines. The longest reported control tick took 353 µs. [Timing capture](idle-timing.log) |
| Final reset and readback | A second programmer readback matched all 27,026 flash bytes and all 512 bytes of the original EEPROM. After reset the console showed locked motors, no uploaded task, default gains and cliff thresholds, and zero UART error counters. [Final state](final-state.log) |

The console transcript prefixes commands sent by the laptop with `>`. Bracketed latency measurements use the laptop's monotonic clock and include USB and host scheduling. The timing capture contains the board's raw output. From the repository root, reproduce the timing analysis with `python3 firmware/tools/analyze.py --check timing validation/sprint1/nano-2026-11-18/idle-timing.log`.

All 12 host C suites passed under AddressSanitizer and UndefinedBehaviorSanitizer. All 45 Python tests passed, including the eight plotting tests. The host tests executed 2,290 of 2,302 firmware source lines (99.48%).

The assembled robot is still needed for motor direction and PWM under drive, encoder calibration, speed settling, distance, cliff and button braking latency, and sensor measurements. The full SRS-01 workload needs the PE3 logic-analyzer trace. The SRS-09 wireless test needs the ESP32-C3, app, display and bridge UART capture.
