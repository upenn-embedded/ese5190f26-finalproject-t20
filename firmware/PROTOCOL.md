# Sprint 1 object upload

The robot stores one object and the target it should be pushed to. Receiving a packet never starts any motion. Coordinates are whole millimeters in the board frame, where x points right, y points toward the back, and the front left corner is (0,0). The firmware only checks that a point lies inside the 1016 × 762 mm board. Deciding whether there is enough clearance to push is left to the planner, which comes in a later sprint.

## Packet format

A packet is one line of text with this exact layout.

```text
@TASK,1,sequence,x,y,target_x,target_y*CCCC\n
```

The fields are unsigned decimal numbers with no spaces. `sequence` runs from 0 to 65535, `x` and `target_x` from 0 to 1016, and `y` and `target_y` from 0 to 762.

`CCCC` is a checksum written as four hexadecimal digits. It is a CRC-16/CCITT-FALSE, which means polynomial 0x1021, initial value 0xffff, no bit reflection and no final XOR. The CRC covers the ASCII bytes from `TASK` through the last coordinate. The `@`, the `*`, the checksum itself and the line ending are left out. Lines may end in LF or in CRLF. As a reference point, the CRC of the string `123456789` is 0x29b1.

Here is a complete example for an object at (200,300) with its target at (400,500) and sequence number 1, followed by the reply from the robot.

```text
@TASK,1,1,200,300,400,500*6CF8
ACK,1
```

## Replies

The robot answers `ACK,<sequence>` once it has stored a valid packet, and `NAK` when it rejects one. A packet is rejected, and the stored task is left unchanged, in any of these cases: a field is malformed, the checksum is wrong, a coordinate is out of range, the line is too long, the UART reports an error, or a partial packet is abandoned.

A partial packet times out after 250 ms without a new byte. A fresh `@` always starts over, so the receiver can recover from garbage on the line. The sender should transmit one packet and wait for the reply before sending the next. Sending the same valid packet again simply stores the same task again, so a retry is always safe.

The time between a packet and its ACK still has to be measured on hardware. Passing the parser tests on a laptop does not validate SRS-09.

## Sending over USB

This path needs no Python packages and no Wi-Fi. `tools/send_task.py` opens the serial port of the Nano at 115200 8N1 and asserts DTR, which the debugger on the Nano requires before it forwards anything.

```sh
python3 tools/send_task.py 200 300 400 500 --serial /dev/cu.usbmodemYOURBOARD
python3 tools/send_task.py 200 300 400 500 --serial /dev/cu.usbmodemYOURBOARD --corrupt
```

The second command damages the CRC on purpose and expects a NAK. If you leave out both `--serial` and `--listen`, the script just prints the packet so you can paste it somewhere else. Close any other terminal program before running it, because only one program can hold the port. The script restores the terminal settings when it exits.

The checks for the sender itself run with this command.

```sh
python3 -B -m unittest discover -s test -p test_send_task.py
```

## Sending through the ESP-AT bridge

The bridge uses USART1 on its alternate pins, PC4 for TX and PC5 for RX, at 115200 8N1 with no flow control. Connect PC4 to the UART RX of the ESP-AT module, PC5 to its UART TX, and join the grounds. Note that the AT UART pins of the ESP-AT firmware can differ from the USB console pins of a development board. The logic levels of the module also have to match the I/O voltage the Nano is set to.

The AVR side expects the ESP-AT connection to be in network passthrough mode already. It does not set up Wi-Fi, it does not send AT commands, and it does not handle the `+IPD` and `AT+CIPSEND=<length>` exchanges of normal mode. Set the module up with its own USB adapter before wiring its AT UART to the AVR, and keep the network credentials out of this repository.

For the bench demo over TCP, configure the module so that it enters passthrough mode on boot. Run these commands through its adapter and fill in your own values.

```text
AT+UART_DEF=115200,8,1,0,0
AT+SYSSTORE=1
AT+CWMODE=1
AT+CWJAP="YOUR_SSID","YOUR_PASSWORD"
AT+SAVETRANSLINK=1,"LAPTOP_LAN_IP",3333,"TCP"
```

Then power the module off, disconnect the adapter and wire the AT UART to the AVR. Start the listener on the laptop first and power the module on afterward, so that it connects and enters passthrough mode by itself.

```sh
python3 tools/send_task.py 200 300 400 500 --listen 3333 --timeout 120
```

The script sends one packet, checks the ACK and closes its TCP connection. To repeat the demo, restart the listener and reconnect the module. The web app can instead keep its TCP socket open and send as many packets as it likes. Keep in mind that this demo alone does not prove the wireless delivery requirement and is not a complete app flow.

Espressif documents the single connection limit and how passthrough mode is entered in its [ESP32-C3 TCP/IP AT commands](https://docs.espressif.com/projects/esp-at/en/latest/esp32c3/AT_Command_Set/TCP-IP_AT_Commands.html). The boot configuration is covered in its [basic AT commands](https://docs.espressif.com/projects/esp-at/en/latest/esp32c3/AT_Command_Set/Basic_AT_Commands.html#at-savetranslink-set-whether-to-enter-network-or-bluetooth-le-passthrough-mode-on-power-up).
