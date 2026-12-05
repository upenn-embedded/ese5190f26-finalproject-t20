# Robot GO_TO command upload

The ESP32-C3 `Serial1` TX pin (TXI/GPIO21) connects to AVR PF5 (USART2 RX),
and AVR PF4 (USART2 TX) connects to ESP32-C3 `Serial1` RX (RXI/GPIO20), with a shared
ground. AVR USART3 on PB0/PB1 is reserved for the Curiosity Nano USB serial
monitor; connecting ESP TX to PB1 can conflict with the debugger's CDC TX.

- Four sync bytes: `A5 5A C3 3D`. This differs from the old waypoint packet, so the AVR cannot mistake an old route for commands.
- `uint16_t length`: number of commands, least significant byte first.
- For each `GO_TO` command, in order:
  - `float32 xCm`: robot center X coordinate in centimeters, IEEE 754 binary32, least significant byte first.
  - `float32 yCm`: robot center Y coordinate in centimeters, same encoding.
  - `uint8_t eventType`: `0=NONE`, `1=CAPTURE`, `2=RELEASE`.

Each command is 9 bytes. There is no end marker. Commands from all object cycles are concatenated in planning order. The firmware stores up to 500 commands and consumes but rejects longer or invalid messages.

The app sends `POST /commands` to the ESP32 with JSON `{"commands":[{"xCm":7.5,"yCm":7.5,"eventType":0}]}`. The ESP32 validates the entire request and forwards this binary packet over UART. A successful HTTP response confirms the ESP32 flushed the UART write; it does not confirm that the AVR accepted the route.

In `SEEKING`, the AVR chooses forward or reverse by whichever needs the smaller turn from its estimated heading. A `CAPTURE` target is approached forward; after arrival the AVR enters `PUSHING`. In `PUSHING`, it moves forward only and uses a lower speed cap. `RELEASE` returns it to `SEEKING` after arrival. The controller turns in place to face each target, then drives straight, rechecking the bearing from encoder odometry during travel. The app's held-object planner checks a straight push at the exact target angle and reports no path when that push is blocked.

The ESP32 `/transmit` endpoint remains a two-command UART diagnostic. For a motion test, `GET /pid-test` sends `GO_TO(83, 35)` and `GO_TO(83, 73)` with no events, from the AVR's initial estimated pose `(30, 32)` cm. Reset the AVR before repeating the test if its estimated pose has changed. The HTTP response confirms only that the UART write was flushed; observe the robot to verify its motion.

## Live pose telemetry

The AVR publishes its encoder odometry pose at about 5 Hz during the 100 Hz PID
loop, when each command starts and ends, when a route is received, and after it
finishes. The version 2 packet on USART2 TX / PF4 is 34 bytes:

- Four sync bytes: `D6 6D 54 02`.
- `uint16_t sequence`, least significant byte first; wraps after 65535.
- Three little-endian IEEE 754 `float32` values: `xCm`, `yCm`, `headingRad`.
- `uint16_t goalIndex`, zero based; `65535` means no active goal.
- Three little-endian IEEE 754 `float32` values: active goal `xCm`, `yCm`, and the currently computed travel heading; zero when there is no active goal.
- `uint8_t operation`: `0=WAITING`, `1=SEEKING`, `2=PUSHING`.
- `uint8_t checksum`: XOR of the preceding 29 payload bytes (sequence through operation). Sync bytes are excluded.

The ESP32 also accepts the original 20-byte version 1 pose packet. It validates
the checksum and finite coordinates, then serves the latest sample at `GET /pose`.
The JSON includes `goal` (or `null`), `ageMs`, and a `stale` flag that becomes
true after 1 second without a new packet. Before the first sample, `/pose`
returns HTTP 503. Open `http://<ESP32-IP>/dashboard` to see the live coordinates,
heading, active goal, board position, and a session trail. The dashboard charts
absolute X, Y, Euclidean distance, and wrapped heading errors for each command.
Select an earlier command to review its browser-session history. Heading error
is relative to the current travel direction and may change as odometry corrects the bearing. The pose is estimated from wheel encoders and can
drift with slip; it is not an absolute measurement.
