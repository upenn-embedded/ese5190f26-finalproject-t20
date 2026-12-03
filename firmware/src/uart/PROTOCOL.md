# Robot route upload

The ESP32-C3 `Serial1` TX pin (TXI/GPIO21) connects to AVR PF5 (USART2 RX),
and AVR PF4 (USART2 TX) connects to ESP32-C3 `Serial1` RX (RXI/GPIO20), with a shared
ground. AVR USART3 on PB0/PB1 is reserved for the Curiosity Nano USB serial
monitor; connecting ESP TX to PB1 can conflict with the debugger's CDC TX.

- Four sync bytes: `A5 5A C3 3C`. The AVR ignores bytes until it sees this marker, so ESP32 boot output cannot be mistaken for a route length.
- `uint16_t length`: number of points, least significant byte first.
- For each point, in order:
  - `float32 xCm`: robot center X coordinate in centimeters, IEEE 754 binary32, least significant byte first.
  - `float32 yCm`: robot center Y coordinate in centimeters, same encoding.
  - `float32 headingRad`: robot heading in radians, same encoding. Zero points right; positive angles turn clockwise in the board's X-right, Y-down coordinates.
  - `uint8_t type`: `0=PATH` for an ordinary robot waypoint, `1=OBJECT` at the robot's capture pose, `2=DESTINATION` at the robot's release pose.

Each point is 13 bytes: four X bytes, four Y bytes, four heading bytes, then `type`. There is no end marker. Points from all object cycles are concatenated in planning order; each cycle contains one capture pose and one release pose.
The firmware stores up to 500 points and consumes but rejects longer messages.

The app sends `POST /waypoints` to the ESP32 with JSON `{"points":[{"xCm":7.5,"yCm":7.5,"headingRad":0,"type":0}]}`. The ESP32 validates the entire request and forwards this binary packet over UART. A successful HTTP response confirms the ESP32 flushed the UART write; it does not confirm that the AVR accepted the route.

The ESP32 `/transmit` endpoint remains a two-point UART diagnostic using this same 13-byte point format. Use `/waypoints` for the planned route.

For a two-point PID motion test, request `GET /pid-test` on the ESP32. It sends
`PATH` waypoints at `(83, 35, 0°)` and `(83, 73, 90°)` in the board frame.
The headings are encoded as `0` and `1.5707963` radians respectively. The AVR
drives right to the first point, turns in place to face down, then drives to
the second point. The HTTP response confirms only that the UART write was
flushed; observe the robot to verify its motion. Reset the AVR before a fresh
test if its estimated pose has changed from `(35, 35)` cm.

## Live pose telemetry

The AVR publishes its encoder odometry pose at about 5 Hz during the 100 Hz PID
loop, when each waypoint starts and ends, when a route is received, and after it
finishes. The version 2 packet on USART2 TX / PF4 is 34 bytes:

- Four sync bytes: `D6 6D 54 02`.
- `uint16_t sequence`, least significant byte first; wraps after 65535.
- Three little-endian IEEE 754 `float32` values: `xCm`, `yCm`, `headingRad`.
- `uint16_t goalIndex`, zero based; `65535` means no active goal.
- Three little-endian IEEE 754 `float32` values: active goal `xCm`, `yCm`, `headingRad`; zero when there is no active goal.
- `uint8_t operation`: `0=WAITING`, `1=SEEKING`, `2=PUSHING`.
- `uint8_t checksum`: XOR of the preceding 29 payload bytes (sequence through operation). Sync bytes are excluded.

The ESP32 also accepts the original 20-byte version 1 pose packet. It validates
the checksum and finite coordinates, then serves the latest sample at `GET /pose`.
The JSON includes `goal` (or `null`), `ageMs`, and a `stale` flag that becomes
true after 1 second without a new packet. Before the first sample, `/pose`
returns HTTP 503. Open `http://<ESP32-IP>/dashboard` to see the live coordinates,
heading, active goal, board position, and a session trail. The dashboard charts
absolute X, Y, Euclidean distance, and wrapped heading errors for each waypoint.
Select an earlier waypoint to review its browser-session history. Heading error
is relative to the waypoint's final heading and may rise while the robot is
driving toward its position. The pose is estimated from wheel encoders and can
drift with slip; it is not an absolute measurement.
