# Robot route upload

The ESP32 `Serial1` TX pin connects to AVR PF5 (USART2 RX), with a shared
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

For a single-point PID motion test, request `GET /pid-test` on the ESP32. It sends one `PATH` waypoint at `(70, 70)` cm with a 0.7853982 rad heading, based on the AVR's assumed `(35, 35)` cm start pose. The HTTP response confirms only that the UART write was flushed; observe the robot to verify its motion.
