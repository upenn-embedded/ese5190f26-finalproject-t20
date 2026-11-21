# Data received from App

- uint16_t Length, least significant byte first (Defines the number of coordinates you're going to get)
- uint8_t x (X coordinate)
- uint8_t y (Y coordinate)
- uint8_t type (0=PATH, 1=OBJECT, 2=DESTINATION)

Each coordinate is sent as the three bytes `x`, `y`, and `type`. There is no end marker.
The firmware stores up to 500 coordinates and consumes but rejects longer messages.
