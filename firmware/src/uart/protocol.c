#include <uart/protocol.h>
#include <stdint.h>
#include <stddef.h>
#include <robot/path.h>
#include <uart/uart.h>

static PathPoint receivedPath[PATH_CAPACITY];

void receivePath(void){
    // The 16-bit point count is sent least significant byte first.
    uint16_t num_coords = uart_receive();
    num_coords |= (uint16_t)uart_receive() << 8;

    setPath(NULL, 0);
    for (uint16_t i = 0; i < num_coords; i++) {
        uint8_t x = uart_receive();
        uint8_t y = uart_receive();
        uint8_t type = uart_receive();

        if (i < PATH_CAPACITY) {
            receivedPath[i].x = x;
            receivedPath[i].y = y;
            receivedPath[i].coordType = (CoordType)type;
        }
    }

    // Consume oversized messages without making a partial path available.
    if (num_coords <= PATH_CAPACITY) {
        setPath(receivedPath, num_coords);
    }
}
