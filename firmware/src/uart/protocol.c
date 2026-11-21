#include <uart/protocol.h>
#include <stdint.h>
#include <robot/path.h>
#include <uart/uart.h>

void receivePath(void){
    // The 16-bit point count is sent least significant byte first.
    uint16_t num_coords = uart_receive();
    num_coords |= (uint16_t)uart_receive() << 8;

    pathLength = 0;
    for (uint16_t i = 0; i < num_coords; i++) {
        uint8_t x = uart_receive();
        uint8_t y = uart_receive();
        uint8_t type = uart_receive();

        if (i < PATH_CAPACITY) {
            path[i].x = x;
            path[i].y = y;
            path[i].coordType = (CoordType)type;
        }
    }

    // Consume oversized messages without making a partial path available.
    if (num_coords <= PATH_CAPACITY) {
        pathLength = num_coords;
    }
}
