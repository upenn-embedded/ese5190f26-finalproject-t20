#include <uart/protocol.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <robot/path.h>
#include <uart/uart.h>
#include <stdio.h>

_Static_assert(sizeof(float) == 4, "UART heading requires a 32-bit float");

static PathPoint receivedPath[PATH_CAPACITY];
static const uint8_t routeSync[] = {0xA5, 0x5A, 0xC3, 0x3C};

static void receiveRouteSync(void) {
    uint8_t matched = 0;
    while (matched < sizeof(routeSync)) {
        uint8_t byte = uart_receive();
        if (byte == routeSync[matched]) {
            matched++;
        } else {
            matched = byte == routeSync[0] ? 1 : 0;
        }
    }
}

static float receiveFloat32(void) {
    uint32_t bits = 0;
    for (uint8_t byte = 0; byte < 4; byte++) {
        bits |= (uint32_t)uart_receive() << (8 * byte);
    }
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

void receivePath(void){
    receiveRouteSync();
    uint16_t num_coords = uart_receive();
    num_coords |= (uint16_t)uart_receive() << 8;

    setPath(NULL, 0);
    for (uint16_t i = 0; i < num_coords; i++) {
        float xCm = receiveFloat32();
        float yCm = receiveFloat32();
        float headingRad = receiveFloat32();
        uint8_t type = uart_receive();

        if (i < PATH_CAPACITY) {
            receivedPath[i].xCm = xCm;
            receivedPath[i].yCm = yCm;
            receivedPath[i].headingRad = headingRad;
            receivedPath[i].coordType = (CoordType)type;
        }
    }

    // Consume oversized messages without making a partial path available.
    if (num_coords <= PATH_CAPACITY) {
        setPath(receivedPath, num_coords);
        for (uint16_t i = 0; i < num_coords; i++) {
            printf("%f %f %f %u\n",
                (double)receivedPath[i].xCm,
                (double)receivedPath[i].yCm,
                (double)receivedPath[i].headingRad,
                (unsigned)receivedPath[i].coordType);
        }
    }
}
