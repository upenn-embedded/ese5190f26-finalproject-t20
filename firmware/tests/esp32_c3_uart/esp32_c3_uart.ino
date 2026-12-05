/* SparkFun ESP32-C3 MINI-1 / Pro Micro link test.
 * USB CDC Serial is the console. TXI/GPIO21 goes to AVR PF5.
 * Enable "USB CDC On Boot" in the Arduino board menu.
 */
#include <Arduino.h>
#include <cstring>

static constexpr int LINK_RX = 20;   // RXI, unused for the one-way protocol
static constexpr int LINK_TX = 21;   // TXI -> AVR PF5
static constexpr uint32_t LINK_BAUD = 115200;

static void writeFloat32(float value) {
    static_assert(sizeof(float) == 4, "Protocol requires float32");
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (uint8_t i = 0; i < 4; ++i)
        Serial1.write(uint8_t(bits >> (8 * i)));
}

// Same packet format as writePacketHeader() and writeFloat32() in WebServer.ino.
static void sendDiagnosticPacket() {
    const uint8_t sync[] = {0xA5, 0x5A, 0xC3, 0x3D};
    Serial1.write(sync, sizeof(sync));
    Serial1.write(uint8_t(2));   // uint16 little endian count
    Serial1.write(uint8_t(0));
    writeFloat32(1.0f);
    writeFloat32(2.0f);
    Serial1.write(uint8_t(0));   // EVENT_NONE
    writeFloat32(3.0f);
    writeFloat32(4.0f);
    Serial1.write(uint8_t(2));   // EVENT_RELEASE
    Serial1.flush();
    Serial.println("Sent 2-command diagnostic packet");
}

void setup() {
    Serial.begin(115200);
    Serial1.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);
    delay(1000);
    Serial.println("ESP32-C3 UART test: type t to transmit");
}

void loop() {
    if (Serial.available() && Serial.read() == 't')
        sendDiagnosticPacket();
}
