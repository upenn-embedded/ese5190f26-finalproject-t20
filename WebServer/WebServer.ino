// DeskDozer Wi-Fi bridge for the SparkFun ESP32-C3 Pro Micro.
// Takes GO_TO routes from the phone app over HTTP and forwards them to the AVR over UART.
// Receives pose telemetry from the AVR and serves it at /pose and /dashboard.
#include <Arduino.h>
#include <WiFi.h>
#include <NetworkClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <esp_wifi.h>
#include <chrono>
#include <cstring>
#include <cmath>
#include <cfloat>
#include <cJSON.h>

// ===== Configuration =====

static_assert(sizeof(float) == 4, "UART coordinates require 32-bit floats");

#define UART_BAUD 115200

const char *ssid = "AirPennNet-Device";
// Set your network password here before flashing. Do not commit it.
const char *password = "YOUR_WIFI_PASSWORD";

WebServer server(80);

const int LED_PIN = LED_BUILTIN;
// Most GO_TO commands in one route. Keep equal to PATH_CAPACITY in firmware/src/robot/path.h,
// MAX_UPLOAD_COMMANDS in app/src/robot/robotUpload.ts and the 500 in the handleCommands() error text.
const int MAX_COMMANDS = 500;

// Event attached to each GO_TO command, sent to the AVR as one byte.
// Keep in sync with eventNames in handleCommands() and firmware/src/uart/PROTOCOL.md.
typedef enum EventType { EVENT_NONE = 0, EVENT_CAPTURE = 1, EVENT_RELEASE = 2 } EventType;

// ===== Pose telemetry from the AVR, served at /pose and /dashboard =====

struct PoseTelemetry {
    float xCm;
    float yCm;
    float headingRad;
    float goalXCm;
    float goalYCm;
    float goalHeadingRad;
    uint16_t sequence;
    uint16_t goalIndex;
    uint8_t operation;
    unsigned long receivedAtMs;
    bool hasGoal;
    bool valid;
};

PoseTelemetry latestPose = {};

// Parses pose packets from Serial1 without blocking.
// Packet: D6 6D 54, version 1 or 2, then 16 or 30 payload bytes ending in an XOR checksum.
// See firmware/src/uart/PROTOCOL.md for the field layout.
void receivePoseTelemetry() {
    static const uint8_t sync[] = {0xD6, 0x6D, 0x54};
    static uint8_t payload[30];
    static uint8_t matched = 0;
    static uint8_t received = 0;
    static uint8_t version = 0;
    static uint8_t payloadLength = 0;

    while (Serial1.available()) {
        const uint8_t byte = static_cast<uint8_t>(Serial1.read());
        if (matched < sizeof(sync)) {
            matched = byte == sync[matched] ? matched + 1 : byte == sync[0] ? 1 : 0;
            continue;
        }
        if (matched == sizeof(sync)) {
            if (byte == 1 || byte == 2) {
                version = byte;
                payloadLength = version == 2 ? 30 : 16;
                received = 0;
                matched++;
            } else {
                matched = byte == sync[0] ? 1 : 0;
            }
            continue;
        }
        payload[received++] = byte;
        if (received < payloadLength)
            continue;
        matched = 0;
        received = 0;

        uint8_t checksum = 0;
        for (uint8_t i = 0; i < payloadLength - 1; i++)
            checksum ^= payload[i];
        if (checksum != payload[payloadLength - 1])
            continue;

        const uint16_t sequence = static_cast<uint16_t>(payload[0]) | static_cast<uint16_t>(payload[1]) << 8;
        auto readFloat = [&](uint8_t offset) {
            uint32_t bits = 0;
            for (uint8_t i = 0; i < 4; i++)
                bits |= static_cast<uint32_t>(payload[offset + i]) << (8 * i);
            float value;
            std::memcpy(&value, &bits, sizeof(value));
            return value;
        };
        const float x = readFloat(2), y = readFloat(6), heading = readFloat(10);
        const uint8_t operation = payload[version == 2 ? 28 : 14];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading) || operation > 2)
            continue;
        uint16_t goalIndex = UINT16_MAX;
        float goalX = 0, goalY = 0, goalHeading = 0;
        // clang-format off
        if (version == 2) {
            goalIndex = static_cast<uint16_t>(payload[14]) | static_cast<uint16_t>(payload[15]) << 8;
            goalX = readFloat(16);
            goalY = readFloat(20);
            goalHeading = readFloat(24);
            if ((goalIndex != UINT16_MAX && goalIndex >= MAX_COMMANDS) ||
                !std::isfinite(goalX) || !std::isfinite(goalY) || !std::isfinite(goalHeading))
                continue;
        }
        latestPose = {x, y, heading, goalX, goalY, goalHeading, sequence, goalIndex,
                      operation, millis(), goalIndex != UINT16_MAX, true};
        // clang-format on
    }
}

// GET /pose returns the latest pose as JSON, or 503 until the first valid packet arrives.
void handlePose() {
    server.sendHeader("Cache-Control", "no-store");
    server.sendHeader("Access-Control-Allow-Origin", "*");
    if (!latestPose.valid) {
        server.send(503, "application/json", "{\"error\":\"No AVR pose received yet\"}");
        return;
    }
    const unsigned long ageMs = millis() - latestPose.receivedAtMs;
    // clang-format off
    char goal[128];
    if (latestPose.hasGoal) {
        snprintf(goal, sizeof(goal), "{\"index\":%u,\"xCm\":%.3f,\"yCm\":%.3f,\"headingRad\":%.5f}",
                 latestPose.goalIndex, latestPose.goalXCm, latestPose.goalYCm, latestPose.goalHeadingRad);
    } else {
        std::strcpy(goal, "null");
    }
    char body[320];
    snprintf(body, sizeof(body),
             "{\"xCm\":%.3f,\"yCm\":%.3f,\"headingRad\":%.5f,\"goal\":%s,\"sequence\":%u,\"operation\":%u,\"ageMs\":%lu,\"stale\":%s}",
             latestPose.xCm, latestPose.yCm, latestPose.headingRad,
             goal, latestPose.sequence, latestPose.operation, ageMs, ageMs > 1000 ? "true" : "false");
    // clang-format on
    server.send(200, "application/json", body);
}

// Defines dashboardHtml, the page sent by handleDashboard().
#include "dashboard_html.h"

void handleDashboard() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", dashboardHtml);
}

// ===== Route commands from the app, forwarded to the AVR =====

// Packet: A5 5A C3 3D, uint16 count, then count commands of float32 x, float32 y, uint8 event.
// All values are little endian.
void writePacketHeader(uint16_t count) {
    const uint8_t sync[] = {0xA5, 0x5A, 0xC3, 0x3D};
    Serial1.write(sync, sizeof(sync));
    Serial1.write(static_cast<uint8_t>(count));
    Serial1.write(static_cast<uint8_t>(count >> 8));
}

void writeFloat32(float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (uint8_t byte = 0; byte < 4; byte++) {
        Serial1.write(static_cast<uint8_t>(bits >> (8 * byte)));
    }
}

// POST /commands with {"commands":[{"xCm":..,"yCm":..,"eventType":0}]}.
// Validates every command before sending anything to the AVR.
void handleCommands() {
    const String body = server.arg("plain");
    cJSON *document = cJSON_ParseWithLength(body.c_str(), body.length());
    const cJSON *commands = document ? cJSON_GetObjectItemCaseSensitive(document, "commands") : nullptr;
    if (!cJSON_IsArray(commands)) {
        cJSON_Delete(document);
        server.send(400, "text/plain", "Expected a JSON object with a commands array.");
        return;
    }

    const int count = cJSON_GetArraySize(commands);
    if (count < 1 || count > MAX_COMMANDS) {
        cJSON_Delete(document);
        server.send(400, "text/plain", "Command count must be between 1 and 500.");
        return;
    }

    for (const cJSON *command = commands->child; command; command = command->next) {
        const cJSON *x = cJSON_GetObjectItemCaseSensitive(command, "xCm");
        const cJSON *y = cJSON_GetObjectItemCaseSensitive(command, "yCm");
        const cJSON *eventType = cJSON_GetObjectItemCaseSensitive(command, "eventType");
        // clang-format off
        if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || !cJSON_IsNumber(eventType) ||
            !std::isfinite(x->valuedouble) || !std::isfinite(y->valuedouble) ||
            std::fabs(x->valuedouble) > FLT_MAX || std::fabs(y->valuedouble) > FLT_MAX ||
            eventType->valuedouble < 0 || eventType->valuedouble > 2 ||
            eventType->valuedouble != static_cast<int>(eventType->valuedouble)) {
            cJSON_Delete(document);
            server.send(400, "text/plain", "Each command needs finite xCm and yCm, and eventType 0, 1, or 2.");
            return;
        }
        // clang-format on
    }

    writePacketHeader(static_cast<uint16_t>(count));
    for (const cJSON *command = commands->child; command; command = command->next) {
        writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(command, "xCm")->valuedouble));
        writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(command, "yCm")->valuedouble));
        Serial1.write(static_cast<uint8_t>(cJSON_GetObjectItemCaseSensitive(command, "eventType")->valueint));
    }
    Serial1.flush();
    server.send(200, "application/json", String("{\"forwarded\":") + count + "}");

    const char *eventNames[] = {"NONE", "CAPTURE", "RELEASE"};
    Serial.printf("Received %d GO_TO commands:\n", count);
    int index = 0;
    for (const cJSON *command = commands->child; command; command = command->next, index++) {
        const double xCm = cJSON_GetObjectItemCaseSensitive(command, "xCm")->valuedouble;
        const double yCm = cJSON_GetObjectItemCaseSensitive(command, "yCm")->valuedouble;
        const int eventType = cJSON_GetObjectItemCaseSensitive(command, "eventType")->valueint;
        Serial.printf("%d: GO_TO x=%.6f cm, y=%.6f cm, event=%s\n", index + 1, xCm, yCm, eventNames[eventType]);
    }
    cJSON_Delete(document);
}

// ===== Basic routes =====

void handleRoot() {
    digitalWrite(LED_PIN, 1);
    server.send(200, "text/plain", "hello from esp32!");
    digitalWrite(LED_PIN, 0);
}

void handleNotFound() {
    digitalWrite(LED_PIN, 1);
    String message = "File Not Found\n\n";
    message += "URI: ";
    message += server.uri();
    message += "\nMethod: ";
    message += (server.method() == HTTP_GET) ? "GET" : "POST";
    message += "\nArguments: ";
    message += server.args();
    message += "\n";
    for (int i = 0; i < server.args(); i++) {
        message += " " + server.argName(i) + ": " + server.arg(i) + "\n";
    }
    server.send(404, "text/plain", message);
    digitalWrite(LED_PIN, 0);
}

// ===== Network diagnostics =====

void readMacAddress() {
    uint8_t baseMac[6];
    esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
    if (ret == ESP_OK) {
        Serial.printf("%02x:%02x:%02x:%02x:%02x:%02x\n", baseMac[0], baseMac[1], baseMac[2], baseMac[3], baseMac[4], baseMac[5]);
    } else {
        Serial.println("Failed to read MAC address");
    }
}

// Prints whether the network hides internet access behind a login page.
// Blocks while the probes run. Each probe uses 5 s timeouts.
void checkForCaptivePortal() {
    Serial.printf("Gateway: %s, DNS: %s\n", WiFi.gatewayIP().toString().c_str(), WiFi.dnsIP().toString().c_str());
    IPAddress resolved;
    if (WiFi.hostByName("connectivitycheck.gstatic.com", resolved)) {
        Serial.printf("Google probe DNS: %s\n", resolved.toString().c_str());
    } else {
        Serial.println("Google probe DNS lookup failed");
    }

    NetworkClient client;
    HTTPClient http;
    const char *headers[] = {"Location"};

    http.setConnectTimeout(5000);
    http.setTimeout(5000);
    http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
    http.collectHeaders(headers, 1);

    if (http.begin(client, "http://connectivitycheck.gstatic.com/generate_204")) {
        int status = http.GET();
        Serial.printf("Connectivity check HTTP status: %d\n", status);
        if (status == 204) {
            Serial.println("Internet access works; no login page intercepted this request.");
        } else if (status >= 300 && status < 400) {
            Serial.printf("Redirected to: %s\n", http.header("Location").c_str());
            Serial.println("A redirect may be a Wi-Fi login page.");
        } else if (status == 200) {
            Serial.println("Unexpected web page returned; a login page is possible.");
        } else if (status < 0) {
            Serial.printf("Connectivity check error: %s\n", http.errorToString(status).c_str());
        }
        http.end();
    } else {
        Serial.println("Connectivity check: could not start HTTP request");
    }

    if (WiFi.hostByName("www.msftconnecttest.com", resolved)) {
        Serial.printf("Microsoft probe DNS: %s\n", resolved.toString().c_str());
    } else {
        Serial.println("Microsoft probe DNS lookup failed");
    }

    NetworkClient secondClient;
    HTTPClient second;
    second.setConnectTimeout(5000);
    second.setTimeout(5000);
    second.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
    second.collectHeaders(headers, 1);
    if (second.begin(secondClient, "http://www.msftconnecttest.com/connecttest.txt")) {
        int secondStatus = second.GET();
        Serial.printf("Microsoft probe HTTP status: %d\n", secondStatus);
        if (secondStatus >= 300 && secondStatus < 400) {
            Serial.printf("Microsoft probe redirect: %s\n", second.header("Location").c_str());
        } else if (secondStatus == 200) {
            String body = second.getString();
            body.trim();
            Serial.printf("Microsoft probe body matches: %s\n", body == "Microsoft Connect Test" ? "yes" : "no (possible login page)");
        } else if (secondStatus < 0) {
            Serial.printf("Microsoft probe error: %s\n", second.errorToString(secondStatus).c_str());
        }
        second.end();
    }

    NetworkClient httpsPort;
    bool httpsPortOpen = httpsPort.connect("www.msftconnecttest.com", 443, 5000);
    Serial.printf("Outbound TCP 443: %s\n", httpsPortOpen ? "connected" : "failed");
    httpsPort.stop();
}

// ===== Arduino entry points =====

void setup(void) {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, 0);
    Serial.begin(115200);
    Serial1.begin(UART_BAUD, SERIAL_8N1, RX, TX);
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);
    Serial.println("");

    // Wait for connection
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println("");
    Serial.print("Connected to ");
    Serial.println(ssid);
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    checkForCaptivePortal();

    if (MDNS.begin("esp32")) {
        Serial.println("MDNS responder started");
    }

    server.on("/", handleRoot);
    server.on("/dashboard", HTTP_GET, handleDashboard);
    server.on("/pose", HTTP_GET, handlePose);
    server.on("/commands", HTTP_POST, handleCommands);

    // Two coordinate targets from the AVR's assumed (30, 32) cm start pose.
    server.on("/pid-test", HTTP_GET, []() {
        writePacketHeader(2);
        writeFloat32(83.0f);
        writeFloat32(35.0f);
        Serial1.write(static_cast<uint8_t>(EVENT_NONE));
        writeFloat32(83.0f);
        writeFloat32(73.0f);
        Serial1.write(static_cast<uint8_t>(EVENT_NONE));
        Serial1.flush();

        Serial.println("GO_TO test targets: (83, 35), (83, 73)");
        server.send(200, "application/json", "{\"forwarded\":2}");
    });

    // Sends a fixed two command packet and prints how long the UART write took.
    server.on("/transmit", []() {
        struct CommandToSend {
            float xCm;
            float yCm;
            EventType eventType;
        };
        const CommandToSend commands[] = {{1.0f, 2.0f, EVENT_NONE}, {3.0f, 4.0f, EVENT_RELEASE}};

        auto start = std::chrono::high_resolution_clock::now();
        uint16_t length = sizeof(commands) / sizeof(commands[0]);
        writePacketHeader(length);

        for (const auto &command : commands) {
            writeFloat32(command.xCm);
            writeFloat32(command.yCm);
            Serial1.write(static_cast<uint8_t>(command.eventType));
        }
        Serial1.flush();

        auto finish = std::chrono::high_resolution_clock::now();
        Serial.print(std::chrono::duration_cast<std::chrono::nanoseconds>(finish - start).count());
        Serial.println("ns");

        server.send(200, "text/plain", "Transmitted data");
    });

    server.onNotFound(handleNotFound);

    server.begin();
    Serial.println("HTTP server started");
    readMacAddress();
}

void loop(void) {
    receivePoseTelemetry();
    static bool delayedCheckDone = false;
    if (!delayedCheckDone && millis() >= 45000) {
        delayedCheckDone = true;
        Serial.println("Running delayed connectivity check...");
        checkForCaptivePortal();
    }
    server.handleClient();
    delay(2);   // allow the cpu to switch to other tasks
}
