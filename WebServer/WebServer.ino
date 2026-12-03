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

static_assert(sizeof(float) == 4, "UART heading requires a 32-bit float");


#define UART_BAUD 115200

const char *ssid = "AirPennNet-Device";
const char *password = "penn1740wifi";

WebServer server(80);

const int led = LED_BUILTIN;
const int maxWaypoints = 500;

void writePacketHeader(uint16_t count) {
  const uint8_t sync[] = {0xA5, 0x5A, 0xC3, 0x3C};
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

void handleWaypoints() {
  const String body = server.arg("plain");
  cJSON *document = cJSON_ParseWithLength(body.c_str(), body.length());
  const cJSON *points = document ? cJSON_GetObjectItemCaseSensitive(document, "points") : nullptr;
  if (!cJSON_IsArray(points)) {
    cJSON_Delete(document);
    server.send(400, "text/plain", "Expected a JSON object with a points array.");
    return;
  }

  const int count = cJSON_GetArraySize(points);
  if (count < 1 || count > maxWaypoints) {
    cJSON_Delete(document);
    server.send(400, "text/plain", "Point count must be between 1 and 500.");
    return;
  }

  for (const cJSON *point = points->child; point; point = point->next) {
    const cJSON *x = cJSON_GetObjectItemCaseSensitive(point, "xCm");
    const cJSON *y = cJSON_GetObjectItemCaseSensitive(point, "yCm");
    const cJSON *heading = cJSON_GetObjectItemCaseSensitive(point, "headingRad");
    const cJSON *type = cJSON_GetObjectItemCaseSensitive(point, "type");
    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || !cJSON_IsNumber(heading) || !cJSON_IsNumber(type) ||
        !std::isfinite(x->valuedouble) || !std::isfinite(y->valuedouble) || !std::isfinite(heading->valuedouble) ||
        std::fabs(x->valuedouble) > FLT_MAX || std::fabs(y->valuedouble) > FLT_MAX || std::fabs(heading->valuedouble) > FLT_MAX ||
        type->valuedouble < 0 || type->valuedouble > 2 || type->valuedouble != static_cast<int>(type->valuedouble)) {
      cJSON_Delete(document);
      server.send(400, "text/plain", "Each point needs finite xCm, yCm, headingRad, and type 0, 1, or 2.");
      return;
    }
  }

  writePacketHeader(static_cast<uint16_t>(count));
  for (const cJSON *point = points->child; point; point = point->next) {
    writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(point, "xCm")->valuedouble));
    writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(point, "yCm")->valuedouble));
    writeFloat32(static_cast<float>(cJSON_GetObjectItemCaseSensitive(point, "headingRad")->valuedouble));
    Serial1.write(static_cast<uint8_t>(cJSON_GetObjectItemCaseSensitive(point, "type")->valueint));
  }
  Serial1.flush();
  server.send(200, "application/json", String("{\"forwarded\":") + count + "}");

  const char *typeNames[] = {"PATH", "OBJECT", "DESTINATION"};
  Serial.printf("Received %d waypoints:\n", count);
  int index = 0;
  for (const cJSON *point = points->child; point; point = point->next, index++) {
    const double xCm = cJSON_GetObjectItemCaseSensitive(point, "xCm")->valuedouble;
    const double yCm = cJSON_GetObjectItemCaseSensitive(point, "yCm")->valuedouble;
    const double headingRad = cJSON_GetObjectItemCaseSensitive(point, "headingRad")->valuedouble;
    const int type = cJSON_GetObjectItemCaseSensitive(point, "type")->valueint;
    Serial.printf("%d: x=%.6f cm, y=%.6f cm, heading=%.6f rad, type=%s\n",
                  index + 1, xCm, yCm, headingRad, typeNames[type]);
  }
  cJSON_Delete(document);
}

void handleRoot() {
  digitalWrite(led, 1);
  server.send(200, "text/plain", "hello from esp32!");
  digitalWrite(led, 0);
}

void handleNotFound() {
  digitalWrite(led, 1);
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
  digitalWrite(led, 0);
}

void readMacAddress(){
  uint8_t baseMac[6];
  esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
  if (ret == ESP_OK) {
    Serial.printf("%02x:%02x:%02x:%02x:%02x:%02x\n",
                  baseMac[0], baseMac[1], baseMac[2],
                  baseMac[3], baseMac[4], baseMac[5]);
  } else {
    Serial.println("Failed to read MAC address");
  }
}

void checkForCaptivePortal() {
  Serial.printf("Gateway: %s, DNS: %s\n",
                WiFi.gatewayIP().toString().c_str(),
                WiFi.dnsIP().toString().c_str());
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
      Serial.printf("Microsoft probe body matches: %s\n",
                    body == "Microsoft Connect Test" ? "yes" : "no (possible login page)");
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

typedef enum CoordType{
  PATH = 0,
  OBJECT = 1,
  DESTINATION = 2
} CoordType;

void setup(void) {
  pinMode(led, OUTPUT);
  digitalWrite(led, 0);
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
  server.on("/waypoints", HTTP_POST, handleWaypoints);

  // One-point motion test from the AVR's assumed (35, 35) cm start pose.
  server.on("/pid-test", HTTP_GET, []() {
    writePacketHeader(1);
    writeFloat32(70.0f);
    writeFloat32(70.0f);
    writeFloat32(0.7853982f); // 45 degrees toward (70, 70).
    Serial1.write(static_cast<uint8_t>(PATH));
    Serial1.flush();

    Serial.println("PID test waypoint: x=70 cm, y=70 cm, heading=0.7853982 rad, type=PATH");
    server.send(200, "application/json", "{\"forwarded\":1}");
  });

  server.on("/transmit", []() {
    struct PointToSend {
      float xCm;
      float yCm;
      float headingRad;
      CoordType type;
    };
    const PointToSend coords[] = {
      {1.0f, 2.0f, 0.0f, PATH},
      {3.0f, 4.0f, 1.5707963f, DESTINATION}
    };

    auto start = std::chrono::high_resolution_clock::now();
    uint16_t length = sizeof(coords) / sizeof(coords[0]);
    writePacketHeader(length);

    for (const auto &coord : coords) {
      writeFloat32(coord.xCm);
      writeFloat32(coord.yCm);
      writeFloat32(coord.headingRad);
      Serial1.write(static_cast<uint8_t>(coord.type));
    }
    Serial1.flush();

    auto finish = std::chrono::high_resolution_clock::now();
    Serial.print(std::chrono::duration_cast<std::chrono::nanoseconds>(finish-start).count());
    Serial.println("ns");

    server.send(200, "text/plain", "Transmitted data");
  });

  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("HTTP server started");
  readMacAddress();
}



void loop(void) {
  static bool delayedCheckDone = false;
  if (!delayedCheckDone && millis() >= 45000) {
    delayedCheckDone = true;
    Serial.println("Running delayed connectivity check...");
    checkForCaptivePortal();
  }
  server.handleClient();
  delay(2);  //allow the cpu to switch to other tasks
}
