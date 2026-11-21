#include <Arduino.h>
#include <WiFi.h>
#include <NetworkClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <utility>
#include <chrono>


#define UART_BAUD 115200

const char *ssid = "AirPennNet-Device";
const char *password = "penn1740wifi";

WebServer server(80);

const int led = 13;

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

  server.on("/transmit", []() {
    std::pair<uint8_t, uint8_t> coords[] = {
      {1,2},
      {3,4}
    };

    Serial1.begin(UART_BAUD, SERIAL_8N1, RX1, TX1);
    auto start = std::chrono::high_resolution_clock::now();
    uint16_t length = sizeof(coords) / sizeof(coords[0]);
    Serial1.write(static_cast<uint8_t>(length));
    Serial1.write(static_cast<uint8_t>(length >> 8));

    for(auto coord: coords){
      Serial1.write(coord.first);
      Serial1.write(coord.second);
      Serial1.write(static_cast<uint8_t>(PATH));
    }
    Serial1.flush();

    auto finish = std::chrono::high_resolution_clock::now();
    Serial.print(std::chrono::duration_cast<std::chrono::nanoseconds>(finish-start).count());
    Serial.println("ns");
    Serial1.end();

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
