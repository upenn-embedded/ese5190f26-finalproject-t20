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

struct PoseTelemetry {
  float xCm;
  float yCm;
  float headingRad;
  uint16_t sequence;
  uint8_t operation;
  unsigned long receivedAtMs;
  bool valid;
};

PoseTelemetry latestPose = {};

void receivePoseTelemetry() {
  static const uint8_t sync[] = {0xD6, 0x6D, 0x54, 0x01};
  static uint8_t payload[16];
  static uint8_t matched = 0;
  static uint8_t received = 0;

  while (Serial1.available()) {
    const uint8_t byte = static_cast<uint8_t>(Serial1.read());
    if (matched < sizeof(sync)) {
      matched = byte == sync[matched] ? matched + 1 : byte == sync[0] ? 1 : 0;
      continue;
    }
    payload[received++] = byte;
    if (received < sizeof(payload)) continue;
    matched = 0;
    received = 0;

    uint8_t checksum = 0;
    for (uint8_t i = 0; i < sizeof(payload) - 1; i++) checksum ^= payload[i];
    if (checksum != payload[sizeof(payload) - 1]) continue;

    const uint16_t sequence = static_cast<uint16_t>(payload[0]) |
                              static_cast<uint16_t>(payload[1]) << 8;
    uint32_t bits[3] = {};
    for (uint8_t field = 0; field < 3; field++) {
      for (uint8_t i = 0; i < 4; i++) bits[field] |= static_cast<uint32_t>(payload[2 + field * 4 + i]) << (8 * i);
    }
    float pose[3];
    for (uint8_t i = 0; i < 3; i++) std::memcpy(&pose[i], &bits[i], sizeof(float));
    if (!std::isfinite(pose[0]) || !std::isfinite(pose[1]) || !std::isfinite(pose[2]) || payload[14] > 2) continue;
    latestPose = {pose[0], pose[1], pose[2], sequence, payload[14], millis(), true};
  }
}

void handlePose() {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  if (!latestPose.valid) {
    server.send(503, "application/json", "{\"error\":\"No AVR pose received yet\"}");
    return;
  }
  const unsigned long ageMs = millis() - latestPose.receivedAtMs;
  char body[192];
  snprintf(body, sizeof(body),
           "{\"xCm\":%.3f,\"yCm\":%.3f,\"headingRad\":%.5f,\"sequence\":%u,\"operation\":%u,\"ageMs\":%lu,\"stale\":%s}",
           latestPose.xCm, latestPose.yCm, latestPose.headingRad,
           latestPose.sequence, latestPose.operation, ageMs, ageMs > 1000 ? "true" : "false");
  server.send(200, "application/json", body);
}

const char dashboardHtml[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>DeskDozer live pose</title><style>
body{margin:0;background:#0b0c0e;color:#f4f4f6;font:16px system-ui,sans-serif}main{max-width:900px;margin:auto;padding:28px 20px}
h1{margin:0 0 5px;font-size:30px}.muted{color:#aeb0b6}#status{display:inline-block;margin:18px 0;padding:7px 12px;border-radius:20px;background:#423a1a;color:#ffd878}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;margin:8px 0 24px}.card{background:#191b20;border:1px solid #33363d;border-radius:12px;padding:16px}
.label{color:#aeb0b6;font-size:13px}.value{font-size:27px;font-weight:700;margin-top:8px}svg{width:100%;height:auto;background:#17191d;border:1px solid #33363d;border-radius:12px}
#trail{fill:none;stroke:#4a91ff;stroke-width:.7;opacity:.65}#robot{fill:#5cadff;stroke:white;stroke-width:.5}#nose{stroke:white;stroke-width:1.4;stroke-linecap:round}
@media(max-width:500px){.grid{gap:6px}.card{padding:10px}.value{font-size:19px}}
</style></head><body><main><h1>DeskDozer live pose</h1><div class="muted">AVR wheel odometry · board coordinates in cm</div>
<div id="status">Waiting for AVR telemetry</div><div class="grid"><div class="card"><div class="label">X</div><div id="x" class="value">—</div></div>
<div class="card"><div class="label">Y</div><div id="y" class="value">—</div></div><div class="card"><div class="label">Heading</div><div id="heading" class="value">—</div></div></div>
<svg viewBox="-5 -5 130 110" role="img" aria-label="Robot position on the 120 by 100 centimeter board">
<rect x="0" y="0" width="120" height="100" fill="#22262d" stroke="#68707c" stroke-width=".5"/>
<path d="M 0 25 H 120 M 0 50 H 120 M 0 75 H 120 M 30 0 V 100 M 60 0 V 100 M 90 0 V 100" stroke="#414650" stroke-width=".3"/>
<polyline id="trail" points=""/><g id="marker"><circle id="robot" r="2.5"/><line id="nose" x1="0" y1="0" x2="5" y2="0"/></g></svg>
<p class="muted">Origin: top left · X right · Y down · 0° right · positive clockwise. Blue line is this browser session’s trail.</p>
<p id="detail" class="muted">Open this page while the robot is running the PID route.</p></main><script>
const trail=[];let lastSequence=null;
async function refresh(){try{const response=await fetch('/pose',{cache:'no-store'});if(!response.ok)throw Error('No AVR pose received yet');const p=await response.json();
document.getElementById('x').textContent=p.xCm.toFixed(2)+' cm';document.getElementById('y').textContent=p.yCm.toFixed(2)+' cm';
document.getElementById('heading').textContent=(p.headingRad*180/Math.PI).toFixed(1)+'°';
const status=document.getElementById('status');status.textContent=p.stale?'Telemetry stale':p.operation===1?'Seeking waypoint':p.operation===2?'Pushing':'Waiting';
status.style.background=p.stale?'#50302e':'#1b493b';status.style.color=p.stale?'#ffb0a8':'#9bedcc';
document.getElementById('detail').textContent='Packet '+p.sequence+' · received '+(p.ageMs/1000).toFixed(1)+' s ago';
if(lastSequence!==p.sequence){lastSequence=p.sequence;trail.push(p.xCm+','+p.yCm);if(trail.length>500)trail.shift();document.getElementById('trail').setAttribute('points',trail.join(' '));}
document.getElementById('marker').setAttribute('transform','translate('+p.xCm+' '+p.yCm+') rotate('+(p.headingRad*180/Math.PI)+')');
}catch(e){document.getElementById('status').textContent=e.message;document.getElementById('status').style.background='#50302e';document.getElementById('status').style.color='#ffb0a8';}}
refresh();setInterval(refresh,250);
</script></body></html>
)HTML";

void handleDashboard() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", dashboardHtml);
}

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
  server.on("/dashboard", HTTP_GET, handleDashboard);
  server.on("/pose", HTTP_GET, handlePose);
  server.on("/waypoints", HTTP_POST, handleWaypoints);

  // Two straight segments from the AVR's assumed (35, 35) cm start pose.
  server.on("/pid-test", HTTP_GET, []() {
    writePacketHeader(2);
    writeFloat32(83.0f);
    writeFloat32(35.0f);
    writeFloat32(0.0f);
    Serial1.write(static_cast<uint8_t>(PATH));
    writeFloat32(83.0f);
    writeFloat32(73.0f);
    writeFloat32(1.5707963f); // 90 degrees clockwise in the board frame.
    Serial1.write(static_cast<uint8_t>(PATH));
    Serial1.flush();

    Serial.println("PID test waypoints: (83, 35, 0 rad), (83, 73, 1.5707963 rad)");
    server.send(200, "application/json", "{\"forwarded\":2,\"headingsRad\":[0,1.5707963]}");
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
  receivePoseTelemetry();
  static bool delayedCheckDone = false;
  if (!delayedCheckDone && millis() >= 45000) {
    delayedCheckDone = true;
    Serial.println("Running delayed connectivity check...");
    checkForCaptivePortal();
  }
  server.handleClient();
  delay(2);  //allow the cpu to switch to other tasks
}
