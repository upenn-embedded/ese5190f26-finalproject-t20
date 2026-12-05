#line 1 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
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

static_assert(sizeof(float) == 4, "UART coordinates require 32-bit floats");


#define UART_BAUD 115200

const char *ssid = "AirPennNet-Device";
const char *password = "penn1740wifi";

WebServer server(80);

const int led = LED_BUILTIN;
const int maxCommands = 500;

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

#line 44 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void receivePoseTelemetry();
#line 105 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void handlePose();
#line 200 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void handleDashboard();
#line 205 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void writePacketHeader(uint16_t count);
#line 212 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void writeFloat32(float value);
#line 220 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void handleCommands();
#line 274 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void handleRoot();
#line 280 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void handleNotFound();
#line 297 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void readMacAddress();
#line 309 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void checkForCaptivePortal();
#line 387 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void setup(void);
#line 470 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
void loop(void);
#line 44 "/Users/kushal/Projects/deskdozer/ese5190f26-finalproject-t20/WebServer/WebServer.ino"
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
    if (received < payloadLength) continue;
    matched = 0;
    received = 0;

    uint8_t checksum = 0;
    for (uint8_t i = 0; i < payloadLength - 1; i++) checksum ^= payload[i];
    if (checksum != payload[payloadLength - 1]) continue;

    const uint16_t sequence = static_cast<uint16_t>(payload[0]) |
                              static_cast<uint16_t>(payload[1]) << 8;
    auto readFloat = [&](uint8_t offset) {
      uint32_t bits = 0;
      for (uint8_t i = 0; i < 4; i++) bits |= static_cast<uint32_t>(payload[offset + i]) << (8 * i);
      float value;
      std::memcpy(&value, &bits, sizeof(value));
      return value;
    };
    const float x = readFloat(2), y = readFloat(6), heading = readFloat(10);
    const uint8_t operation = payload[version == 2 ? 28 : 14];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading) || operation > 2) continue;
    uint16_t goalIndex = UINT16_MAX;
    float goalX = 0, goalY = 0, goalHeading = 0;
    if (version == 2) {
      goalIndex = static_cast<uint16_t>(payload[14]) | static_cast<uint16_t>(payload[15]) << 8;
      goalX = readFloat(16);
      goalY = readFloat(20);
      goalHeading = readFloat(24);
      if ((goalIndex != UINT16_MAX && goalIndex >= maxCommands) ||
          !std::isfinite(goalX) || !std::isfinite(goalY) || !std::isfinite(goalHeading)) continue;
    }
    latestPose = {x, y, heading, goalX, goalY, goalHeading, sequence, goalIndex,
                  operation, millis(), goalIndex != UINT16_MAX, true};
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
#goalMarker{stroke:#ffce70;stroke-width:1;fill:none}#goalLine{stroke:#ffce70;stroke-width:.5;stroke-dasharray:2 1}
.chart{width:100%;height:220px;display:block;background:#17191d;border:1px solid #33363d;border-radius:12px;margin:8px 0 22px;box-sizing:border-box}
.legend{font-size:13px;color:#aeb0b6}.legend span{margin-right:16px}select{background:#191b20;color:#f4f4f6;border:1px solid #555b66;border-radius:7px;padding:7px}
@media(max-width:500px){.grid{gap:6px}.card{padding:10px}.value{font-size:19px}}
</style></head><body><main><h1>DeskDozer live pose</h1><div class="muted">AVR wheel odometry · board coordinates in cm</div>
<div id="status">Waiting for AVR telemetry</div><div class="grid"><div class="card"><div class="label">X</div><div id="x" class="value">—</div></div>
<div class="card"><div class="label">Y</div><div id="y" class="value">—</div></div><div class="card"><div class="label">Heading</div><div id="heading" class="value">—</div></div></div>
<div class="grid"><div class="card"><div class="label">Active goal</div><div id="goal" class="value">—</div></div>
<div class="card"><div class="label">Distance error</div><div id="distanceError" class="value">—</div></div>
<div class="card"><div class="label">Heading error</div><div id="headingError" class="value">—</div></div></div>
<p id="goalDetail" class="muted">No active goal.</p>
<svg viewBox="-5 -5 130 110" role="img" aria-label="Robot position on the 120 by 100 centimeter board">
<rect x="0" y="0" width="120" height="100" fill="#22262d" stroke="#68707c" stroke-width=".5"/>
<path d="M 0 25 H 120 M 0 50 H 120 M 0 75 H 120 M 30 0 V 100 M 60 0 V 100 M 90 0 V 100" stroke="#414650" stroke-width=".3"/>
<polyline id="trail" points=""/><line id="goalLine" visibility="hidden"/><g id="goalMarker" visibility="hidden"><circle r="3"/><path d="M -5 0 H 5 M 0 -5 V 5"/></g><g id="marker"><circle id="robot" r="2.5"/><line id="nose" x1="0" y1="0" x2="5" y2="0"/></g></svg>
<p class="muted">Origin: top left · X right · Y down · 0° right · positive clockwise. Blue line is this browser session’s trail.</p>
<h2>Goal errors</h2><label for="goalSelect">Command history </label><select id="goalSelect"><option value="">Waiting for a goal</option></select>
<p class="legend"><span style="color:#ffce70">● Distance</span><span style="color:#5cadff">● |X error|</span><span style="color:#ba9bff">● |Y error|</span></p>
<canvas id="positionChart" class="chart" aria-label="Position errors in centimeters over time"></canvas>
<p class="legend"><span style="color:#f18c91">● Heading error to travel direction</span></p>
<canvas id="headingChart" class="chart" aria-label="Absolute heading error in degrees over time"></canvas>
<p id="detail" class="muted">Open this page while the robot is running the PID route.</p></main><script>
const trail=[],goals=[];let lastSequence=null,activeGoal=null,selectedGoal=null;
const byId=id=>document.getElementById(id);
const angleError=rad=>Math.atan2(Math.sin(rad),Math.cos(rad))*180/Math.PI;
function drawChart(id,samples,fields,unit){
const canvas=byId(id),ratio=window.devicePixelRatio||1,w=canvas.clientWidth,h=canvas.clientHeight;
canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);const ctx=canvas.getContext('2d');ctx.scale(ratio,ratio);
const left=48,right=w-12,top=14,bottom=h-28,plotW=right-left,plotH=bottom-top;
ctx.font='12px system-ui';ctx.strokeStyle='#3d424b';ctx.fillStyle='#aeb0b6';ctx.lineWidth=1;
const maxY=Math.max(unit==='cm'?5:10,...samples.flatMap(s=>fields.map(f=>s[f.key])))*1.1;
for(let i=0;i<=4;i++){const y=bottom-plotH*i/4;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();ctx.fillText((maxY*i/4).toFixed(0),4,y+4)}
const duration=samples.length?Math.max(1,(samples[samples.length-1].time-samples[0].time)/1000):1;
ctx.fillText(unit,4,12);ctx.fillText('0',left,bottom+17);ctx.fillText(duration.toFixed(1)+' s',Math.max(left,right-42),bottom+17);
if(samples.length<2){ctx.fillText(samples.length?'Collecting samples…':'No samples yet',left+12,top+25);return}
for(const field of fields){ctx.strokeStyle=field.color;ctx.lineWidth=2;ctx.beginPath();samples.forEach((s,i)=>{const x=left+plotW*((s.time-samples[0].time)/1000)/duration,y=bottom-plotH*s[field.key]/maxY;i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke()}
}
function drawHistory(){const goal=goals[selectedGoal];const samples=goal?goal.samples:[];
drawChart('positionChart',samples,[{key:'distance',color:'#ffce70'},{key:'x',color:'#5cadff'},{key:'y',color:'#ba9bff'}],'cm');
drawChart('headingChart',samples,[{key:'heading',color:'#f18c91'}],'deg')}
byId('goalSelect').addEventListener('change',e=>{selectedGoal=Number(e.target.value);drawHistory()});window.addEventListener('resize',drawHistory);
async function refresh(){try{const response=await fetch('/pose',{cache:'no-store'});if(!response.ok)throw Error('No AVR pose received yet');const p=await response.json();
document.getElementById('x').textContent=p.xCm.toFixed(2)+' cm';document.getElementById('y').textContent=p.yCm.toFixed(2)+' cm';
document.getElementById('heading').textContent=(p.headingRad*180/Math.PI).toFixed(1)+'°';
const status=document.getElementById('status');status.textContent=p.stale?'Telemetry stale':p.operation===1?'Seeking target':p.operation===2?'Pushing':'Waiting';
status.style.background=p.stale?'#50302e':'#1b493b';status.style.color=p.stale?'#ffb0a8':'#9bedcc';
document.getElementById('detail').textContent='Packet '+p.sequence+' · received '+(p.ageMs/1000).toFixed(1)+' s ago';
if(p.goal){const g=p.goal,dx=g.xCm-p.xCm,dy=g.yCm-p.yCm,distance=Math.hypot(dx,dy),heading=Math.abs(angleError(g.headingRad-p.headingRad));
byId('goal').textContent='#'+(g.index+1);byId('distanceError').textContent=distance.toFixed(2)+' cm';byId('headingError').textContent=heading.toFixed(1)+'°';
byId('goalDetail').textContent='Goal #'+(g.index+1)+': ('+g.xCm.toFixed(2)+', '+g.yCm.toFixed(2)+') cm · heading '+(g.headingRad*180/Math.PI).toFixed(1)+'°';
byId('goalMarker').setAttribute('transform','translate('+g.xCm+' '+g.yCm+')');byId('goalMarker').setAttribute('visibility','visible');
byId('goalLine').setAttribute('x1',p.xCm);byId('goalLine').setAttribute('y1',p.yCm);byId('goalLine').setAttribute('x2',g.xCm);byId('goalLine').setAttribute('y2',g.yCm);byId('goalLine').setAttribute('visibility','visible');
if(!activeGoal||activeGoal.index!==g.index||activeGoal.x!==g.xCm||activeGoal.y!==g.yCm){
activeGoal={index:g.index,x:g.xCm,y:g.yCm,heading:g.headingRad,samples:[]};goals.push(activeGoal);selectedGoal=goals.length-1;
const option=document.createElement('option');option.value=selectedGoal;option.textContent='Goal #'+(g.index+1)+' · ('+g.xCm.toFixed(1)+', '+g.yCm.toFixed(1)+')';byId('goalSelect').add(option);byId('goalSelect').value=selectedGoal}
if(lastSequence!==p.sequence&&!p.stale){activeGoal.samples.push({time:Date.now(),x:Math.abs(dx),y:Math.abs(dy),distance,heading});drawHistory()}
}else{activeGoal=null;byId('goal').textContent='—';byId('distanceError').textContent='—';byId('headingError').textContent='—';byId('goalDetail').textContent='No active goal.';byId('goalMarker').setAttribute('visibility','hidden');byId('goalLine').setAttribute('visibility','hidden')}
if(lastSequence!==p.sequence){lastSequence=p.sequence;trail.push(p.xCm+','+p.yCm);if(trail.length>500)trail.shift();document.getElementById('trail').setAttribute('points',trail.join(' '));}
document.getElementById('marker').setAttribute('transform','translate('+p.xCm+' '+p.yCm+') rotate('+(p.headingRad*180/Math.PI)+')');
}catch(e){document.getElementById('status').textContent=e.message;document.getElementById('status').style.background='#50302e';document.getElementById('status').style.color='#ffb0a8';}}
drawHistory();refresh();setInterval(refresh,100);
</script></body></html>
)HTML";

void handleDashboard() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", dashboardHtml);
}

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
  if (count < 1 || count > maxCommands) {
    cJSON_Delete(document);
    server.send(400, "text/plain", "Command count must be between 1 and 500.");
    return;
  }

  for (const cJSON *command = commands->child; command; command = command->next) {
    const cJSON *x = cJSON_GetObjectItemCaseSensitive(command, "xCm");
    const cJSON *y = cJSON_GetObjectItemCaseSensitive(command, "yCm");
    const cJSON *eventType = cJSON_GetObjectItemCaseSensitive(command, "eventType");
    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || !cJSON_IsNumber(eventType) ||
        !std::isfinite(x->valuedouble) || !std::isfinite(y->valuedouble) ||
        std::fabs(x->valuedouble) > FLT_MAX || std::fabs(y->valuedouble) > FLT_MAX ||
        eventType->valuedouble < 0 || eventType->valuedouble > 2 ||
        eventType->valuedouble != static_cast<int>(eventType->valuedouble)) {
      cJSON_Delete(document);
      server.send(400, "text/plain", "Each command needs finite xCm and yCm, and eventType 0, 1, or 2.");
      return;
    }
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
    Serial.printf("%d: GO_TO x=%.6f cm, y=%.6f cm, event=%s\n",
                  index + 1, xCm, yCm, eventNames[eventType]);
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

typedef enum EventType {
  EVENT_NONE = 0,
  EVENT_CAPTURE = 1,
  EVENT_RELEASE = 2
} EventType;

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

  server.on("/transmit", []() {
    struct CommandToSend {
      float xCm;
      float yCm;
      EventType eventType;
    };
    const CommandToSend commands[] = {
      {1.0f, 2.0f, EVENT_NONE},
      {3.0f, 4.0f, EVENT_RELEASE}
    };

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

