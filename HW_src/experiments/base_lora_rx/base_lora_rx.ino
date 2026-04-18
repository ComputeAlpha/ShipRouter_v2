/*
 * ============================================================================
 * ShipRouter v2 — Base Station LoRa RX + Web Dashboard (v2.2)
 * ============================================================================
 * Board  : Arduino Nano ESP32 (ESP32-S3)
 * Radio  : E32-900T30D — Transparent, 0x00/0x01, Chan 0x04 (866MHz)
 * Library: EByte LoRa E32 v1.5.13
 *
 * Payload Format (from vessel, every 10s):
 *   {"i":1,"a":10.123,"o":75.123,"s":10,"h":123,"f":1}
 *
 *   i  = vessel ID (uint16)
 *   a  = latitude  (float, 3 decimals)
 *   o  = longitude (float, 3 decimals)
 *   s  = speed knots (uint8, 0–99)
 *   h  = heading degrees (uint16, 0–359)
 *   f  = status flags bitfield (uint8, 0–15)
 *         bit 0 (0x01) = GPS fix valid
 *         bit 1 (0x02) = Fuel low
 *         bit 2 (0x04) = Fuel emergency
 *         bit 3 (0x08) = Obstacle alarm
 *
 * Wiring: D7→M0  D8→M1  D2→AUX  D1→E32 RXD  D0→E32 TXD
 *         VBUS→VCC  GND→GND
 *
 * WiFi STA: connects to "ShipAI" / "ship123456"
 * Dashboard: http://<assigned-ip>
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include "LoRa_E32.h"

// --- Pins ---
#define E32_AUX   D2
#define E32_M0    D7
#define E32_M1    D8
#define E32_TX    D0
#define E32_RX    D1
#define RGB_R     14
#define RGB_G     15
#define RGB_B     16

// --- LoRa ---
#define MY_ADDH  0x00
#define MY_ADDL  0x01
#define MY_CHAN   0x04

// --- WiFi STA ---
const char* WIFI_SSID = "ShipAI";
const char* WIFI_PASS = "ship123456";
#define WIFI_TIMEOUT_MS  15000
#define WIFI_RETRY_MS    30000

// --- LED ---
#define LED_BLINK_MS  120
unsigned long ledOff = 0;

// --- LoRa Object ---
LoRa_E32 lora(E32_TX, E32_RX, &Serial1, E32_AUX, E32_M0, E32_M1, UART_BPS_RATE_9600);
WebServer server(80);

// =============================================================================
// Vessel Data Store
// =============================================================================
struct VesselData {
  String raw;             // Raw JSON as received
  uint16_t vesselId;      // i
  float    lat;           // a
  float    lon;           // o
  uint8_t  speed;         // s (knots)
  uint16_t heading;       // h (degrees)
  uint8_t  flags;         // f (bitfield)
  unsigned long rxTime;   // millis() when received
  uint32_t count;         // Total packets received
} latest;

bool loraOK = false;
unsigned long lastWifiCheck = 0;

// =============================================================================
// Dashboard HTML (PROGMEM)
// =============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ShipRouter Base</title>
<style>
@import url('https://fonts.googleapis.com/css2?family=DM+Mono:wght@400;500&family=Outfit:wght@400;600;700&display=swap');
*{margin:0;padding:0;box-sizing:border-box}
:root{
  --bg:#060a12;--card:#0d1321;--card2:#111a2e;--border:#1a2744;
  --fg:#d4ddf0;--dim:#5a6a88;--accent:#00e4a0;--warn:#ff4d6a;
  --amber:#ffb020;--blue:#4da6ff;--purple:#a78bfa;
  --mono:'DM Mono',monospace;--sans:'Outfit',system-ui,sans-serif;
}
body{font-family:var(--sans);background:var(--bg);color:var(--fg);
  min-height:100vh;padding:0;overflow-x:hidden}
.wrap{max-width:480px;margin:0 auto;padding:16px}

header{text-align:center;padding:20px 0 14px;position:relative}
header h1{font-size:1.15em;font-weight:700;color:var(--accent);letter-spacing:.08em;text-transform:uppercase}
header .sub{font-size:.72em;color:var(--dim);margin-top:4px;letter-spacing:.12em}

.link{display:flex;align-items:center;justify-content:center;gap:7px;margin:14px 0 18px;font-size:.78em}
.pulse{width:8px;height:8px;border-radius:50%;flex-shrink:0}
.pulse-g{background:var(--accent);box-shadow:0 0 8px var(--accent)}
.pulse-r{background:var(--warn);box-shadow:0 0 8px var(--warn)}
.pulse-y{background:var(--amber);box-shadow:0 0 6px var(--amber)}
.pulse-x{background:#253050}

.vessel-id{text-align:center;font-family:var(--mono);font-size:1.5em;font-weight:500;
  color:var(--blue);padding:10px 0 16px;letter-spacing:.1em}

.row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:10px}
.c{background:var(--card);border:1px solid var(--border);border-radius:10px;padding:12px 14px}
.c .lbl{font-size:.62em;text-transform:uppercase;letter-spacing:1.4px;color:var(--dim);margin-bottom:5px}
.c .val{font-size:1.2em;font-weight:600;font-family:var(--mono)}

.coord{color:var(--amber);font-size:1.05em}
.speed{color:var(--blue)}
.heading{color:var(--purple)}

.flags{background:var(--card);border:1px solid var(--border);border-radius:10px;
  padding:14px;margin-bottom:10px}
.flags .lbl{font-size:.62em;text-transform:uppercase;letter-spacing:1.4px;color:var(--dim);margin-bottom:10px}
.flag-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.flag{display:flex;align-items:center;gap:8px;font-size:.82em;padding:6px 10px;
  border-radius:6px;background:var(--card2);border:1px solid var(--border)}
.flag .ind{width:8px;height:8px;border-radius:50%;flex-shrink:0}
.flag.on .ind{box-shadow:0 0 6px currentColor}
.f-gps.on{color:var(--accent);border-color:#0a3a28}.f-gps.on .ind{background:var(--accent)}
.f-gps.off{color:var(--dim)}.f-gps.off .ind{background:#253050}
.f-low.on{color:var(--amber);border-color:#3a2a08}.f-low.on .ind{background:var(--amber)}
.f-low.off{color:var(--dim)}.f-low.off .ind{background:#253050}
.f-emg.on{color:var(--warn);border-color:#3a1020;animation:pf .8s infinite}.f-emg.on .ind{background:var(--warn)}
.f-emg.off{color:var(--dim)}.f-emg.off .ind{background:#253050}
.f-obs.on{color:var(--purple);border-color:#2a1848}.f-obs.on .ind{background:var(--purple)}
.f-obs.off{color:var(--dim)}.f-obs.off .ind{background:#253050}
@keyframes pf{0%,100%{opacity:1}50%{opacity:.5}}

.compass{position:relative;width:100px;height:100px;margin:0 auto}
.compass svg{width:100%;height:100%}
.compass .ring{fill:none;stroke:var(--border);stroke-width:2}
.compass .tick{stroke:var(--dim);stroke-width:1}
.compass .needle{fill:var(--purple);transition:transform .6s ease}
.compass .ctr{fill:var(--card);stroke:var(--border);stroke-width:1}
.compass .dir{fill:var(--dim);font-size:9px;font-family:var(--mono);text-anchor:middle}

.raw{background:var(--card);border:1px solid var(--border);border-radius:10px;padding:14px;margin-bottom:10px}
.raw .lbl{font-size:.62em;text-transform:uppercase;letter-spacing:1.4px;color:var(--dim);margin-bottom:6px}
.raw pre{font-family:var(--mono);font-size:.72em;color:#6880a8;word-break:break-all;
  white-space:pre-wrap;line-height:1.6;background:var(--bg);padding:8px;border-radius:6px}

.foot{text-align:center;font-size:.65em;color:#1e2e50;padding:10px 0 20px}
</style>
</head>
<body>
<div class="wrap">
<header>
  <h1>&#9875; ShipRouter</h1>
  <div class="sub">base station</div>
</header>

<div class="link">
  <span class="pulse pulse-x" id="lDot"></span>
  <span id="lTxt" style="color:var(--dim)">Waiting for vessel beacon&hellip;</span>
</div>

<div class="vessel-id" id="vId">&mdash;</div>

<div class="row">
  <div class="c"><div class="lbl">Latitude</div><div class="val coord" id="vLat">&mdash;</div></div>
  <div class="c"><div class="lbl">Longitude</div><div class="val coord" id="vLon">&mdash;</div></div>
</div>

<div class="row">
  <div class="c">
    <div class="lbl">Speed</div>
    <div class="val speed"><span id="vSpd">&mdash;</span> <span style="font-size:.55em;font-weight:400;color:var(--dim)">kn</span></div>
  </div>
  <div class="c" style="display:flex;flex-direction:column;align-items:center">
    <div class="lbl" style="align-self:flex-start">Heading</div>
    <div class="compass">
      <svg viewBox="0 0 100 100">
        <circle class="ring" cx="50" cy="50" r="44"/>
        <line class="tick" x1="50" y1="8" x2="50" y2="14"/>
        <line class="tick" x1="50" y1="86" x2="50" y2="92"/>
        <line class="tick" x1="8" y1="50" x2="14" y2="50"/>
        <line class="tick" x1="86" y1="50" x2="92" y2="50"/>
        <text class="dir" x="50" y="22">N</text>
        <text class="dir" x="50" y="84">S</text>
        <text class="dir" x="18" y="54">W</text>
        <text class="dir" x="82" y="54">E</text>
        <g id="needle" style="transform-origin:50px 50px;transform:rotate(0deg)">
          <polygon class="needle" points="50,16 46,50 54,50"/>
          <polygon points="50,84 46,50 54,50" fill="#253050"/>
        </g>
        <circle class="ctr" cx="50" cy="50" r="5"/>
      </svg>
    </div>
    <div class="val heading" style="font-size:.9em;margin-top:4px"><span id="vHdg">&mdash;</span>&deg;</div>
  </div>
</div>

<div class="flags">
  <div class="lbl">Status flags</div>
  <div class="flag-grid">
    <div class="flag f-gps off" id="fGps"><span class="ind"></span>GPS fix</div>
    <div class="flag f-low off" id="fLow"><span class="ind"></span>Fuel low</div>
    <div class="flag f-emg off" id="fEmg"><span class="ind"></span>Fuel emergency</div>
    <div class="flag f-obs off" id="fObs"><span class="ind"></span>Obstacle alarm</div>
  </div>
</div>

<div class="row">
  <div class="c"><div class="lbl">Packets RX</div><div class="val" id="vCnt" style="color:var(--fg)">0</div></div>
  <div class="c"><div class="lbl">Last seen</div><div class="val" id="vAgo" style="color:var(--fg);font-size:.9em">&mdash;</div></div>
</div>

<div class="raw"><div class="lbl">Last raw beacon</div><pre id="vRaw">&mdash;</pre></div>
<div class="foot" id="vFoot">ShipRouter base v2.2</div>
</div>

<script>
function setFlag(id,cls,on){
  const el=document.getElementById(id);
  el.className='flag '+cls+(on?' on':' off');
}
function poll(){
  fetch('/api/status').then(r=>r.json()).then(d=>{
    if(!d.count) return;
    const dot=document.getElementById('lDot'),txt=document.getElementById('lTxt');

    document.getElementById('vId').textContent='Vessel #'+d.id;
    document.getElementById('vLat').textContent=(d.flags&1)?d.lat.toFixed(3):'--';
    document.getElementById('vLon').textContent=(d.flags&1)?d.lon.toFixed(3):'--';
    document.getElementById('vSpd').textContent=d.speed;
    document.getElementById('vHdg').textContent=d.heading;
    document.getElementById('vCnt').textContent=d.count;
    document.getElementById('vAgo').textContent=d.ago+'s';
    document.getElementById('vRaw').textContent=d.raw;

    document.getElementById('needle').style.transform='rotate('+d.heading+'deg)';

    setFlag('fGps','f-gps',d.flags&1);
    setFlag('fLow','f-low',d.flags&2);
    setFlag('fEmg','f-emg',d.flags&4);
    setFlag('fObs','f-obs',d.flags&8);

    if(d.ago<15){dot.className='pulse pulse-g';txt.textContent='Link active';txt.style.color='var(--accent)'}
    else if(d.ago<45){dot.className='pulse pulse-y';txt.textContent='Stale ('+d.ago+'s)';txt.style.color='var(--amber)'}
    else{dot.className='pulse pulse-r';txt.textContent='Lost ('+d.ago+'s)';txt.style.color='var(--warn)'}
  }).catch(()=>{
    document.getElementById('lDot').className='pulse pulse-r';
    document.getElementById('lTxt').textContent='Fetch error';
  });
}
setInterval(poll,2000);poll();
</script>
</body></html>
)rawliteral";

// =============================================================================
// RGB LED (active LOW)
// =============================================================================
void rgbOff(){ digitalWrite(RGB_R,HIGH);digitalWrite(RGB_G,HIGH);digitalWrite(RGB_B,HIGH); }
void rgbSet(bool r,bool g,bool b){ digitalWrite(RGB_R,r?LOW:HIGH);digitalWrite(RGB_G,g?LOW:HIGH);digitalWrite(RGB_B,b?LOW:HIGH); }
void rgbBlink(bool r,bool g,bool b){ rgbSet(r,g,b);ledOff=millis()+LED_BLINK_MS; }
void rgbFlash(bool r,bool g,bool b,int ms){ rgbSet(r,g,b);delay(ms);rgbOff(); }

// =============================================================================
// JSON Extractors (hand-rolled, no ArduinoJson)
// =============================================================================
int jInt(const String& j, const char* k) {
  String s = String("\"") + k + "\":";
  int a = j.indexOf(s);
  if (a < 0) return -1;
  a += s.length();
  String n = "";
  while (a < (int)j.length()) {
    char c = j[a];
    if (c == '-' || (c >= '0' && c <= '9')) { n += c; a++; }
    else break;
  }
  return n.length() ? n.toInt() : -1;
}

float jFlt(const String& j, const char* k) {
  String s = String("\"") + k + "\":";
  int a = j.indexOf(s);
  if (a < 0) return 0.0;
  a += s.length();
  String n = "";
  while (a < (int)j.length()) {
    char c = j[a];
    if (c == '-' || c == '.' || (c >= '0' && c <= '9')) { n += c; a++; }
    else break;
  }
  return n.length() ? n.toFloat() : 0.0;
}

// =============================================================================
// WiFi STA
// =============================================================================
bool connectWifi() {
  Serial.print(F("WiFi: connecting to "));
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  rgbSet(true, true, false);  // YELLOW during connect
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0 < WIFI_TIMEOUT_MS)) {
    delay(500); Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    rgbFlash(false, true, false, 500);
    Serial.print(F("Connected! IP: ")); Serial.println(WiFi.localIP());
    Serial.print(F("Dashboard: http://")); Serial.println(WiFi.localIP());
    return true;
  }
  rgbFlash(true, false, false, 500);
  Serial.println(F("WiFi connection failed"));
  return false;
}

// =============================================================================
// Setup
// =============================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  pinMode(RGB_R, OUTPUT); pinMode(RGB_G, OUTPUT); pinMode(RGB_B, OUTPUT);
  rgbOff();

  Serial.println(F("\n=== ShipRouter Base RX v2.2 ==="));
  Serial.println(F("Payload: {i,a,o,s,h,f} with flag bitfield"));

  // LoRa
  lora.begin();
  delay(1000);

  ResponseStructContainer c = lora.getConfiguration();
  Configuration cfg = *(Configuration*)c.data;
  if (c.status.code != 1) {
    c.close(); delay(500);
    c = lora.getConfiguration();
    cfg = *(Configuration*)c.data;
  }

  cfg.ADDH = MY_ADDH; cfg.ADDL = MY_ADDL; cfg.CHAN = MY_CHAN;
  cfg.SPED.uartBaudRate = UART_BPS_9600;
  cfg.SPED.uartParity   = MODE_00_8N1;
  cfg.SPED.airDataRate   = AIR_DATA_RATE_010_24;
  cfg.OPTION.fixedTransmission  = FT_TRANSPARENT_TRANSMISSION;
  cfg.OPTION.transmissionPower  = POWER_20;
  cfg.OPTION.ioDriveMode        = IO_D_MODE_PUSH_PULLS_PULL_UPS;
  cfg.OPTION.wirelessWakeupTime = WAKE_UP_250;
  cfg.OPTION.fec                = FEC_1_ON;

  ResponseStatus rs = lora.setConfiguration(cfg, WRITE_CFG_PWR_DWN_SAVE);
  Serial.print(F("Config: ")); Serial.println(rs.getResponseDescription());
  c.close();
  delay(200);

  // Verify
  c = lora.getConfiguration();
  cfg = *(Configuration*)c.data;
  loraOK = (cfg.ADDH == MY_ADDH && cfg.ADDL == MY_ADDL && cfg.CHAN == MY_CHAN);
  Serial.print(F("ADDR=0x")); Serial.print(cfg.ADDH, HEX);
  Serial.print(F("/0x")); Serial.println(cfg.ADDL, HEX);
  Serial.print(F("CHAN=0x")); Serial.print(cfg.CHAN, HEX);
  Serial.print(F(" (")); Serial.print(862 + cfg.CHAN); Serial.println(F("MHz)"));
  Serial.println(loraOK ? F("OK") : F("*** MISMATCH ***"));
  c.close();
  loraOK ? rgbFlash(0, 1, 0, 500) : rgbSet(1, 0, 0);

  // WiFi
  connectWifi();

  // Web server
  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/api/status", handleApi);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.println(F("Web server on port 80"));

  // Init store
  latest.count = 0; latest.vesselId = 0; latest.lat = 0; latest.lon = 0;
  latest.speed = 0; latest.heading = 0; latest.flags = 0; latest.rxTime = 0;

  // Flush stale bytes
  while (Serial1.available()) Serial1.read();
  Serial.println(F("Listening for vessel beacons...\n---"));
}

// =============================================================================
// Main Loop
// =============================================================================
void loop() {
  server.handleClient();

  if (ledOff && millis() >= ledOff) { rgbOff(); ledOff = 0; }

  // WiFi reconnect
  if (WiFi.status() != WL_CONNECTED && (millis() - lastWifiCheck > WIFI_RETRY_MS)) {
    lastWifiCheck = millis();
    connectWifi();
  }

  // LoRa RX (transparent mode, direct Serial1 read)
  if (Serial1.available() > 0) {
    delay(120);  // Wait for full packet at 9600 baud (~55B ≈ 58ms)

    char buf[128];
    int len = 0;
    while (Serial1.available() && len < (int)sizeof(buf) - 1)
      buf[len++] = Serial1.read();
    buf[len] = '\0';

    // Find JSON boundaries
    int js = -1, je = -1;
    for (int i = 0; i < len; i++) if (buf[i] == '{') { js = i; break; }
    for (int i = len - 1; i >= 0; i--) if (buf[i] == '}') { je = i; break; }

    if (js >= 0 && je > js) {
      String msg = String(buf + js).substring(0, je - js + 1);
      latest.raw     = msg;
      latest.rxTime  = millis();
      latest.count++;

      // Decode fields: i, a, o, s, h, f
      latest.vesselId = (uint16_t)jInt(msg, "i");
      latest.lat      = jFlt(msg, "a");
      latest.lon      = jFlt(msg, "o");
      latest.speed    = (uint8_t)jInt(msg, "s");
      latest.heading  = (uint16_t)jInt(msg, "h");
      latest.flags    = (uint8_t)jInt(msg, "f");

      // Decode flags for logging
      bool gpsFix   = latest.flags & 0x01;
      bool fuelLow  = latest.flags & 0x02;
      bool fuelEmg  = latest.flags & 0x04;
      bool obstacle = latest.flags & 0x08;

      // CYAN blink = packet received
      rgbBlink(false, true, true);

      // Serial log
      Serial.print(F("[RX#")); Serial.print(latest.count);
      Serial.print(F("] V")); Serial.print(latest.vesselId);
      Serial.print(F(" pos=")); Serial.print(latest.lat, 3);
      Serial.print(F(",")); Serial.print(latest.lon, 3);
      Serial.print(F(" spd=")); Serial.print(latest.speed);
      Serial.print(F("kn hdg=")); Serial.print(latest.heading);
      Serial.print(F("° flags=0x")); Serial.print(latest.flags, HEX);
      Serial.print(F(" ["));
      if (gpsFix) Serial.print(F("GPS "));
      if (fuelLow) Serial.print(F("FUEL_LOW "));
      if (fuelEmg) Serial.print(F("FUEL_EMG "));
      if (obstacle) Serial.print(F("OBSTACLE "));
      Serial.println(F("]"));

    } else if (len > 0) {
      Serial.print(F("[RX] no JSON in ")); Serial.print(len); Serial.print(F("B: "));
      for (int i = 0; i < len && i < 20; i++) {
        if ((uint8_t)buf[i] < 0x10) Serial.print('0');
        Serial.print((uint8_t)buf[i], HEX); Serial.print(' ');
      }
      Serial.println();
    }
  }
}

// =============================================================================
// API Endpoint
// =============================================================================
void handleApi() {
  unsigned long ago = latest.count > 0 ? (millis() - latest.rxTime) / 1000 : 0;

  // Escape inner quotes in raw JSON for nesting
  String esc = latest.raw;
  esc.replace("\"", "\\\"");

  char j[400];
  snprintf(j, sizeof(j),
    "{\"id\":%u,\"lat\":%.3f,\"lon\":%.3f,\"speed\":%u,\"heading\":%u,"
    "\"flags\":%u,\"count\":%lu,\"ago\":%lu,\"raw\":\"%s\"}",
    latest.vesselId,
    latest.lat,
    latest.lon,
    latest.speed,
    latest.heading,
    latest.flags,
    (unsigned long)latest.count,
    ago,
    esc.c_str());

  server.send(200, "application/json", j);
}
