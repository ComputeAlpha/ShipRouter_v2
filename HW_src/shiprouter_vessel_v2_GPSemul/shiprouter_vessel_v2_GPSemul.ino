/*
 * ============================================================================
 * ShipRouter v2 — Vessel Firmware with GPS EMULATION (v2.0.1-emul)
 * ============================================================================
 * Identical to shiprouter_vessel_v2 EXCEPT the GPS module is replaced by a
 * synthetic NMEA GPGGA feed. Use this build on the bench when you don't
 * have a sky-view fix (no GPS hardware needed on Serial1 at all).
 *
 * Emulated track (STEERABLE):
 *   Start  : 9.800000°N, 75.500000°E  (Arabian Sea, ~90km west of Kochi)
 *   Motion : dead-reckoned from a course (deg true) + speed (knots).
 *            Defaults to due north @ 21.6 kn until the Pi steers it.
 *   Steer  : the Pi (Jetson) integrates the local planner's advisory yaw
 *            into an absolute course and pushes {"cmd":"nav",...}; this
 *            firmware just dead-reckons along whatever course/speed it is
 *            last told. ALL planner math happens on the Jetson.
 *   Box    : if the synthetic position leaves a generous offshore box it
 *            resets to Start (keeps a runaway demo bounded).
 *   Rate   : synthesized GPGGA + GPRMC, alternating at 5Hz, fix quality 1.
 *            GGA carries position/fix; RMC carries course + speed so the
 *            Jetson's planner sees a real heading (and the loop closes).
 *
 * The emulator feeds characters through the existing processNmeaChar()
 * parser so all downstream logic (fix detection, buffer handling, 5Hz JSON
 * output) is exercised identically to the real build.
 *
 * Board  : Arduino Nano R4 (Renesas RA4M1, 3.3V logic)
 * GPS    : EMULATED — Serial1 (D0/D1) is NOT used (pins free)
 * Fuel   : DFRobot Capacitive Liquid Level Sensor (D8 input, D9 mode)
 *           SW: INPUT_PULLDOWN on D8, FUEL_ACTIVE_HIGH=0 polarity
 * LoRa   : E32-900T30D on SoftwareSerial (D6 TX, D7 RX, 9600 baud)
 * LED    : Onboard RGB (LEDR/LEDG/LEDB, active LOW)
 *
 * Upstream (→ Pi, 5Hz):
 *   {"fuel":1,"nmea":"$GPGGA,..."}
 *
 * Downstream (Pi →, on-demand):
 *   {"cmd":"tx","payload":{...}}      →  extracts payload → LoRa TX
 *   Reply: {"ack":"tx","len":N,"seq":N}
 *   {"cmd":"nav","course":C,"speed":S} →  steer the synthetic GPS
 *   Reply: {"ack":"nav","course":C,"speed":S}
 *
 * LED:
 *   GREEN=fix+fuelOK  YELLOW=nofix+fuelOK  RED=nofix+fuelLOW
 *   PURPLE=fix+fuelLOW  CYAN=loraTX  RED×3=loraError
 * ============================================================================
 */

#include <SoftwareSerial.h>
#include <math.h>

// =============================================================================
// Pins
// =============================================================================
#define FUEL_SENSOR_PIN 8
#define FUEL_MODE_PIN   9
#define FUEL_MODE_VALUE LOW
#define LORA_RX_PIN     7
#define LORA_TX_PIN     6
#define LORA_BAUD       9600
#define LORA_M0_PIN     4
#define LORA_M1_PIN     5
#define LORA_AUX_PIN    3
#define LED_R           LEDR
#define LED_G           LEDG
#define LED_B           LEDB
#define LED_ON          LOW
#define LED_OFF         HIGH

// =============================================================================
// Timing / buffers
// =============================================================================
#define USB_BAUD              115200
#define SERIAL_WAIT_MS        2000
#define OUTPUT_INTERVAL_MS    200     // 5Hz JSON upstream
#define LED_STATUS_MS         50
#define LED_CYAN_MS           25
#define GPS_FIX_TIMEOUT_MS    3000
#define NMEA_BUFFER_SIZE      128
#define CMD_BUFFER_SIZE       256
#define FUEL_SAMPLES          5
#define FUEL_SETTLE_MS        50
#define FUEL_ACTIVE_HIGH      0       // matches this hardware's jumper config

// =============================================================================
// GPS Emulator config
// =============================================================================
#define EMUL_INTERVAL_MS      200       // one NMEA sentence per 200ms (5Hz)
#define EMUL_START_LAT        9.800000  // Arabian Sea, ~90km west of Kochi
#define EMUL_START_LON        75.500000
#define EMUL_DEFAULT_COURSE   0.0       // deg true — due north until steered
#define EMUL_DEFAULT_SPEED_KN 21.6      // knots — ~11 m/s, typical cruise
#define EMUL_METERS_PER_DEG   111320.0  // meters per degree of latitude
// Offshore safety box — if the synthetic position leaves it, reset to Start.
#define EMUL_BOX_LAT_MIN      8.0
#define EMUL_BOX_LAT_MAX      13.0
#define EMUL_BOX_LON_MIN      72.0
#define EMUL_BOX_LON_MAX      77.0
#define EMUL_SATS             9
#define EMUL_HDOP             1.1
#define EMUL_ALT_M            0.5

// =============================================================================
// Objects
// =============================================================================
SoftwareSerial loraSerial(LORA_RX_PIN, LORA_TX_PIN);

// =============================================================================
// State
// =============================================================================
char nmeaBuffer[NMEA_BUFFER_SIZE];
uint8_t nmeaIndex = 0;
bool nmeaReady = false;

char cmdBuffer[CMD_BUFFER_SIZE];
uint16_t cmdIndex = 0;

unsigned long lastOutputTime = 0;
unsigned long lastGpsFixTime = 0;
unsigned long ledOffTime = 0;
unsigned long lastEmulTime = 0;

bool hasGpsFix    = false;
int  fuelStatus   = 1;
bool usbConnected = false;
bool loraReady    = false;
bool loraTxBlink  = false;

uint32_t loraTxCount = 0;

// Emulator running position + steerable motion state
double emulLat       = EMUL_START_LAT;
double emulLon       = EMUL_START_LON;
double emulCourseDeg = EMUL_DEFAULT_COURSE;     // deg true, 0..360
double emulSpeedKn   = EMUL_DEFAULT_SPEED_KN;   // knots
unsigned long lastNavCmdTime = 0;               // millis of last nav command
uint32_t emulSeq = 0;                           // alternates GGA / RMC

// =============================================================================
// LED
// =============================================================================
void rgbOff() {
  digitalWrite(LED_R, LED_OFF);
  digitalWrite(LED_G, LED_OFF);
  digitalWrite(LED_B, LED_OFF);
}

void rgbSet(bool r, bool g, bool b) {
  digitalWrite(LED_R, r ? LED_ON : LED_OFF);
  digitalWrite(LED_G, g ? LED_ON : LED_OFF);
  digitalWrite(LED_B, b ? LED_ON : LED_OFF);
}

void rgbFlash(bool r, bool g, bool b, int ms) {
  rgbSet(r, g, b);
  delay(ms);
  rgbOff();
}

void rgbBlink(bool r, bool g, bool b, int ms) {
  if (loraTxBlink) return;
  rgbSet(r, g, b);
  ledOffTime = millis() + ms;
  if (ledOffTime == 0) ledOffTime = 1;
}

void cyanBlink() {
  rgbSet(false, true, true);
  ledOffTime = millis() + LED_CYAN_MS;
  if (ledOffTime == 0) ledOffTime = 1;
  loraTxBlink = true;
}

// =============================================================================
// Setup
// =============================================================================
void setup() {
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  rgbOff();

  Serial.begin(USB_BAUD);
  unsigned long t0 = millis();
  while (!Serial && (millis() - t0 < SERIAL_WAIT_MS)) delay(10);
  usbConnected = (bool)Serial;

  rgbFlash(1, 0, 0, 150);
  rgbFlash(0, 1, 0, 150);
  rgbFlash(0, 0, 1, 150);

  // Fuel sensor — same as vessel_v2
  pinMode(FUEL_MODE_PIN, OUTPUT);
  digitalWrite(FUEL_MODE_PIN, FUEL_MODE_VALUE);
  pinMode(FUEL_SENSOR_PIN, INPUT);
  delay(FUEL_SETTLE_MS);

  // LoRa — same as vessel_v2
  pinMode(LORA_M0_PIN, OUTPUT);
  pinMode(LORA_M1_PIN, OUTPUT);
  pinMode(LORA_AUX_PIN, INPUT_PULLUP);
  digitalWrite(LORA_M0_PIN, LOW);
  digitalWrite(LORA_M1_PIN, LOW);

  loraSerial.begin(LORA_BAUD);
  delay(500);

  int auxState = digitalRead(LORA_AUX_PIN);
  loraReady = (auxState == HIGH);

  if (usbConnected) {
    Serial.println();
    Serial.println(F("# ShipRouter Vessel Firmware v2.0.2-emul (GPS EMULATED, STEERABLE)"));
    Serial.println(F("# GPS:  SYNTHETIC GPGGA+GPRMC @ 5Hz  (Serial1 unused)"));
    Serial.print  (F("#   Start:  ")); Serial.print(EMUL_START_LAT, 6); Serial.print(F("°N, "));
                                       Serial.print(EMUL_START_LON, 6); Serial.println(F("°E"));
    Serial.print  (F("#   Course: ")); Serial.print(emulCourseDeg, 1);
    Serial.print  (F("° @ "));         Serial.print(emulSpeedKn, 1);
    Serial.println(F(" kn (default — steerable via {\"cmd\":\"nav\"})"));
    Serial.println(F("# Fuel: D8 input, D9 mode, FUEL_ACTIVE_HIGH=0"));
    Serial.println(F("# LoRa: SoftSerial D6(TX)/D7(RX) @ 9600, Ch4 866MHz"));
    Serial.print  (F("#   AUX(D3)="));
    Serial.println(auxState ? "HIGH (idle/ready)" : "LOW (busy/not wired)");
  }

  if (loraReady) {
    rgbFlash(0, 1, 0, 300);
  } else {
    for (int i = 0; i < 3; i++) { rgbFlash(1, 0, 0, 200); delay(100); }
    loraReady = true;
  }

  rgbFlash(0, 1, 1, 300);  // CYAN confirm boot

  if (usbConnected) {
    Serial.println(F("# Upstream:   {\"fuel\":N,\"nmea\":\"...\"}  @ 5Hz"));
    Serial.println(F("# Downstream: {\"cmd\":\"tx\",...} | {\"cmd\":\"nav\",\"course\":C,\"speed\":S}"));
    Serial.println(F("# LED: G=fix+fuel Y=nofix+fuel R=nofix+low P=fix+low C=loraTx"));
    Serial.println(F("# --------------------------------------------------"));
  }

  clearNmeaBuffer();
  cmdIndex = 0;
}

// =============================================================================
// Main Loop
// =============================================================================
void loop() {
  unsigned long now = millis();

  if (ledOffTime != 0 && (int32_t)(now - ledOffTime) >= 0) {
    rgbOff();
    ledOffTime = 0;
    loraTxBlink = false;
  }

  fuelStatus = readFuelDebounced();

  // --- GPS EMULATOR (replaces Serial1 reader) ---
  // Dead-reckon the synthetic position, then emit one sentence. GGA and RMC
  // alternate: GGA carries fix/position, RMC carries course + speed so the
  // Jetson's local planner sees a real heading.
  if (now - lastEmulTime >= EMUL_INTERVAL_MS) {
    lastEmulTime = now;
    updateEmulPosition();
    if (emulSeq++ & 1UL) emitEmulatedRMC();  // feeds processNmeaChar → nmeaReady
    else                 emitEmulatedGGA();
  }

  if (now - lastGpsFixTime > GPS_FIX_TIMEOUT_MS) hasGpsFix = false;

  // --- Commands from Pi ---
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdIndex > 0) {
        cmdBuffer[cmdIndex] = '\0';
        processCommand(cmdBuffer);
        cmdIndex = 0;
      }
    } else if (cmdIndex < CMD_BUFFER_SIZE - 1) {
      cmdBuffer[cmdIndex++] = c;
    }
  }

  // --- 5Hz JSON output ---
  if (nmeaReady && (now - lastOutputTime >= OUTPUT_INTERVAL_MS)) {
    outputJson();
    blinkStatusLED();
    lastOutputTime = now;
    clearNmeaBuffer();
  } else if (nmeaReady) {
    clearNmeaBuffer();
  }
}

// =============================================================================
// GPS Emulator
// =============================================================================
// Dead-reckon the synthetic position one EMUL_INTERVAL_MS step along the
// current course + speed. course = degrees true (0=N, 90=E, clockwise).
void updateEmulPosition() {
  double dt      = EMUL_INTERVAL_MS / 1000.0;          // seconds
  double speedMs = emulSpeedKn * 0.514444;             // knots → m/s
  double dist    = speedMs * dt;                       // meters this step
  double cr      = radians(emulCourseDeg);             // course in radians

  // North component → latitude; East component → longitude.
  double dLat = (dist * cos(cr)) / EMUL_METERS_PER_DEG;
  double dLon = (dist * sin(cr)) /
                (EMUL_METERS_PER_DEG * cos(radians(emulLat)));

  emulLat += dLat;
  emulLon += dLon;

  // Keep a runaway demo bounded — reset to Start if outside the offshore box.
  if (emulLat < EMUL_BOX_LAT_MIN || emulLat > EMUL_BOX_LAT_MAX ||
      emulLon < EMUL_BOX_LON_MIN || emulLon > EMUL_BOX_LON_MAX) {
    emulLat = EMUL_START_LAT;
    emulLon = EMUL_START_LON;
  }
}

// Build a $GPGGA sentence for the current emulLat/emulLon and feed it
// through the same parser the real GPS uses, so every downstream code
// path is exercised identically.
void emitEmulatedGGA() {
  // Synthetic UTC derived from millis(): HHMMSS.SS since power-on
  uint32_t totalMs = millis();
  uint32_t h  = (totalMs / 3600000UL) % 24UL;
  uint32_t mn = (totalMs / 60000UL) % 60UL;
  uint32_t s  = (totalMs / 1000UL) % 60UL;
  uint32_t cs = (totalMs / 10UL) % 100UL;

  double absLat = fabs(emulLat);
  int    latDeg = (int)absLat;
  double latMin = (absLat - latDeg) * 60.0;
  char   ns     = emulLat >= 0 ? 'N' : 'S';

  double absLon = fabs(emulLon);
  int    lonDeg = (int)absLon;
  double lonMin = (absLon - lonDeg) * 60.0;
  char   ew     = emulLon >= 0 ? 'E' : 'W';

  // Sentence body — everything between $ and *CS
  char body[120];
  snprintf(body, sizeof(body),
    "GPGGA,%02lu%02lu%02lu.%02lu,%02d%07.4f,%c,%03d%07.4f,%c,1,%02d,%.1f,%.1f,M,-41.5,M,,",
    (unsigned long)h, (unsigned long)mn, (unsigned long)s, (unsigned long)cs,
    latDeg, latMin, ns,
    lonDeg, lonMin, ew,
    (int)EMUL_SATS, (double)EMUL_HDOP, (double)EMUL_ALT_M);

  // NMEA checksum = XOR of every byte between '$' and '*'
  uint8_t ck = 0;
  for (char* p = body; *p; p++) ck ^= (uint8_t)*p;

  // Assemble full sentence with $ prefix, *CS suffix, terminator
  char full[128];
  snprintf(full, sizeof(full), "$%s*%02X\r\n", body, ck);

  for (char* p = full; *p; p++) {
    processNmeaChar(*p);
    if (nmeaReady) checkGpsFix();
  }
}

// Build a $GPRMC sentence carrying the current course + speed. RMC is what
// makes the loop closeable: GGA has no heading/speed fields, so without RMC
// the Jetson's planner never sees the vessel's actual course and the
// steering feedback has nothing to integrate against.
void emitEmulatedRMC() {
  uint32_t totalMs = millis();
  uint32_t h  = (totalMs / 3600000UL) % 24UL;
  uint32_t mn = (totalMs / 60000UL) % 60UL;
  uint32_t s  = (totalMs / 1000UL) % 60UL;
  uint32_t cs = (totalMs / 10UL) % 100UL;

  double absLat = fabs(emulLat);
  int    latDeg = (int)absLat;
  double latMin = (absLat - latDeg) * 60.0;
  char   ns     = emulLat >= 0 ? 'N' : 'S';

  double absLon = fabs(emulLon);
  int    lonDeg = (int)absLon;
  double lonMin = (absLon - lonDeg) * 60.0;
  char   ew     = emulLon >= 0 ? 'E' : 'W';

  // Fields: time, status=A, lat, N/S, lon, E/W, speed(kn), course(deg),
  // date(ddmmyy — fixed, no RTC), magvar(empty), magvar dir(empty), mode=A.
  char body[120];
  snprintf(body, sizeof(body),
    "GPRMC,%02lu%02lu%02lu.%02lu,A,%02d%07.4f,%c,%03d%07.4f,%c,%.1f,%.1f,010126,,,A",
    (unsigned long)h, (unsigned long)mn, (unsigned long)s, (unsigned long)cs,
    latDeg, latMin, ns,
    lonDeg, lonMin, ew,
    emulSpeedKn, emulCourseDeg);

  uint8_t ck = 0;
  for (char* p = body; *p; p++) ck ^= (uint8_t)*p;

  char full[128];
  snprintf(full, sizeof(full), "$%s*%02X\r\n", body, ck);

  for (char* p = full; *p; p++) {
    processNmeaChar(*p);
    if (nmeaReady) checkGpsFix();
  }
}

// =============================================================================
// NMEA Processing (identical to vessel_v2)
// =============================================================================
void processNmeaChar(char c) {
  if (c == '$') { nmeaIndex = 0; nmeaReady = false; }
  if (nmeaIndex < NMEA_BUFFER_SIZE - 1) {
    if (c != '\r' && c != '\n') {
      nmeaBuffer[nmeaIndex++] = c;
      nmeaBuffer[nmeaIndex] = '\0';
    }
  }
  if (c == '\n') {
    if (nmeaIndex > 6 && nmeaBuffer[0] == '$') nmeaReady = true;
    else clearNmeaBuffer();
  }
}

void checkGpsFix() {
  if (strstr(nmeaBuffer, "GGA") != NULL) {
    int cc = 0;
    for (int i = 0; i < nmeaIndex && cc < 6; i++) {
      if (nmeaBuffer[i] == ',') {
        cc++;
        if (cc == 6 && nmeaBuffer[i+1] >= '1' && nmeaBuffer[i+1] <= '9') {
          hasGpsFix = true; lastGpsFixTime = millis();
        }
      }
    }
  } else if (strstr(nmeaBuffer, "RMC") != NULL) {
    int cc = 0;
    for (int i = 0; i < nmeaIndex && cc < 2; i++) {
      if (nmeaBuffer[i] == ',') {
        cc++;
        if (cc == 2 && nmeaBuffer[i+1] == 'A') {
          hasGpsFix = true; lastGpsFixTime = millis();
        }
      }
    }
  }
}

void clearNmeaBuffer() {
  nmeaIndex = 0; nmeaBuffer[0] = '\0'; nmeaReady = false;
}

// =============================================================================
// Fuel sampling (identical to vessel_v2)
// =============================================================================
int readFuelDebounced() {
  int highs = 0;
  for (int i = 0; i < FUEL_SAMPLES; i++) {
    if (digitalRead(FUEL_SENSOR_PIN) == HIGH) highs++;
    delayMicroseconds(500);
  }
  int rawHigh = (highs > (FUEL_SAMPLES / 2)) ? 1 : 0;
#if FUEL_ACTIVE_HIGH
  return rawHigh;
#else
  return rawHigh ? 0 : 1;
#endif
}

// =============================================================================
// JSON Output (identical to vessel_v2, v1-compatible struct)
// =============================================================================
void outputJson() {
  if (nmeaBuffer[0] != '$') return;
  Serial.print(F("{\"fuel\":"));
  Serial.print(fuelStatus);
  Serial.print(F(",\"nmea\":\""));
  printEscaped(nmeaBuffer);
  Serial.println(F("\"}"));
}

void printEscaped(const char* str) {
  while (*str) {
    char c = *str++;
    if (c == '"') Serial.print(F("\\\""));
    else if (c == '\\') Serial.print(F("\\\\"));
    else Serial.print(c);
  }
}

// =============================================================================
// Pi Command Processing → LoRa TX (identical to vessel_v2)
// =============================================================================
// Steer the synthetic GPS. The Jetson has already done all the planner math
// (yaw-rate → absolute course); this firmware just stores course + speed and
// dead-reckons along them. {"cmd":"nav","course":<deg>,"speed":<kn>}
void processNavCommand(const char* line) {
  const char* cp = strstr(line, "\"course\":");
  const char* sp = strstr(line, "\"speed\":");

  if (cp != NULL) {
    double c = atof(cp + 9);                 // strlen("\"course\":") == 9
    c = fmod(fmod(c, 360.0) + 360.0, 360.0); // normalize to 0..360
    emulCourseDeg = c;
  }
  if (sp != NULL) {
    double v = atof(sp + 8);                 // strlen("\"speed\":") == 8
    if (v >= 0.0 && v < 200.0) emulSpeedKn = v;
  }
  lastNavCmdTime = millis();

  Serial.print(F("{\"ack\":\"nav\",\"course\":"));
  Serial.print(emulCourseDeg, 1);
  Serial.print(F(",\"speed\":"));
  Serial.print(emulSpeedKn, 1);
  Serial.println(F("}"));
}

void processCommand(const char* line) {
  if (line[0] != '{') return;

  // Steering feedback for the synthetic GPS. A real-GPS build has no such
  // handler and simply ignores this verb — keeping the contract compatible.
  if (strstr(line, "\"cmd\":\"nav\"") != NULL) {
    processNavCommand(line);
    return;
  }

  if (strstr(line, "\"cmd\":\"tx\"") == NULL) return;

  if (usbConnected) {
    Serial.print(F("# CMD received: "));
    Serial.println(line);
  }

  const char* payloadKey = strstr(line, "\"payload\":");
  if (payloadKey == NULL) {
    Serial.println(F("{\"ack\":\"tx\",\"err\":\"no payload field\"}"));
    return;
  }

  const char* pStart = strchr(payloadKey + 10, '{');
  if (pStart == NULL) {
    Serial.println(F("{\"ack\":\"tx\",\"err\":\"payload not object\"}"));
    return;
  }

  int depth = 0;
  const char* pEnd = NULL;
  for (const char* p = pStart; *p != '\0'; p++) {
    if (*p == '{') depth++;
    else if (*p == '}') { depth--; if (depth == 0) { pEnd = p; break; } }
  }

  if (pEnd == NULL) {
    Serial.println(F("{\"ack\":\"tx\",\"err\":\"unmatched braces\"}"));
    return;
  }

  int payloadLen = (int)(pEnd - pStart + 1);
  if (payloadLen > 55) {
    Serial.print(F("{\"ack\":\"tx\",\"err\":\"too large\",\"len\":"));
    Serial.print(payloadLen);
    Serial.println(F("}"));
    return;
  }

  char payload[58];
  memcpy(payload, pStart, payloadLen);
  payload[payloadLen] = '\0';

  unsigned long t0 = millis();
  while (digitalRead(LORA_AUX_PIN) == LOW && (millis() - t0 < 500)) delay(5);

  cyanBlink();

  size_t written = loraSerial.print(payload);
  loraSerial.print('\n');
  loraSerial.flush();

  ledOffTime = millis() + LED_CYAN_MS;
  if (ledOffTime == 0) ledOffTime = 1;

  loraTxCount++;

  if (usbConnected) {
    Serial.print(F("# LoRa TX ("));
    Serial.print(payloadLen);
    Serial.print(F("B, seq="));
    Serial.print(loraTxCount);
    Serial.print(F("): "));
    Serial.println(payload);
    (void)written;
  }

  Serial.print(F("{\"ack\":\"tx\",\"len\":"));
  Serial.print(payloadLen);
  Serial.print(F(",\"seq\":"));
  Serial.print(loraTxCount);
  Serial.println(F("}"));
}

// =============================================================================
// Status LED
// =============================================================================
void blinkStatusLED() {
  if (loraTxBlink) return;
  if (ledOffTime > 0) return;

  if (hasGpsFix && fuelStatus == 1)        rgbBlink(0, 1, 0, LED_STATUS_MS);  // GREEN
  else if (!hasGpsFix && fuelStatus == 1)  rgbBlink(1, 1, 0, LED_STATUS_MS);  // YELLOW
  else if (!hasGpsFix && fuelStatus == 0)  rgbBlink(1, 0, 0, LED_STATUS_MS);  // RED
  else if (hasGpsFix && fuelStatus == 0)   rgbBlink(1, 0, 1, LED_STATUS_MS);  // PURPLE
}
