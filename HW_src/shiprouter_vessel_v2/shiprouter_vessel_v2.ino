/*
 * ============================================================================
 * ShipRouter v2 — Vessel Embedded Firmware (v2.0.1)
 * ============================================================================
 * Board  : Arduino Nano R4 (Renesas RA4M1, 3.3V logic)
 * GPS    : NavIC/GNSS module on Serial1 (D0/D1, 115200 baud)
 * Fuel   : DFRobot Capacitive Liquid Level Sensor (D8 input, D9 mode)
 *           SW: INPUT_PULLDOWN on D8 (RA4M1 internal ~50kΩ) — biases the
 *           line when the sensor's output floats. Temporary stand-in
 *           until a 10kΩ HW pull-down is fitted.
 *           Polarity: THIS sensor drives HIGH when dry / LED off, LOW
 *           when liquid detected. FUEL_ACTIVE_HIGH=0 inverts the read so
 *           fuelStatus still reads 1=OK, 0=LOW regardless of hardware.
 * LoRa   : E32-900T30D on SoftwareSerial (D6 TX, D7 RX, 9600 baud)
 *           Config pre-burned: Transparent, 0x00/0x01, Chan 0x04 (866MHz)
 *           M0=D4 LOW, M1=D5 LOW (normal mode), AUX=D3 (monitor)
 * LED    : Onboard RGB (LEDR/LEDG/LEDB, active LOW)
 *
 * PATCH v2.0.1:
 *   - CYAN LED uses a dedicated flag so status blinks cannot steal
 *     the LED during LoRa TX indication; short 25ms pulse lit BEFORE
 *     the SoftSerial write and re-armed after flush()
 *   - Boot sends a test packet to verify SoftwareSerial → E32 link
 *   - Added debug prints in LoRa TX path
 *
 * Upstream (→ Pi, 5Hz):
 *   {"fuel":1,"nmea":"$GPGGA,..."}
 *
 * Downstream (Pi →, on-demand):
 *   {"cmd":"tx","payload":{...}}  →  extracts payload → LoRa TX
 *   Reply: {"ack":"tx","len":N,"seq":N}
 *
 * LED:
 *   GREEN=fix+fuelOK  YELLOW=nofix+fuelOK  RED=nofix+fuelLOW
 *   PURPLE=fix+fuelLOW  CYAN=loraTX(250ms)  RED×3=loraError
 *
 * Pins:
 *   D0/D1=GPS(Serial1)  D3=AUX  D4=M0  D5=M1
 *   D6=LoRa TX(SoftSerial)  D7=LoRa RX  D8=FuelIn  D9=FuelMode
 *
 * NOTE: Disconnect D0/D1 while uploading!
 * ============================================================================
 */

#include <SoftwareSerial.h>

// =============================================================================
// Pins
// =============================================================================
#define GPS_BAUD        115200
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
// Timing
// =============================================================================
#define USB_BAUD              115200
#define SERIAL_WAIT_MS        2000
#define OUTPUT_INTERVAL_MS    200     // 5Hz
#define LED_STATUS_MS         50      // Status blink duration
#define LED_CYAN_MS           25      // LoRa TX blink — short pulse, matches status cadence
#define GPS_FIX_TIMEOUT_MS    3000
#define NMEA_BUFFER_SIZE      128
#define CMD_BUFFER_SIZE       256
#define FUEL_SAMPLES          5       // Majority-vote debounce window
#define FUEL_SETTLE_MS        50      // Sensor settle after mode pin set
#define FUEL_ACTIVE_HIGH      0       // 1 = HIGH means liquid, 0 = LOW means liquid (this sensor's jumper config)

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

bool hasGpsFix    = false;
int  fuelStatus   = 1;
bool usbConnected = false;
bool loraReady    = false;

// Dedicated LoRa TX LED flag — prevents status LED from overriding CYAN
bool loraTxBlink  = false;

uint32_t loraTxCount = 0;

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

// Non-blocking blink for status. Honors the CYAN lock so no caller
// (current or future) can steal the LED from an active LoRa TX indication.
void rgbBlink(bool r, bool g, bool b, int ms) {
  if (loraTxBlink) return;
  rgbSet(r, g, b);
  ledOffTime = millis() + ms;
  if (ledOffTime == 0) ledOffTime = 1;  // 0 is the "idle" sentinel
}

// Dedicated CYAN blink for LoRa TX — takes the lock unconditionally.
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

  // Boot LED test
  rgbFlash(1, 0, 0, 150);
  rgbFlash(0, 1, 0, 150);
  rgbFlash(0, 0, 1, 150);

  // GPS
  Serial1.begin(GPS_BAUD);

  // Fuel sensor — plain INPUT to match legacy v1 (which works).
  // Pull-down experiments (INPUT_PULLDOWN) made no difference to raw D8
  // reading, so the pin or wire is the issue, not the pull-strength.
  pinMode(FUEL_MODE_PIN, OUTPUT);
  digitalWrite(FUEL_MODE_PIN, FUEL_MODE_VALUE);
  pinMode(FUEL_SENSOR_PIN, INPUT);
  delay(FUEL_SETTLE_MS);  // Let the DFRobot stage settle after mode pin change

  // Diagnostic: print raw pin level AND interpreted fuel status at boot
  // so you can confirm the polarity is correct (FUEL_ACTIVE_HIGH).
  if (usbConnected) {
    int raw = digitalRead(FUEL_SENSOR_PIN);
    int interp = readFuelDebounced();
    Serial.print(F("# Fuel boot: raw(D"));
    Serial.print(FUEL_SENSOR_PIN);
    Serial.print(F(")="));
    Serial.print(raw);
    Serial.print(F(" → fuel="));
    Serial.print(interp);
    Serial.print(F(" ("));
    Serial.print(interp ? F("OK") : F("LOW"));
    Serial.print(F(")  [FUEL_ACTIVE_HIGH="));
    Serial.print(FUEL_ACTIVE_HIGH);
    Serial.println(F("]"));
  }

  // LoRa E32 — config already burned, just set normal mode
  pinMode(LORA_M0_PIN, OUTPUT);
  pinMode(LORA_M1_PIN, OUTPUT);
  pinMode(LORA_AUX_PIN, INPUT_PULLUP);  // Pull-up if no external resistor
  digitalWrite(LORA_M0_PIN, LOW);
  digitalWrite(LORA_M1_PIN, LOW);

  loraSerial.begin(LORA_BAUD);
  delay(500);  // Give E32 time to enter normal mode

  // Check AUX
  int auxState = digitalRead(LORA_AUX_PIN);
  loraReady = (auxState == HIGH);

  if (usbConnected) {
    Serial.println();
    Serial.println(F("# ShipRouter Vessel Firmware v2.0.1"));
    Serial.println(F("# GPS:  Serial1 D0/D1 @ 115200"));
    Serial.println(F("# Fuel: D8 input, D9 mode"));
    Serial.println(F("# LoRa: SoftSerial D6(TX)/D7(RX) @ 9600"));
    Serial.println(F("#   E32: Transparent, 0x00/0x01, Ch4 (866MHz)"));
    Serial.println(F("#   M0=D4→LOW, M1=D5→LOW (normal mode)"));
    Serial.print(F("#   AUX(D3)="));
    Serial.println(auxState ? "HIGH (idle/ready)" : "LOW (busy/not wired)");
  }

  if (loraReady) {
    rgbFlash(0, 1, 0, 300);
    if (usbConnected) Serial.println(F("# LoRa: AUX=HIGH — module ready"));
  } else {
    for (int i = 0; i < 3; i++) { rgbFlash(1, 0, 0, 200); delay(100); }
    if (usbConnected) Serial.println(F("# LoRa: AUX=LOW — check wiring (continuing anyway)"));
    loraReady = true;  // Try anyway
  }

  // === LoRa TX verification: send a test packet at boot ===
  if (usbConnected) Serial.println(F("# LoRa: Sending boot test packet..."));

  // Wait for AUX to go HIGH (module idle)
  t0 = millis();
  while (digitalRead(LORA_AUX_PIN) == LOW && (millis() - t0 < 1000)) delay(10);

  const char* testPkt = "{\"s\":\"v01\",\"boot\":1}";
  size_t written = loraSerial.print(testPkt);
  loraSerial.print('\n');
  loraSerial.flush();

  if (usbConnected) {
    Serial.print(F("# LoRa: Wrote "));
    Serial.print(written);
    Serial.print(F(" bytes to SoftSerial: "));
    Serial.println(testPkt);

    // Check AUX after write — should go LOW during TX then back HIGH
    delay(50);
    int auxAfter = digitalRead(LORA_AUX_PIN);
    Serial.print(F("# LoRa: AUX after TX: "));
    Serial.println(auxAfter ? "HIGH (idle — TX may have completed)" : "LOW (transmitting)");

    // Wait for TX to complete
    t0 = millis();
    while (digitalRead(LORA_AUX_PIN) == LOW && (millis() - t0 < 2000)) delay(10);
    Serial.print(F("# LoRa: AUX final: "));
    Serial.println(digitalRead(LORA_AUX_PIN) ? "HIGH (ready)" : "LOW (stuck — check module)");
  }

  // CYAN flash to confirm boot TX was attempted
  rgbFlash(0, 1, 1, 300);

  if (usbConnected) {
    Serial.println(F("# Upstream:   {\"fuel\":N,\"nmea\":\"...\"}  @ 5Hz"));
    Serial.println(F("# Downstream: {\"cmd\":\"tx\",\"payload\":{...}}"));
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

  // --- LED off after blink (rollover-safe signed compare) ---
  if (ledOffTime != 0 && (int32_t)(now - ledOffTime) >= 0) {
    rgbOff();
    ledOffTime = 0;
    loraTxBlink = false;  // Clear CYAN lock
  }

  // --- 1. Fuel sensor (majority-vote debounce) ---
  // A single digitalRead on D8 can latch a glitched value when SoftwareSerial
  // is mid-byte (interrupts disabled ~1ms at a time). Sample FUEL_SAMPLES
  // times over a ~few-ms window; only accept the majority.
  fuelStatus = readFuelDebounced();

  // --- 2. GPS from Serial1 ---
  while (Serial1.available() > 0) {
    char c = Serial1.read();
    processNmeaChar(c);
    if (nmeaReady) checkGpsFix();
  }

  if (now - lastGpsFixTime > GPS_FIX_TIMEOUT_MS) hasGpsFix = false;

  // --- 3. Commands from Pi ---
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

  // --- 4. Output GPS+fuel upstream at 5Hz ---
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
// NMEA Processing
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
// Fuel sampling
// =============================================================================
// Returns 1 = fuel OK (liquid present), 0 = fuel LOW (empty).
// The raw pin polarity is configurable via FUEL_ACTIVE_HIGH because the
// DFRobot capacitive sensor variants differ: some drive HIGH on liquid,
// some drive HIGH on empty. Debounce with majority vote so a single
// glitched sample (e.g. during a SoftwareSerial TX burst) can't flip it.
int readFuelDebounced() {
  int highs = 0;
  for (int i = 0; i < FUEL_SAMPLES; i++) {
    if (digitalRead(FUEL_SENSOR_PIN) == HIGH) highs++;
    delayMicroseconds(500);
  }
  int rawHigh = (highs > (FUEL_SAMPLES / 2)) ? 1 : 0;
#if FUEL_ACTIVE_HIGH
  return rawHigh;           // HIGH = liquid = OK
#else
  return rawHigh ? 0 : 1;   // LOW  = liquid = OK (inverted)
#endif
}

// =============================================================================
// JSON Output to Pi (upstream, v1 format)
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
// Pi Command Processing → LoRa TX
// =============================================================================
void processCommand(const char* line) {
  if (line[0] != '{') return;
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

  // Extract payload string
  char payload[58];
  memcpy(payload, pStart, payloadLen);
  payload[payloadLen] = '\0';

  if (usbConnected) {
    Serial.print(F("# LoRa TX payload ("));
    Serial.print(payloadLen);
    Serial.print(F("B): "));
    Serial.println(payload);
  }

  // Wait for AUX HIGH (module ready) before sending
  unsigned long t0 = millis();
  while (digitalRead(LORA_AUX_PIN) == LOW && (millis() - t0 < 500)) delay(5);

  if (usbConnected) {
    Serial.print(F("# AUX before TX: "));
    Serial.println(digitalRead(LORA_AUX_PIN) ? "HIGH" : "LOW");
  }

  // Light CYAN BEFORE the blocking write so the LED tracks the actual
  // on-air window. Timer is re-armed after flush() so the full hold is
  // visible post-TX as well.
  cyanBlink();

  // Write to LoRa via SoftwareSerial
  size_t written = loraSerial.print(payload);
  loraSerial.print('\n');
  loraSerial.flush();  // Wait for SoftwareSerial TX to complete

  // Re-arm CYAN hold from the end of TX so the user sees the full LED_CYAN_MS.
  ledOffTime = millis() + LED_CYAN_MS;
  if (ledOffTime == 0) ledOffTime = 1;

  loraTxCount++;

  if (usbConnected) {
    Serial.print(F("# SoftSerial wrote "));
    Serial.print(written);
    Serial.println(F(" bytes"));

    // Check AUX — goes LOW during RF transmission
    delay(20);
    Serial.print(F("# AUX after TX: "));
    Serial.println(digitalRead(LORA_AUX_PIN) ? "HIGH" : "LOW (transmitting)");
  }

  // ACK to Pi
  Serial.print(F("{\"ack\":\"tx\",\"len\":"));
  Serial.print(payloadLen);
  Serial.print(F(",\"seq\":"));
  Serial.print(loraTxCount);
  Serial.println(F("}"));
}

// =============================================================================
// Status LED (v1 colors, CYAN-aware)
// =============================================================================
void blinkStatusLED() {
  // Don't override CYAN blink
  if (loraTxBlink) return;
  if (ledOffTime > 0) return;

  if (hasGpsFix && fuelStatus == 1)        rgbBlink(0, 1, 0, LED_STATUS_MS);  // GREEN
  else if (!hasGpsFix && fuelStatus == 1)  rgbBlink(1, 1, 0, LED_STATUS_MS);  // YELLOW
  else if (!hasGpsFix && fuelStatus == 0)  rgbBlink(1, 0, 0, LED_STATUS_MS);  // RED
  else if (hasGpsFix && fuelStatus == 0)   rgbBlink(1, 0, 1, LED_STATUS_MS);  // PURPLE
}
