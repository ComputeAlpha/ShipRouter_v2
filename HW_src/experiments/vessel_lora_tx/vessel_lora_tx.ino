/*
 * ============================================================================
 * ShipRouter v2 - Vessel LoRa TX (v2.1 — Transparent Mode Test)
 * ============================================================================
 * Board  : Arduino Nano R4 (Renesas RA4M1, 3.3V logic)
 * Radio  : E32-900T30D
 * Library: EByte LoRa E32 v1.5.13
 *
 * Wiring (Nano R4 → E32):
 *   D4  → M0       D5  → M1       D3  → AUX (+4.7kΩ pull-up to VCC!)
 *   D1  → RXD      D0  → TXD
 *   Pi GPIO 5V → VCC (+470µF cap)  Pi GPIO GND → GND
 *
 * NOTE: Disconnect D0/D1 while uploading!
 * NOTE: Add 4.7kΩ resistor from AUX to VCC on both modules!
 *
 * Config: Transparent mode, Addr 0x00/0x01, Chan 0x04 (866 MHz),
 *         Air 2.4kbps, UART 9600, FEC ON, 20 dBm
 * ============================================================================
 */

#include "LoRa_E32.h"

// --- Pins ---
#define E32_AUX  3
#define E32_M0   4
#define E32_M1   5
#define LED_R    LEDR    // Nano R4 RGB (active LOW)
#define LED_G    LEDG
#define LED_B    LEDB

// --- LoRa Config ---
#define MY_ADDH   0x00
#define MY_ADDL   0x01
#define MY_CHAN   0x04   // 866 MHz

// --- Timing ---
#define TX_INTERVAL  2000
#define LED_BLINK    100
#define SERIAL_WAIT  2000

// --- Objects ---
LoRa_E32 lora(&Serial1, E32_AUX, E32_M0, E32_M1);

// --- State ---
unsigned long lastTx = 0, ledOff = 0;
uint16_t seq = 0;
int mockFuel = 1;
bool ok = false, usb = false;
const float LAT = 11.002, LON = 76.909;

// --- LED helpers (active LOW) ---
void rgbOff()                        { digitalWrite(LED_R,HIGH); digitalWrite(LED_G,HIGH); digitalWrite(LED_B,HIGH); }
void rgbSet(bool r,bool g,bool b)    { digitalWrite(LED_R,r?LOW:HIGH); digitalWrite(LED_G,g?LOW:HIGH); digitalWrite(LED_B,b?LOW:HIGH); }
void rgbFlash(bool r,bool g,bool b,int ms) { rgbSet(r,g,b); delay(ms); rgbOff(); }

void setup() {
  pinMode(LED_R,OUTPUT); pinMode(LED_G,OUTPUT); pinMode(LED_B,OUTPUT);
  rgbOff();

  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis()-t0 < SERIAL_WAIT) delay(10);
  usb = (bool)Serial;

  if(usb) {
    Serial.println(F("\n=== ShipRouter Vessel TX v2.1 (Transparent) ==="));
    Serial.println(F("Addr=0x00/0x01  Chan=0x04(866MHz)  FEC=ON"));
  }

  rgbFlash(1,0,0,150); rgbFlash(0,1,0,150); rgbFlash(0,0,1,150);

  lora.begin();
  delay(1000);

  // --- Configure ---
  ResponseStructContainer c = lora.getConfiguration();
  Configuration cfg = *(Configuration*)c.data;
  if(usb) { Serial.print(F("Read config: ")); Serial.println(c.status.getResponseDescription()); }

  if (c.status.code != 1) {
    c.close(); delay(500);
    c = lora.getConfiguration();
    cfg = *(Configuration*)c.data;
    if(usb) { Serial.print(F("Retry: ")); Serial.println(c.status.getResponseDescription()); }
  }

  cfg.ADDH = MY_ADDH;
  cfg.ADDL = MY_ADDL;
  cfg.CHAN  = MY_CHAN;
  cfg.SPED.uartBaudRate = UART_BPS_9600;
  cfg.SPED.uartParity   = MODE_00_8N1;
  cfg.SPED.airDataRate   = AIR_DATA_RATE_010_24;
  cfg.OPTION.fixedTransmission  = FT_TRANSPARENT_TRANSMISSION;
  cfg.OPTION.transmissionPower  = POWER_20;
  cfg.OPTION.ioDriveMode        = IO_D_MODE_PUSH_PULLS_PULL_UPS;
  cfg.OPTION.wirelessWakeupTime = WAKE_UP_250;
  cfg.OPTION.fec                = FEC_1_ON;

  ResponseStatus rs = lora.setConfiguration(cfg, WRITE_CFG_PWR_DWN_SAVE);
  if(usb) { Serial.print(F("Write config: ")); Serial.println(rs.getResponseDescription()); }
  c.close();
  delay(200);

  // Verify
  c = lora.getConfiguration();
  cfg = *(Configuration*)c.data;
  ok = (cfg.ADDH==MY_ADDH && cfg.ADDL==MY_ADDL && cfg.CHAN==MY_CHAN);
  if(usb) {
    Serial.print(F("ADDR=0x")); Serial.print(cfg.ADDH,HEX);
    Serial.print(F("/0x")); Serial.println(cfg.ADDL,HEX);
    Serial.print(F("CHAN=0x")); Serial.print(cfg.CHAN,HEX);
    Serial.print(F(" (")); Serial.print(862+cfg.CHAN); Serial.println(F("MHz)"));
    Serial.print(F("Mode=")); Serial.println(cfg.OPTION.fixedTransmission==FT_TRANSPARENT_TRANSMISSION?"TRANSPARENT":"FIXED");
    Serial.print(F("FEC=")); Serial.println(cfg.OPTION.fec==FEC_1_ON?"ON":"OFF");
    Serial.println(ok ? F("Config OK") : F("*** CONFIG MISMATCH ***"));
  }
  c.close();

  ok ? rgbFlash(0,1,0,500) : rgbFlash(1,0,0,500);

  // Flush stale config bytes
  while(Serial1.available()) Serial1.read();

  if(usb) Serial.println(F("TX active — CYAN blink every 2s\n---"));
}

void loop() {
  unsigned long now = millis();
  if (ledOff && now >= ledOff) { rgbOff(); ledOff = 0; }
  if (now - lastTx < TX_INTERVAL) return;
  lastTx = now;

  if (seq > 0 && seq % 5 == 0) mockFuel = !mockFuel;

  char pkt[58];
  snprintf(pkt, sizeof(pkt),
    "{\"s\":\"v01\",\"f\":%d,\"la\":%.3f,\"lo\":%.3f,\"q\":%u}",
    mockFuel, LAT, LON, seq % 10000);

  // Transparent mode: raw write to Serial1
  Serial1.print(pkt);
  Serial1.print('\n');
  Serial1.flush();

  rgbSet(0,1,1);  // CYAN
  ledOff = now + LED_BLINK;

  if(usb) { Serial.print(F("[TX#")); Serial.print(seq); Serial.print(F("] ")); Serial.println(pkt); }
  seq++;
}
