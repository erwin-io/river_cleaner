/*
  RC BOAT REMOTE (LoRa TX + RX telemetry-as-ACK) + 0.91" OLED I2C (128x32)

  TX: "seq,speed,dir"
  RX: "A,seq,tds,turb" (telemetry acts as ACK)

  FIX ADDED:
   ✅ Only accept telemetry whose seq matches the last TX seq (or seq=0 for periodic)
   ✅ Uses strtok_r (safer tokenizer)
   ✅ Prints RX RAW + parsed values + seq match decision
*/

#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <U8x8lib.h>
#include <stdlib.h>
#include <string.h>

/* ===================== OLED ===================== */
U8X8_SSD1306_128X32_UNIVISION_HW_I2C oled(U8X8_PIN_NONE);
#define OLED_ADDR 0x3C

/* ===================== SERIAL ===================== */
static const uint32_t SERIAL_BAUD = 115200;

/* ===================== INPUT PINS ===================== */
const int POT_PIN     = A0;
const int JOY_FORWARD = A2;
const int JOY_STEER   = A1;

/* ===================== DEADZONES ===================== */
#define DZ_FORWARD 120
#define DZ_STEER   140
#define HYST_STEER 40
#define INVERT_STEER 0

/* ===================== LORA PINS ===================== */
static const int LORA_SS   = 10;
static const int LORA_RST  = 9;
static const int LORA_DIO0 = 2;
static const long LORA_FREQ = 433E6;
static const int  LORA_TX_POWER_DBM = 5;

/* ===================== TIMING ===================== */
static const unsigned long FAST_SEND_MS    = 80;
static const unsigned long KEEPALIVE_MS    = 400;
static const unsigned long RX_WINDOW_MS    = 100;
static const unsigned long UI_UPDATE_MS    = 200;

static const unsigned long ACK_TIMEOUT_MS  = 2000;
static const unsigned long LINK_TIMEOUT_MS = 1500;

/* Debug print rate (avoid flooding) */
static const unsigned long DEBUG_PRINT_MS  = 300;

/* ===================== STATE ===================== */
uint16_t seq = 0;
uint16_t lastTxSeq = 0;   // ✅ NEW: last command seq sent

unsigned long lastSendMs   = 0;
unsigned long lastChangeMs = 0;
unsigned long lastUiMs     = 0;
unsigned long lastDbgMs    = 0;

int centerForward = 512;
int centerSteer   = 512;

char steerState = 'C';

int  sentSpeed = -999;
char sentDir   = '?';

float tds  = 0.0f;
float turb = 0.0f;
bool linkOk = false;
unsigned long lastTeleMs = 0;
int lastRssi = 0;

/* keep latest input values for debug */
int potRawDbg = 0;
int maxSpeedDbg = 0;
int fwdRawDbg = 0;
int steerRawDbg = 0;
int forwardPctDbg = 0;

/* OLED previous values (to reduce redraw) */
int  prevSpeed = -999;
int  prevMax   = -999;
char prevDir   = '?';
bool prevLink  = false;
int  prevRssi  = 99999;
float prevTds  = -9999.0f;
float prevTurb = -9999.0f;

/* ===================== HELPERS ===================== */
static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int readAvg(int pin, int n = 30) {
  long sum = 0;
  for (int i = 0; i < n; i++) { sum += analogRead(pin); delay(2); }
  return (int)(sum / n);
}

void calibrateCenters() {
  Serial.println("Hold joystick CENTER... calibrating");
  delay(800);
  centerForward = readAvg(JOY_FORWARD, 40);
  centerSteer   = readAvg(JOY_STEER, 40);

  Serial.print("CAL centerForward="); Serial.print(centerForward);
  Serial.print(" centerSteer="); Serial.println(centerSteer);
}

/* forward magnitude away from center -> 0..100 */
int computeForwardPct(int forwardRaw) {
  int delta = forwardRaw - centerForward;
  if (abs(delta) <= DZ_FORWARD) return 0;

  if (delta > 0) {
    int v = map(forwardRaw, centerForward + DZ_FORWARD, 1023, 0, 100);
    return clampInt(v, 0, 100);
  } else {
    int v = map(forwardRaw, centerForward - DZ_FORWARD, 0, 0, 100);
    return clampInt(v, 0, 100);
  }
}

char computeSteerDirHyst(int steerRaw) {
  int leftTh  = centerSteer - DZ_STEER;
  int rightTh = centerSteer + DZ_STEER;

  if (steerState == 'C') {
    if (steerRaw < leftTh) steerState = 'L';
    else if (steerRaw > rightTh) steerState = 'R';
  } else if (steerState == 'L') {
    if (steerRaw > (centerSteer - (DZ_STEER - HYST_STEER))) steerState = 'C';
  } else {
    if (steerRaw < (centerSteer + (DZ_STEER - HYST_STEER))) steerState = 'C';
  }

#if INVERT_STEER
  if (steerState == 'L') return 'R';
  if (steerState == 'R') return 'L';
#endif
  return steerState;
}

/* expected: "A,seq,tds,turb"  (uses strtok_r for safety) */
bool parseTelemetryA(char *buf, uint16_t &seqOut, float &tdsOut, float &turbOut) {
  if (!buf || buf[0] != 'A') return false;

  char *save = nullptr;
  char *tok = strtok_r(buf, ",", &save);
  if (!tok || tok[0] != 'A') return false;

  tok = strtok_r(nullptr, ",", &save); if (!tok) return false;
  seqOut = (uint16_t)atoi(tok);

  tok = strtok_r(nullptr, ",", &save); if (!tok) return false;
  tdsOut = (float)atof(tok);

  tok = strtok_r(nullptr, ",", &save); if (!tok) return false;
  turbOut = (float)atof(tok);

  return true;
}

/* ===================== RADIO ===================== */
void radioHardResetPulse() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW); delay(20);
  digitalWrite(LORA_RST, HIGH); delay(20);
}

bool radioBegin() {
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) { Serial.println("LoRa begin failed!"); return false; }

  LoRa.enableCrc();
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setTxPower(LORA_TX_POWER_DBM);

  LoRa.idle(); LoRa.receive();
  Serial.println("LoRa READY (telemetry-as-ACK watchdog).");
  return true;
}

void radioRecover() {
  Serial.println("RADIO RECOVER: resetting SX1278...");
  LoRa.end();
  radioHardResetPulse();
  delay(40);
  while (!radioBegin()) delay(250);
  lastTeleMs = millis();
}

void sendControl(int speed, char dir) {
  seq++;
  lastTxSeq = seq; // ✅ NEW: remember last TX seq

  char pkt[24];
  snprintf(pkt, sizeof(pkt), "%u,%d,%c", (unsigned)seq, speed, dir);

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(pkt);
  LoRa.endPacket();

  sentSpeed = speed;
  sentDir   = dir;

  Serial.print("TX LOG | seq="); Serial.print(seq);
  Serial.print(" pot="); Serial.print(potRawDbg);
  Serial.print(" max="); Serial.print(maxSpeedDbg);
  Serial.print(" fwd="); Serial.print(fwdRawDbg);
  Serial.print(" pct="); Serial.print(forwardPctDbg);
  Serial.print(" => speed="); Serial.print(speed);
  Serial.print(" dir="); Serial.print(dir);
  Serial.print(" | PAYLOAD=");
  Serial.println(pkt);

  LoRa.idle(); LoRa.receive();
}

void pollTelemetryOnce() {
  int p = LoRa.parsePacket();
  if (!p) return;

  char rx[64];
  int i = 0;
  while (LoRa.available() && i < (int)sizeof(rx) - 1) rx[i++] = (char)LoRa.read();
  rx[i] = '\0';

  while (i > 0 && (rx[i-1] == '\r' || rx[i-1] == '\n' || rx[i-1] == ' ')) rx[--i] = '\0';

  char tmp[64];
  strncpy(tmp, rx, sizeof(tmp));
  tmp[sizeof(tmp)-1] = '\0';

  uint16_t s;
  float tt, tb;

  if (parseTelemetryA(tmp, s, tt, tb)) {
    // ✅ accept only telemetry for latest command seq, OR periodic seq=0
    bool seqOk = (s == lastTxSeq) || (s == 0);

    Serial.print("RX RAW: "); Serial.print(rx);
    Serial.print(" | parsed seq="); Serial.print(s);
    Serial.print(" tds="); Serial.print(tt, 2);
    Serial.print(" turb="); Serial.print(tb, 2);
    Serial.print(" | lastTxSeq="); Serial.print(lastTxSeq);
    Serial.print(" | seqOk="); Serial.println(seqOk ? "YES" : "NO");

    if (!seqOk) return;

    tds = tt;
    turb = tb;
    lastTeleMs = millis();
    linkOk = true;
    lastRssi = LoRa.packetRssi();

    Serial.print("RX TEL OK | RSSI="); Serial.print(lastRssi);
    Serial.print(" SNR="); Serial.println(LoRa.packetSnr());
  }
}

void listenTelemetryWindow() {
  unsigned long start = millis();
  while (millis() - start < RX_WINDOW_MS) pollTelemetryOnce();
}

/* ===================== OLED UI ===================== */
void oledStatic() {
  oled.clear();
  oled.setFont(u8x8_font_chroma48medium8_r);

  oled.drawString(0, 0, "M:   S:   D: ");
  oled.drawString(0, 1, "LNK:     RSSI:");
  oled.drawString(0, 2, "TDS:");
  oled.drawString(0, 3, "TURB:");
}

static void oledSetMax(int v) {
  char b[5];
  snprintf(b, sizeof(b), "%3d", v);
  oled.drawString(2, 0, "   ");
  oled.drawString(2, 0, b);
}
static void oledSetSpeed(int v) {
  char b[5];
  snprintf(b, sizeof(b), "%3d", v);
  oled.drawString(7, 0, "   ");
  oled.drawString(7, 0, b);
}
static void oledSetDir(char d) {
  char b[2] = { d, 0 };
  oled.drawString(12, 0, " ");
  oled.drawString(12, 0, b);
}

void oledSetLink(bool ok) { oled.drawString(4, 1, ok ? "OK  " : "LOST"); }
void oledSetRssi(int r) {
  char b[6];
  snprintf(b, sizeof(b), "%4d", r);
  oled.drawString(12, 1, "     ");
  oled.drawString(12, 1, b);
}
void oledSetTds(float v) {
  char b[12];
  dtostrf(v, 0, 2, b);
  oled.drawString(4, 2, "            ");
  oled.drawString(4, 2, b);
}
void oledSetTurb(float v) {
  char b[12];
  dtostrf(v, 0, 2, b);
  oled.drawString(5, 3, "           ");
  oled.drawString(5, 3, b);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);

  // OLED
  Wire.begin();
  Wire.setClock(100000);
  oled.setI2CAddress(OLED_ADDR << 1);
  oled.begin();
  oled.setPowerSave(0);
  oledStatic();
  oledSetMax(0);
  oledSetSpeed(0);
  oledSetDir('C');
  oledSetLink(false);
  oledSetRssi(0);
  oledSetTds(0);
  oledSetTurb(0);

  // LoRa
  pinMode(LORA_SS, OUTPUT);
  digitalWrite(LORA_SS, HIGH);

  radioHardResetPulse();
  while (!radioBegin()) delay(250);

  calibrateCenters();

  unsigned long now = millis();
  lastSendMs = lastChangeMs = lastUiMs = lastDbgMs = now;
  lastTeleMs = now; // prevent underflow at boot
  Serial.println("REMOTE READY: OLED 128x32 + joystick + telemetry ACK");
}

void loop() {
  unsigned long now = millis();

  pollTelemetryOnce();

  // read controls
  potRawDbg = analogRead(POT_PIN);
  maxSpeedDbg = map(potRawDbg, 0, 1023, 0, 100);
  maxSpeedDbg = clampInt(maxSpeedDbg, 0, 100);

  fwdRawDbg = analogRead(JOY_FORWARD);
  steerRawDbg = analogRead(JOY_STEER);

  forwardPctDbg = computeForwardPct(fwdRawDbg);

  int speed = (forwardPctDbg * maxSpeedDbg) / 100;
  speed = clampInt(speed, 0, 100);

  char steerDir = computeSteerDirHyst(steerRawDbg); // C/L/R
  char dir;
  if (speed == 0) dir = steerDir;
  else {
    if (steerDir == 'L') dir = 'L';
    else if (steerDir == 'R') dir = 'R';
    else dir = 'F';
  }

  bool changed = (abs(speed - sentSpeed) >= 2) || (dir != sentDir);
  if (changed) lastChangeMs = now;

  unsigned long interval = (now - lastChangeMs < 700) ? FAST_SEND_MS : KEEPALIVE_MS;

  if (now - lastSendMs >= interval) {
    if (changed || interval == KEEPALIVE_MS) {
      sendControl(speed, dir);
      listenTelemetryWindow();
    }
    lastSendMs = now;
  }

  if (now - lastTeleMs > LINK_TIMEOUT_MS) linkOk = false;
  if (now - lastTeleMs > ACK_TIMEOUT_MS) radioRecover();

  // periodic debug
  if (now - lastDbgMs >= DEBUG_PRINT_MS) {
    lastDbgMs = now;

    Serial.print("DBG | POT="); Serial.print(potRawDbg);
    Serial.print(" max="); Serial.print(maxSpeedDbg);

    Serial.print(" | FWD="); Serial.print(fwdRawDbg);
    Serial.print(" pct="); Serial.print(forwardPctDbg);

    Serial.print(" | STEER="); Serial.print(steerRawDbg);
    Serial.print(" | SPEED="); Serial.print(speed);
    Serial.print(" DIR="); Serial.print(dir);

    Serial.print(" | TELage="); Serial.print(now - lastTeleMs);
    Serial.print("ms link="); Serial.print(linkOk ? "OK" : "LOST");
    Serial.println();
  }

  // OLED update
  if (now - lastUiMs >= UI_UPDATE_MS) {
    lastUiMs = now;

    if (maxSpeedDbg != prevMax) { oledSetMax(maxSpeedDbg); prevMax = maxSpeedDbg; }
    if (speed != prevSpeed)     { oledSetSpeed(speed);     prevSpeed = speed; }
    if (dir != prevDir)         { oledSetDir(dir);         prevDir = dir; }
    if (linkOk != prevLink)     { oledSetLink(linkOk);     prevLink = linkOk; }
    if (lastRssi != prevRssi)   { oledSetRssi(lastRssi);   prevRssi = lastRssi; }
    if (abs(tds - prevTds) > 0.01f)   { oledSetTds(tds);   prevTds = tds; }
    if (abs(turb - prevTurb) > 0.01f) { oledSetTurb(turb); prevTurb = turb; }
  }
}