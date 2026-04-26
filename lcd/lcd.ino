/*
  RC BOAT REMOTE (LoRa TX + RX telemetry-as-ACK) + 1.8" TFT (ST7735)

  TX: "seq,speed,dir"         dir = F/L/R/C
  RX: "A,seq,tds,turb"        (telemetry acts as ACK)

  Steering FEEL = SAME as your first working code:
    - Uses DZ_STEER + HYST_STEER state machine (C/L/R)
    - Steering works even when speed=0 (dir can be L/R/C)
    - When moving: dir becomes F/L/R depending on steerState

  Forward:
    - Uses magnitude away from center as throttle
    - Works if joystick forward is LOWER than center or HIGHER than center

  Watchdog:
    - If no telemetry for ACK_TIMEOUT_MS -> LoRa.end() + hard reset + LoRa.begin()
*/

#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <stdlib.h> // atof

/* ===================== SERIAL ===================== */
static const uint32_t SERIAL_BAUD = 115200;

/* ===================== INPUT PINS ===================== */
const int POT_PIN     = A0;
const int JOY_FORWARD = A2;
const int JOY_STEER   = A1;

/* ===================== DEADZONES (STEER FEEL LIKE FIRST CODE) ===================== */
#define DZ_FORWARD 120

#define DZ_STEER   140
#define HYST_STEER 40

/* If steering is swapped left/right, set 1 */
#define INVERT_STEER 0

/* ===================== LORA PINS (UNO/NANO) ===================== */
static const int LORA_SS   = 10;
static const int LORA_RST  = 9;
static const int LORA_DIO0 = 2;
static const long LORA_FREQ = 433E6;
static const int  LORA_TX_POWER_DBM = 5;

/* ===================== TFT (SOFTWARE SPI) ===================== */
#define TFT_CS    7
#define TFT_DC    6
#define TFT_RST   5
#define TFT_MOSI  4
#define TFT_SCLK  3
Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);

/* ===================== TIMING ===================== */
static const unsigned long FAST_SEND_MS      = 80;
static const unsigned long KEEPALIVE_MS      = 400;
static const unsigned long RX_WINDOW_MS      = 100;
static const unsigned long TFT_UPDATE_MS     = 200;

static const unsigned long ACK_TIMEOUT_MS    = 2000;  // telemetry-as-ACK timeout
static const unsigned long LINK_TIMEOUT_MS   = 1500;  // UI link status

/* ===================== STATE ===================== */
uint16_t seq = 0;

unsigned long lastSendMs   = 0;
unsigned long lastChangeMs = 0;
unsigned long lastUiMs     = 0;

int centerForward = 512;
int centerSteer   = 512;

/* Steering state machine (same as your 1st code) */
char steerState = 'C'; // C/L/R

int  sentSpeed = -999;
char sentDir   = '?';

/* ===================== TELEMETRY STATE ===================== */
float tds  = 0.0f;
float turb = 0.0f;
bool linkOk = false;
unsigned long lastTeleMs = 0;   // last time telemetry received (ACK time)
int lastRssi = 0;

float prevTds  = -9999.0f;
float prevTurb = -9999.0f;
bool  prevLink = false;
int   prevSpeed = -999;
char  prevDir = '?';
int   prevRssi = 99999;

/* ===================== HELPERS ===================== */
static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int readAvg(int pin, int n = 30) {
  long sum = 0;
  for (int i = 0; i < n; i++) {
    sum += analogRead(pin);
    delay(2);
  }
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

/* ===================== FORWARD (BIDIRECTIONAL magnitude -> throttle) ===================== */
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

/* ===================== STEERING (SAME FEEL AS YOUR 1st CODE) ===================== */
char computeSteerDirHyst(int steerRaw) {
  int leftTh  = centerSteer - DZ_STEER;
  int rightTh = centerSteer + DZ_STEER;

  if (steerState == 'C') {
    if (steerRaw < leftTh) steerState = 'L';
    else if (steerRaw > rightTh) steerState = 'R';
  } else if (steerState == 'L') {
    if (steerRaw > (centerSteer - (DZ_STEER - HYST_STEER))) steerState = 'C';
  } else { // 'R'
    if (steerRaw < (centerSteer + (DZ_STEER - HYST_STEER))) steerState = 'C';
  }

#if INVERT_STEER
  if (steerState == 'L') return 'R';
  if (steerState == 'R') return 'L';
#endif
  return steerState;
}

/* ===================== TELEMETRY PARSER ===================== */
bool parseTelemetryA(const String &s, uint16_t &seqOut, float &tdsOut, float &turbOut) {
  if (s.length() < 5) return false;
  if (s.charAt(0) != 'A') return false;

  int c1 = s.indexOf(',');
  int c2 = s.indexOf(',', c1 + 1);
  int c3 = s.indexOf(',', c2 + 1);
  if (c1 < 0 || c2 < 0 || c3 < 0) return false;

  String seqStr  = s.substring(c1 + 1, c2);
  String tdsStr  = s.substring(c2 + 1, c3);
  String turbStr = s.substring(c3 + 1);

  seqStr.trim(); tdsStr.trim(); turbStr.trim();

  seqOut  = (uint16_t)seqStr.toInt();
  tdsOut  = (float)atof(tdsStr.c_str());
  turbOut = (float)atof(turbStr.c_str());
  return true;
}

/* ===================== RADIO INIT/RESET ===================== */
void radioHardResetPulse() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(20);
  digitalWrite(LORA_RST, HIGH);
  delay(20);
}

bool radioBegin() {
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa begin failed!");
    return false;
  }

  LoRa.enableCrc();
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setTxPower(LORA_TX_POWER_DBM);

  LoRa.idle();
  LoRa.receive();

  Serial.println("LoRa READY (telemetry-as-ACK watchdog).");
  return true;
}

void radioRecover() {
  Serial.println("RADIO RECOVER: resetting SX1278...");
  LoRa.end();
  radioHardResetPulse();
  delay(40);

  while (!radioBegin()) {
    delay(250);
  }

  lastTeleMs = millis(); // avoid rapid re-trigger
}

/* ===================== LoRa SEND + RX ===================== */
void sendControl(int speed, char dir) {
  seq++;

  char pkt[24];
  snprintf(pkt, sizeof(pkt), "%u,%d,%c", (unsigned)seq, speed, dir);

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(pkt);
  LoRa.endPacket();

  sentSpeed = speed;
  sentDir   = dir;

  Serial.print("TX CMD: ");
  Serial.println(pkt);

  LoRa.idle();
  LoRa.receive();
}

void pollTelemetryOnce() {
  int p = LoRa.parsePacket();
  if (!p) return;

  String rx = "";
  while (LoRa.available()) rx += (char)LoRa.read();
  rx.trim();

  uint16_t s;
  float tt, tb;
  if (parseTelemetryA(rx, s, tt, tb)) {
    tds = tt;
    turb = tb;
    lastTeleMs = millis();
    linkOk = true;
    lastRssi = LoRa.packetRssi();

    Serial.print("RX TEL: "); Serial.print(rx);
    Serial.print(" | RSSI="); Serial.print(lastRssi);
    Serial.print(" SNR="); Serial.println(LoRa.packetSnr());
  }
}

void listenTelemetryWindow() {
  unsigned long start = millis();
  while (millis() - start < RX_WINDOW_MS) {
    pollTelemetryOnce();
  }
}

/* ===================== TFT UI ===================== */
void drawStaticUI() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(0, 0);
  tft.print("RC BOAT REMOTE");
  tft.drawFastHLine(0, 10, 160, ST77XX_WHITE);

  tft.setTextSize(1);
  tft.setCursor(0, 16);
  tft.setTextColor(ST77XX_CYAN);
  tft.print("SPD:");
  tft.setCursor(0, 28);
  tft.print("DIR:");

  tft.setCursor(0, 44);
  tft.setTextColor(ST77XX_GREEN);
  tft.print("LINK:");

  tft.setCursor(0, 58);
  tft.setTextColor(ST77XX_MAGENTA);
  tft.print("TDS:");

  tft.setCursor(0, 74);
  tft.setTextColor(ST77XX_YELLOW);
  tft.print("TURB:");

  tft.setCursor(0, 90);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("RSSI:");

  tft.fillRect(40, 16, 120, 10, ST77XX_BLACK);
  tft.fillRect(40, 28, 120, 10, ST77XX_BLACK);
  tft.fillRect(40, 44, 120, 10, ST77XX_BLACK);
  tft.fillRect(40, 58, 120, 10, ST77XX_BLACK);
  tft.fillRect(40, 74, 120, 10, ST77XX_BLACK);
  tft.fillRect(40, 90, 120, 10, ST77XX_BLACK);
}

void uiSetSpeed(int v) {
  tft.fillRect(40, 16, 120, 10, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(40, 16);
  tft.print(v);
}

void uiSetDir(char d) {
  tft.fillRect(40, 28, 120, 10, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(40, 28);
  tft.print(d);
}

void uiSetLink(bool ok) {
  tft.fillRect(40, 44, 120, 10, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(40, 44);
  tft.setTextColor(ok ? ST77XX_GREEN : ST77XX_RED);
  tft.print(ok ? "OK" : "LOST");
}

void uiSetTds(float v) {
  tft.fillRect(40, 58, 120, 10, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(40, 58);
  tft.print(v, 2);
}

void uiSetTurb(float v) {
  tft.fillRect(40, 74, 120, 10, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(40, 74);
  tft.print(v, 2);
}

void uiSetRssi(int r) {
  tft.fillRect(40, 90, 120, 10, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(40, 90);
  tft.print(r);
}

/* ===================== SETUP ===================== */
void setup() {
  Serial.begin(SERIAL_BAUD);

  pinMode(LORA_SS, OUTPUT);
  digitalWrite(LORA_SS, HIGH);

  radioHardResetPulse();
  while (!radioBegin()) delay(250);

  calibrateCenters();

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  drawStaticUI();
  uiSetSpeed(0);
  uiSetDir('C');
  uiSetLink(false);
  uiSetTds(0.0f);
  uiSetTurb(0.0f);
  uiSetRssi(0);

  lastSendMs   = millis();
  lastChangeMs = millis();
  lastUiMs     = millis();
  lastTeleMs   = millis();

  Serial.println("REMOTE READY: steering hysteresis like first code + TFT + telemetry ACK");
}

/* ===================== LOOP ===================== */
void loop() {
  unsigned long now = millis();

  // poll telemetry anytime (boat can send every 10s)
  pollTelemetryOnce();

  // compute controls
  int potRaw = analogRead(POT_PIN);
  int maxSpeed = map(potRaw, 0, 1023, 0, 100);
  maxSpeed = clampInt(maxSpeed, 0, 100);

  int forwardAxis = analogRead(JOY_FORWARD);
  int steerAxis   = analogRead(JOY_STEER);

  int forwardPct = computeForwardPct(forwardAxis);
  int speed = (forwardPct * maxSpeed) / 100;
  speed = clampInt(speed, 0, 100);

  // STEER FEEL LIKE FIRST CODE:
  // steerDir exists even at speed=0
  char steerDir = computeSteerDirHyst(steerAxis); // C/L/R
  char dir;

  if (speed == 0) {
    dir = steerDir; // allow 0,L / 0,R / 0,C
  } else {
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

  // link / watchdog
  if (now - lastTeleMs > LINK_TIMEOUT_MS) linkOk = false;
  if (now - lastTeleMs > ACK_TIMEOUT_MS) radioRecover();

  // TFT refresh
  if (now - lastUiMs >= TFT_UPDATE_MS) {
    lastUiMs = now;

    if (speed != prevSpeed) { uiSetSpeed(speed); prevSpeed = speed; }
    if (dir != prevDir)     { uiSetDir(dir);     prevDir = dir; }

    if (abs(tds - prevTds) > 0.01f)   { uiSetTds(tds);   prevTds = tds; }
    if (abs(turb - prevTurb) > 0.01f) { uiSetTurb(turb); prevTurb = turb; }

    if (linkOk != prevLink) { uiSetLink(linkOk); prevLink = linkOk; }
    if (lastRssi != prevRssi) { uiSetRssi(lastRssi); prevRssi = lastRssi; }
  }
}