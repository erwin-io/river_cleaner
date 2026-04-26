/*boat.ino*/
/*
  RC BOAT (LoRa RX) - 2 ESC + 2 servos (both same steering)
  Receives: "seq,speed,dir"
  Sends TELEMETRY: "A,seq,tds,turb"

  FULL FIX PACK:
   ✅ Per-side minimum spin + trim (fix mismatch)
   ✅ Throttle slew rate limit (prevents ESC drop/desync)
   ✅ Less aggressive radio recover (no more 2.5s recover jitter)
   ✅ Servo smoothing
   ✅ 2-stage failsafe (HOLD then HARD STOP)
   ✅ Telemetry ACK rate-limited
*/

#include <SPI.h>
#include <LoRa.h>
#include <Servo.h>

/* ===================== LORA PINS ===================== */
static const int LORA_SS   = 10;
static const int LORA_RST  = 9;
static const int LORA_DIO0 = 2;
static const long LORA_FREQ = 433E6;

/* ===================== OUTPUT PINS ===================== */
static const int ESC_L_PIN  = 4;
static const int ESC_R_PIN  = 3;
static const int SERVO1_PIN = 5;
static const int SERVO2_PIN = 6;

/* ===================== SENSOR PINS ===================== */
static const int TDS_PIN  = A0;
static const int TURB_PIN = A1;

/* ===================== ADC / SENSOR TUNING ===================== */
static const float ADC_REF_V = 5.0f;
static const int   ADC_MAX   = 1023;
static const int   SENSOR_AVG_N = 20;

/* ===================== TELEMETRY TIMING ===================== */
static const unsigned long TELEMETRY_INTERVAL_MS = 10000;
static const bool SEND_TELEMETRY_ON_EACH_CMD = true;
static const unsigned long TEL_MIN_GAP_MS = 150;

/* ===================== ESC RANGE ===================== */
static const int RAW_MIN_US = 1000;
static const int RAW_MAX_US = 2000;

/*
  Per-side spin-min:
  - If LEFT starts earlier than RIGHT, raise RIGHT spin-min a little.
  - Typical: 1150-1250 depending on ESC/motor.
*/
static int SPIN_MIN_US_L = 1150;
static int SPIN_MIN_US_R = 1150;

/* Per-side trims (fine adjust after calibration) */
static int TRIM_L_US = 0;
static int TRIM_R_US = 0;

/*
  Slew rate limit (prevents sudden throttle jumps that can desync one ESC)
  STEP_US: change per tick
  STEP_MS: tick interval
*/
static const int STEP_US = 6;
static const int STEP_MS = 8;

/* Extra safety: cap max throttle rise per second */
static const int MAX_RISE_US_PER_TICK = 8;   // limit acceleration
static const int MAX_FALL_US_PER_TICK = 12;  // allow faster decel

static const int KEEPALIVE_MS = 20;

/* ===================== SERVO ANGLES ===================== */
static const int SERVO_LEFT   = 25;
static const int SERVO_CENTER = 90;
static const int SERVO_RIGHT  = 145;

/* Servo smoothing */
static const int SERVO_STEP_DEG = 2;
static const int SERVO_STEP_MS  = 15;

/* ===================== FAILSAFE + RECOVER ===================== */
static const unsigned long HOLD_MS      = 1200;
static const unsigned long HARD_STOP_MS = 3500;

/*
  IMPORTANT CHANGE:
  Your old RADIO_RECOVER_MS=2500 caused frequent recover loops,
  which can make throttle jitter / radio congestion.

  Now: only recover AFTER hard stop, and only if silence persists.
*/
static const unsigned long RADIO_RECOVER_MS = 9000;

unsigned long lastPacketMs = 0;

/* ===================== TURBIDITY CALIBRATION ===================== */
static const float TURB_CLEAR_V        = 4.10f; // change after measuring
static const float TURB_TARGET_CLEAR_V = 4.20f;

/* ===================== OBJECTS ===================== */
Servo escL, escR;
Servo servo1, servo2;

/* ESC state */
int currentUsL = RAW_MIN_US;
int currentUsR = RAW_MIN_US;
int targetUsL  = RAW_MIN_US;
int targetUsR  = RAW_MIN_US;

/* Servo state */
int targetServo  = SERVO_CENTER;
int currentServo = SERVO_CENTER;

unsigned long lastRampMs = 0;
unsigned long lastKeepAlive = 0;
unsigned long lastServoStepMs = 0;

/* Telemetry state */
unsigned long lastTelemetryMs = 0;
unsigned long lastTelemetryTxMs = 0;

uint16_t lastSeqSeen = 0;
int lastSpeedSeen = 0;
char lastDirSeen = 'C';
bool haveCommand = false;

/* Loss state */
bool holding = false;
bool hardStopped = false;

/* ===================== HELPERS ===================== */
static inline int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float readAnalogVoltageAvg(int pin) {
  long sum = 0;
  for (int i = 0; i < SENSOR_AVG_N; i++) {
    sum += analogRead(pin);
    delayMicroseconds(800);
  }
  float adc = (float)sum / (float)SENSOR_AVG_N;
  return (adc * ADC_REF_V) / (float)ADC_MAX;
}

float readTdsValue() { return readAnalogVoltageAvg(TDS_PIN); }

float readTurbidityNTU() {
  long sum = 0;
  for (int i = 0; i < SENSOR_AVG_N; i++) {
    sum += analogRead(TURB_PIN);
    delayMicroseconds(800);
  }
  float adc = (float)sum / (float)SENSOR_AVG_N;
  float v = (adc * ADC_REF_V) / (float)ADC_MAX;

  float vAdj = v + (TURB_TARGET_CLEAR_V - TURB_CLEAR_V);
  if (vAdj < 0.0f) vAdj = 0.0f;
  if (vAdj > 4.5f) vAdj = 4.5f;

  float ntu = -1120.4f * vAdj * vAdj + 5742.3f * vAdj - 4352.9f;
  if (ntu < 0) ntu = 0;
  if (ntu > 5000) ntu = 5000;

  static unsigned long lastPrint = 0;
  unsigned long now = millis();
  if (now - lastPrint > 1000) {
    lastPrint = now;
    Serial.print("TURB_V="); Serial.print(v, 3);
    Serial.print(" Vadj="); Serial.print(vAdj, 3);
    Serial.print(" NTU="); Serial.println(ntu, 1);
  }
  return ntu;
}

/* ===================== ESC MAPPING (PER SIDE) ===================== */
int percentToUsMappedSide(int pct, int spinMinUs) {
  pct = clampInt(pct, 0, 100);
  if (pct == 0) return RAW_MIN_US;

  long span = (long)RAW_MAX_US - (long)spinMinUs;
  long us = (long)spinMinUs + (span * (pct - 1)) / 99;
  return clampInt((int)us, RAW_MIN_US, RAW_MAX_US);
}

void writeEscUs(int usL, int usR) {
  int l = clampInt(usL + TRIM_L_US, RAW_MIN_US, RAW_MAX_US);
  int r = clampInt(usR + TRIM_R_US, RAW_MIN_US, RAW_MAX_US);
  escL.writeMicroseconds(l);
  escR.writeMicroseconds(r);
}

void writeBothServos(int angle) {
  angle = clampInt(angle, 0, 180);
  servo1.write(angle);
  servo2.write(angle);
}

/* Smooth servo update */
void servoTick(unsigned long now) {
  if (now - lastServoStepMs < SERVO_STEP_MS) return;
  lastServoStepMs = now;

  if (currentServo < targetServo) {
    currentServo += SERVO_STEP_DEG;
    if (currentServo > targetServo) currentServo = targetServo;
    writeBothServos(currentServo);
  } else if (currentServo > targetServo) {
    currentServo -= SERVO_STEP_DEG;
    if (currentServo < targetServo) currentServo = targetServo;
    writeBothServos(currentServo);
  }
}

/* ===================== RADIO ===================== */
void radioHardResetPulse() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);  delay(20);
  digitalWrite(LORA_RST, HIGH); delay(20);
}

bool radioBegin() {
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa begin failed!");
    return false;
  }
  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  LoRa.idle();
  LoRa.receive();

  Serial.println("Boat LoRa RX ready.");
  return true;
}

void radioRecover() {
  Serial.println("RADIO RECOVER: resetting SX1278...");
  LoRa.end();
  radioHardResetPulse();
  delay(60);
  while (!radioBegin()) delay(250);
  lastPacketMs = millis();
}

/* ===================== PACKET PARSER ===================== */
bool parsePacket(const String &s, uint16_t &seqOut, int &speedOut, char &dirOut) {
  int c1 = s.indexOf(',');
  if (c1 < 0) return false;
  int c2 = s.indexOf(',', c1 + 1);
  if (c2 < 0) return false;

  String seqStr = s.substring(0, c1);
  String spdStr = s.substring(c1 + 1, c2);
  String dirStr = s.substring(c2 + 1);

  seqStr.trim(); spdStr.trim(); dirStr.trim();
  if (dirStr.length() < 1) return false;

  uint16_t seq = (uint16_t)seqStr.toInt();
  int spd = spdStr.toInt();
  char d = dirStr.charAt(0);

  if (spd < 0 || spd > 100) return false;
  if (!(d == 'F' || d == 'L' || d == 'R' || d == 'C')) return false;

  seqOut = seq;
  speedOut = spd;
  dirOut = d;
  return true;
}

/* ===================== TELEMETRY SEND ===================== */
void sendTelemetry(uint16_t seq, float tds, float turb) {
  char tdsBuf[16];
  char turbBuf[16];
  dtostrf(tds, 0, 2, tdsBuf);
  dtostrf(turb, 0, 2, turbBuf);

  char pkt[64];
  snprintf(pkt, sizeof(pkt), "A,%u,%s,%s", (unsigned)seq, tdsBuf, turbBuf);

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(pkt);
  LoRa.endPacket();
  LoRa.idle();
  LoRa.receive();
}

/* ===================== APPLY COMMAND ===================== */
void applyCommand(int speed, char dir) {
  if (dir == 'L') targetServo = SERVO_LEFT;
  else if (dir == 'R') targetServo = SERVO_RIGHT;
  else targetServo = SERVO_CENTER;

  // BOTH ESC same speed command, but mapped with per-side spin-min
  targetUsL = percentToUsMappedSide(speed, SPIN_MIN_US_L);
  targetUsR = percentToUsMappedSide(speed, SPIN_MIN_US_R);
}

/* ===================== SETUP ===================== */
void setup() {
  Serial.begin(115200);

  escL.attach(ESC_L_PIN);
  escR.attach(ESC_R_PIN);
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);

  pinMode(TDS_PIN, INPUT);
  pinMode(TURB_PIN, INPUT);

  // ARM ESCs
  writeEscUs(RAW_MIN_US, RAW_MIN_US);
  currentUsL = currentUsR = RAW_MIN_US;
  targetUsL  = targetUsR  = RAW_MIN_US;

  currentServo = targetServo = SERVO_CENTER;
  writeBothServos(SERVO_CENTER);

  Serial.println("Arming ESC... keep throttle at zero.");
  delay(3000);

  radioHardResetPulse();
  while (!radioBegin()) delay(250);

  lastPacketMs = millis();
  lastTelemetryMs = millis();
  lastTelemetryTxMs = 0;

  Serial.println("READY.");
  Serial.println("TIP: If motors mismatch, adjust SPIN_MIN_US_L / SPIN_MIN_US_R or TRIM_*.");
}

/* ===================== LOOP ===================== */
void loop() {
  unsigned long now = millis();

  // ---- 1) Receive latest command ----
  bool got = false;
  uint16_t rxSeq = 0;
  int rxSpeed = 0;
  char rxDir = 'C';

  while (LoRa.parsePacket() > 0) {
    String rx = "";
    while (LoRa.available()) rx += (char)LoRa.read();
    rx.trim();

    uint16_t s; int spd; char dir;
    if (parsePacket(rx, s, spd, dir)) {
      got = true;
      rxSeq = s;
      rxSpeed = spd;
      rxDir = dir;
    }
  }

  if (got) {
    lastPacketMs = now;
    holding = false;
    hardStopped = false;

    haveCommand = true;
    lastSeqSeen = rxSeq;
    lastSpeedSeen = rxSpeed;
    lastDirSeen = rxDir;

    applyCommand(rxSpeed, rxDir);

    // Telemetry ACK (rate-limited)
    if (SEND_TELEMETRY_ON_EACH_CMD && (now - lastTelemetryTxMs >= TEL_MIN_GAP_MS)) {
      float t = readTdsValue();
      float u = readTurbidityNTU();
      sendTelemetry(lastSeqSeen, t, u);
      lastTelemetryTxMs = now;
      lastTelemetryMs = now;
    }
  }

  // ---- 2) Telemetry every 10s ----
  if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    float t = readTdsValue();
    float u = readTurbidityNTU();
    uint16_t seqToUse = haveCommand ? lastSeqSeen : 0;
    sendTelemetry(seqToUse, t, u);
    lastTelemetryMs = now;
    lastTelemetryTxMs = now;
  }

  // ---- 3) Link loss behavior ----
  unsigned long age = now - lastPacketMs;

  if (!holding && age > HOLD_MS) {
    holding = true;
    Serial.println("LINK GAP: HOLD last throttle");
  }

  if (!hardStopped && age > HARD_STOP_MS) {
    hardStopped = true;
    applyCommand(0, 'C');
    Serial.println("LINK LOST: HARD STOP");
  }

  // ---- 4) Radio recover only after long silence ----
  if (age > RADIO_RECOVER_MS) {
    radioRecover();
  }

  // ---- 5) Servo smoothing tick ----
  servoTick(now);

  // ---- 6) ESC ramp tick (with slew limits) ----
  if (now - lastRampMs >= STEP_MS) {
    lastRampMs = now;

    // LEFT
    int diffL = targetUsL - currentUsL;
    if (diffL > 0) {
      int step = clampInt(diffL, 0, MAX_RISE_US_PER_TICK);
      currentUsL += step;
    } else if (diffL < 0) {
      int step = clampInt(-diffL, 0, MAX_FALL_US_PER_TICK);
      currentUsL -= step;
    }

    // RIGHT
    int diffR = targetUsR - currentUsR;
    if (diffR > 0) {
      int step = clampInt(diffR, 0, MAX_RISE_US_PER_TICK);
      currentUsR += step;
    } else if (diffR < 0) {
      int step = clampInt(-diffR, 0, MAX_FALL_US_PER_TICK);
      currentUsR -= step;
    }

    writeEscUs(currentUsL, currentUsR);
  }

  // ESC keepalive
  if (now - lastKeepAlive >= KEEPALIVE_MS) {
    writeEscUs(currentUsL, currentUsR);
    lastKeepAlive = now;
  }

  // ---- 7) Light diagnostics every 1s ----
  static unsigned long lastDiag = 0;
  if (now - lastDiag >= 1000) {
    lastDiag = now;
    Serial.print("CMD spd="); Serial.print(lastSpeedSeen);
    Serial.print(" dir="); Serial.print(lastDirSeen);
    Serial.print(" | target L/R="); Serial.print(targetUsL); Serial.print("/"); Serial.print(targetUsR);
    Serial.print(" | cur L/R="); Serial.print(currentUsL); Serial.print("/"); Serial.println(currentUsR);
  }
}