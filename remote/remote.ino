/*
  RC BOAT REMOTE (LoRa TX + ACK watchdog)
  Sends: "seq,speed,dir" (dir = F/L/R/C)
  Expects ACK from boat: "A,seq"

  If no ACK for ACK_TIMEOUT_MS:
    -> HARD reset radio via RST pin
    -> LoRa.end()
    -> LoRa.begin()
*/

#include <SPI.h>
#include <LoRa.h>

/* ===================== INPUT PINS ===================== */
const int POT_PIN     = A0;
const int JOY_FORWARD = A2;
const int JOY_STEER   = A1;

/* ===================== DEADZONES ===================== */
#define DZ_FORWARD 140
#define DZ_STEER   140
#define HYST_STEER 40

/* ===================== LORA PINS (UNO/NANO) ===================== */
static const int LORA_SS   = 10;
static const int LORA_RST  = 9;
static const int LORA_DIO0 = 2;

/* ===================== RADIO ===================== */
static const long LORA_FREQ = 433E6;

/* ===================== TIMING ===================== */
static const unsigned long SEND_PERIOD_MS   = 50;   // keepalive TX (20Hz)
static const unsigned long ACK_LISTEN_MS    = 12;   // window to listen for ACK after TX
static const unsigned long ACK_TIMEOUT_MS   = 2000; // if no ACK, reset radio
static const unsigned long DEBUG_PRINT_MS   = 400;  // slow debug

/* ===================== STATE ===================== */
uint16_t seq = 0;
unsigned long lastSendMs = 0;
unsigned long lastAckMs  = 0;
unsigned long lastDbgMs  = 0;

int centerForward = 512;
int centerSteer   = 512;

char steerState = 'C'; // C/L/R
int lastSpeed = -1;
char lastDir = '?';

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

  Serial.print("Center Forward: "); Serial.println(centerForward);
  Serial.print("Center Steer:   "); Serial.println(centerSteer);
}

char computeSteerDir(int steerRaw) {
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
  return steerState;
}

/* ===================== RADIO INIT/RESET ===================== */
void radioHardResetPulse() {
  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW);
  delay(20);
  digitalWrite(LORA_RST, HIGH);
  delay(20);
}

void radioBegin() {
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa begin failed!");
    // keep trying
    delay(300);
    return;
  }

  LoRa.setSpreadingFactor(9);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  LoRa.idle();
  LoRa.receive();

  Serial.println("LoRa TX ready (with ACK watchdog).");
}

void radioRecover() {
  Serial.println("RADIO RECOVER: resetting SX1278...");
  LoRa.end();
  radioHardResetPulse();
  delay(40);
  radioBegin();
  lastAckMs = millis(); // avoid rapid resets loop
}

/* ===================== ACK RECEIVE ===================== */
bool readAck(uint16_t &ackSeq) {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return false;

  String rx = "";
  while (LoRa.available()) rx += (char)LoRa.read();
  rx.trim();

  // expected "A,seq"
  if (rx.length() < 3) return false;
  if (rx.charAt(0) != 'A') return false;

  int comma = rx.indexOf(',');
  if (comma < 0) return false;

  ackSeq = (uint16_t)rx.substring(comma + 1).toInt();
  return true;
}

void listenForAckWindow() {
  unsigned long t0 = millis();
  LoRa.receive();
  while (millis() - t0 < ACK_LISTEN_MS) {
    uint16_t aseq;
    if (readAck(aseq)) {
      lastAckMs = millis();
      // You can optionally verify aseq == seq (latest)
      break;
    }
  }
  LoRa.idle();
}

void setup() {
  Serial.begin(115200);
  calibrateCenters();

  radioHardResetPulse();
  radioBegin();

  lastAckMs = millis();
}

void loop() {
  // ---- compute controls ----
  int potRaw = analogRead(POT_PIN);
  int maxSpeed = map(potRaw, 0, 1023, 0, 100);
  maxSpeed = clampInt(maxSpeed, 0, 100);

  int forwardAxis = analogRead(JOY_FORWARD);
  int steerAxis   = analogRead(JOY_STEER);

  int forwardPct = 0;
  if (forwardAxis > centerForward + DZ_FORWARD) {
    forwardPct = map(forwardAxis, centerForward + DZ_FORWARD, 1023, 0, 100);
    forwardPct = clampInt(forwardPct, 0, 100);
  }

  int speed = (forwardPct * maxSpeed) / 100;
  speed = clampInt(speed, 0, 100);

  char steerDir = computeSteerDir(steerAxis); // L/R/C
  char dir;

  if (speed == 0) dir = steerDir;
  else {
    if (steerDir == 'L') dir = 'L';
    else if (steerDir == 'R') dir = 'R';
    else dir = 'F';
  }

  // ---- keepalive TX ----
  unsigned long now = millis();
  if (now - lastSendMs >= SEND_PERIOD_MS) {
    seq++;

    char pkt[24];
    snprintf(pkt, sizeof(pkt), "%u,%d,%c", (unsigned)seq, speed, dir);

    LoRa.idle();
    LoRa.beginPacket();
    LoRa.print(pkt);
    LoRa.endPacket();     // send
    LoRa.idle();

    // listen for ACK briefly
    listenForAckWindow();

    lastSendMs = now;
    lastSpeed = speed;
    lastDir = dir;
  }

  // ---- watchdog: if no ACK, recover radio ----
  if (millis() - lastAckMs > ACK_TIMEOUT_MS) {
    radioRecover();
  }

  // ---- slow debug ----
  if (millis() - lastDbgMs > DEBUG_PRINT_MS) {
    lastDbgMs = millis();
    Serial.print("TX seq="); Serial.print(seq);
    Serial.print(" spd="); Serial.print(lastSpeed);
    Serial.print(" dir="); Serial.print(lastDir);
    Serial.print(" | lastAck "); Serial.print(millis() - lastAckMs);
    Serial.println("ms");
  }
}
