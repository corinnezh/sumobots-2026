#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Adafruit_VL53L7CX.h>
// Using ONE library for all three sensors. ST confirms the VL53L5CX and
// VL53L7CX are the same silicon, differing only in the lens/diffuser (FOV) —
// the driver itself is interchangeable. So the two physical L5s below still
// range with their own (narrower) native FOV; only the addressing code is
// now shared with the L7. This removes the need to split L5/L7 into separate
// translation units entirely.

// ── Enable pins (XSHUT on the L5 breakouts, LPn on the L7 breakout — both
//    are the same "drive HIGH to enable I2C" signal electrically) ─────────
#define EN_LEFT   23   // physical L5
#define EN_RIGHT  4    // physical L5
#define EN_CENTER 16   // physical L7

#define SDA_PIN 21
#define SCL_PIN 22

// L7 is alone on its own bus — set these to its ACTUAL SDA/SCL pins.
#define SDA2_PIN 32
#define SCL2_PIN 33

// None of these may be 0x29 — every sensor boots at 0x29, so 0x29 has to
// stay free as the handshake address; each gets moved off it right after
// begin() succeeds.
#define ADDR_LEFT   0x31
#define ADDR_RIGHT  0x33
#define ADDR_CENTER 0x35

// ── Motor pins ──────────────────────────────────────────────────
#define MOTOR_L_PWM 27
#define MOTOR_L_DIR 26
#define MOTOR_R_PWM 13
#define MOTOR_R_DIR 14

#define PWM_FREQ 20000   // 20kHz, above audible range
#define PWM_RES  8       // 8-bit duty (0-255)

// ── Match / targeting tuning ────────────────────────────────────
#define COUNTDOWN_MS         5000   // mandatory pre-attack delay ("5-second rule")
#define DETECT_THRESHOLD_MM  600    // ignore anything farther than this — TUNE to ring size
#define ATTACK_SPEED         100    // straight-charge speed (%)
#define ATTACK_TURN          35     // inner-wheel speed while curving toward a side target (%)
#define SEARCH_SPEED         70     // pivot speed when no target is visible (%)

// ── BLE UUIDs — these MUST match the dashboard ──────────────────
#define SERVICE_UUID "19b10000-e8f2-537e-4f6c-d104768a1214"
#define CENTER_UUID  "19b10001-e8f2-537e-4f6c-d104768a1214"
#define LEFT_UUID    "19b10003-e8f2-537e-4f6c-d104768a1214"
#define RIGHT_UUID   "19b10004-e8f2-537e-4f6c-d104768a1214"
#define IR_UUID      "19b10005-e8f2-537e-4f6c-d104768a1214"
#define MOTOR_UUID   "19b10006-e8f2-537e-4f6c-d104768a1214"
#define CMD_UUID     "19b10007-e8f2-537e-4f6c-d104768a1214"  // dashboard -> robot: 1=start, 0=stop
#define STATUS_UUID  "19b10008-e8f2-537e-4f6c-d104768a1214"  // robot -> dashboard: match state

Adafruit_VL53L7CX sensorLeft;
Adafruit_VL53L7CX sensorRight;
Adafruit_VL53L7CX sensorCenter;

VL53L7CX_ResultsData resultsLeft;
VL53L7CX_ResultsData resultsRight;
VL53L7CX_ResultsData resultsCenter;

BLECharacteristic* charCenter = nullptr;
BLECharacteristic* charLeft   = nullptr;
BLECharacteristic* charRight  = nullptr;
BLECharacteristic* charIR     = nullptr;
BLECharacteristic* charMotor  = nullptr;
BLECharacteristic* charCmd    = nullptr;
BLECharacteristic* charStatus = nullptr;

bool clientConnected = false;

// ── Match state machine ─────────────────────────────────────────
enum MatchState : uint8_t { STATE_IDLE = 0, STATE_COUNTDOWN = 1, STATE_ATTACK = 2 };
enum Bearing    : uint8_t { BEARING_NONE = 0, BEARING_LEFT = 1, BEARING_FRONT = 2, BEARING_RIGHT = 3 };

volatile MatchState matchState = STATE_IDLE;
uint32_t countdownStartMs = 0;
uint8_t  currentBearing = BEARING_NONE;
uint8_t  lastSeen       = BEARING_FRONT;   // remembered heading for the "lost target" search
uint32_t lastStatusNotify = 0;

// Closest valid distance each sensor saw last frame (mm); 0xFFFF = nothing.
uint16_t minFront = 0xFFFF, minLeft = 0xFFFF, minRight = 0xFFFF;

// Forward declarations — referenced by the BLE command callback below.
void startMatch();
void stopMatch();
void notifyStatus();

// ── BLE server callbacks ────────────────────────────────────────
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    clientConnected = true;
    Serial.println("BLE client connected");
  }
  void onDisconnect(BLEServer*) override {
    clientConnected = false;
    Serial.println("BLE client disconnected - restarting advertising");
    // NOTE: we deliberately do NOT stop the match here. If the laptop drops
    // mid-fight, the robot must keep going. Send CMD=0 (or power-cycle) to stop.
    BLEDevice::startAdvertising();
  }
};

// ── Motor control ───────────────────────────────────────────────
void setMotorSpeed(int dirPin, int pwmPin, int8_t speedPct) {
  bool forward = speedPct >= 0;
  int mag = abs(speedPct);
  if (mag > 100) mag = 100;

  digitalWrite(dirPin, forward ? HIGH : LOW);
  uint32_t duty = map(mag, 0, 100, 0, 255);
  ledcWrite(pwmPin, duty);
}

void stopMotors() {
  setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, 0);
  setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, 0);
}

// Expects a 2-byte BLE write: [leftSpeed, rightSpeed], each signed -100..100.
// Ignored during a match — the autonomous logic owns the motors then.
class MotorCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    if (matchState != STATE_IDLE) return;
    String v = c->getValue();
    if (v.length() < 2) return;
    int8_t left  = (int8_t)v[0];
    int8_t right = (int8_t)v[1];
    setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, left);
    setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, right);
  }
};

// Dashboard writes ONE byte: 1 = start match (begin countdown), 0 = stop / reset.
class CmdCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = c->getValue();
    if (v.length() < 1) return;
    if ((uint8_t)v[0] == 1) startMatch();
    else                    stopMatch();
  }
};

void setupMotors() {
  pinMode(MOTOR_L_DIR, OUTPUT);
  pinMode(MOTOR_R_DIR, OUTPUT);

  ledcAttach(MOTOR_L_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_R_PWM, PWM_FREQ, PWM_RES);

  stopMotors();
}

// ── I2C bus recovery ────────────────────────────────────────────
// Manually clocks SCL to force any stuck device to release SDA, in case a
// previous failed transaction left the bus jammed.
void i2cBusRecovery() {
  pinMode(SDA_PIN, INPUT);
  pinMode(SCL_PIN, OUTPUT);

  for (int i = 0; i < 9; i++) {
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(5);
  }
  pinMode(SCL_PIN, INPUT);
}

// ── Sensor init: power-cycle + retry, then move off 0x29 ─────────
// Works identically for the physical L5s and the physical L7 — same driver,
// same address-change call, same firmware-upload behavior on first begin().
bool initSensorRobust(Adafruit_VL53L7CX &sensor, int enPin, uint8_t addr,
                      TwoWire &bus, bool changeAddress = true,
                      int maxAttempts = 8) {
  for (int attempt = 1; attempt <= maxAttempts; attempt++) {
    Serial.printf("  [pin %d] attempt %d... ", enPin, attempt);

    digitalWrite(enPin, LOW);
    delay(20);
    digitalWrite(enPin, HIGH);
    delay(20);

    if (sensor.begin(0x29, &bus)) {
      Serial.println("boot OK at 0x29");

      if (changeAddress) {
        if (!sensor.setAddress(addr)) {
          Serial.println("    address change FAILED");
          return false;
        }
        Serial.printf("    re-addressed to 0x%02X\n", addr);
      }

      sensor.setResolution(VL53L7CX_RESOLUTION_4X4);
      sensor.startRanging();
      return true;
    }
    Serial.println("failed");
    delay(200 + attempt * 100);
  }
  return false;
}

// Pack 16 uint16 LE values into 32 bytes (4x4 grid) — matches the
// dashboard's parseSensorData(), which expects exactly 32 bytes.
void packResults(VL53L7CX_ResultsData &results, uint8_t* buf) {
  uint16_t* words = reinterpret_cast<uint16_t*>(buf);
  for (int i = 0; i < 16; i++) {
    int16_t mm = results.distance_mm[i];
    words[i] = (mm > 0) ? (uint16_t)mm : 0;
  }
}

// ── Targeting ───────────────────────────────────────────────────
// Smallest valid (>0) distance in a 4x4 frame, or 0xFFFF if the frame is empty.
uint16_t closestValid(VL53L7CX_ResultsData &r) {
  uint16_t best = 0xFFFF;
  for (int i = 0; i < 16; i++) {
    int16_t mm = r.distance_mm[i];
    if (mm > 0 && (uint16_t)mm < best) best = (uint16_t)mm;
  }
  return best;
}

// Which sensor currently sees the nearest opponent (inside DETECT_THRESHOLD_MM)?
uint8_t computeBearing() {
  uint16_t f = (minFront <= DETECT_THRESHOLD_MM) ? minFront : 0xFFFF;
  uint16_t l = (minLeft  <= DETECT_THRESHOLD_MM) ? minLeft  : 0xFFFF;
  uint16_t r = (minRight <= DETECT_THRESHOLD_MM) ? minRight : 0xFFFF;
  if (f == 0xFFFF && l == 0xFFFF && r == 0xFFFF) return BEARING_NONE;
  if (f <= l && f <= r) return BEARING_FRONT;
  if (l <= r)           return BEARING_LEFT;
  return BEARING_RIGHT;
}

void driveAttack(uint8_t bearing) {
  switch (bearing) {
    case BEARING_FRONT:
      setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, ATTACK_SPEED);
      setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, ATTACK_SPEED);
      break;
    case BEARING_LEFT:                       // curve left: ease off the left wheel
      setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, ATTACK_TURN);
      setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, ATTACK_SPEED);
      break;
    case BEARING_RIGHT:                      // curve right: ease off the right wheel
      setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, ATTACK_SPEED);
      setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, ATTACK_TURN);
      break;
    default:                                 // lost it — pivot toward where we last saw it
      // NOTE: this pivot REVERSES one wheel. If your ESCs can't reverse,
      // change the negative value below to 0 for a one-wheel arc instead.
      if (lastSeen == BEARING_LEFT) {
        setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, -SEARCH_SPEED);
        setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM,  SEARCH_SPEED);
      } else {
        setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM,  SEARCH_SPEED);
        setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, -SEARCH_SPEED);
      }
      break;
  }
}

// Robot -> dashboard: [state, remaining_ms_lo, remaining_ms_hi, bearing]
void notifyStatus() {
  if (!clientConnected) return;
  uint32_t remaining = 0;
  if (matchState == STATE_COUNTDOWN) {
    uint32_t el = millis() - countdownStartMs;
    remaining = (el >= COUNTDOWN_MS) ? 0 : (COUNTDOWN_MS - el);
  }
  uint8_t pkt[4] = {
    (uint8_t)matchState,
    (uint8_t)(remaining & 0xFF),
    (uint8_t)((remaining >> 8) & 0xFF),
    currentBearing
  };
  charStatus->setValue(pkt, 4);
  charStatus->notify();
}

void startMatch() {
  stopMotors();
  currentBearing   = BEARING_NONE;
  countdownStartMs = millis();
  matchState       = STATE_COUNTDOWN;
  Serial.println("MATCH: countdown started");
  notifyStatus();
}

void stopMatch() {
  matchState     = STATE_IDLE;
  stopMotors();
  currentBearing = BEARING_NONE;
  Serial.println("MATCH: stopped (idle)");
  notifyStatus();
}

void updateMatch() {
  uint32_t now = millis();
  switch (matchState) {
    case STATE_IDLE:
      break;                                   // motors off; manual BLE control allowed

    case STATE_COUNTDOWN:
      stopMotors();                            // 5-second rule: no movement yet
      currentBearing = computeBearing();       // ...but keep tracking the opponent
      if (currentBearing != BEARING_NONE) lastSeen = currentBearing;
      if (now - countdownStartMs >= COUNTDOWN_MS) {
        matchState = STATE_ATTACK;
        Serial.println("MATCH: ATTACK");
      }
      break;

    case STATE_ATTACK:
      currentBearing = computeBearing();       // keep homing while charging
      if (currentBearing != BEARING_NONE) lastSeen = currentBearing;
      driveAttack(currentBearing);
      break;
  }

  if (now - lastStatusNotify >= 100) {         // push state to the dashboard at 10 Hz
    lastStatusNotify = now;
    notifyStatus();
  }
}

// ── TEMP DEBUG ─────────────────────────────────────────────────
// Prints raw distances once a second per sensor so we can see whether
// isDataReady()/getRangingData() are actually returning true, and what
// values they're returning, independent of BLE/dashboard behavior.
// Remove this whole block (and its three call sites in loop()) once diagnosed.
void debugPrintFrame(const char* label, VL53L7CX_ResultsData &results) {
  static uint32_t lastPrint[3] = {0, 0, 0};
  int idx = (label[0] == 'L') ? 0 : (label[0] == 'R') ? 1 : 2;
  uint32_t now = millis();
  if (now - lastPrint[idx] < 1000) return;
  lastPrint[idx] = now;

  Serial.printf("%s: ", label);
  for (int i = 0; i < 16; i++) {
    Serial.printf("%d ", results.distance_mm[i]);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Motors to a known-off state as early as possible
  setupMotors();

  // BLE first so the device is discoverable during sensor init
  BLEDevice::init("SUMOBOT");
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  // Default numHandles (15) only just covers CENTER/LEFT/RIGHT/IR/MOTOR —
  // adding STATUS+CMD needs 20 total, so the table must be sized explicitly
  // or service->start() silently drops whichever characteristics don't fit.
  BLEService* service = server->createService(BLEUUID(SERVICE_UUID), 30);

  charCenter = service->createCharacteristic(CENTER_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  charCenter->addDescriptor(new BLE2902());

  charLeft = service->createCharacteristic(LEFT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  charLeft->addDescriptor(new BLE2902());

  charRight = service->createCharacteristic(RIGHT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  charRight->addDescriptor(new BLE2902());

  // Declared so the dashboard's IR subscription succeeds. Nothing notifies on
  // it yet — wire up your edge sensors and call notifyIR() below.
  charIR = service->createCharacteristic(IR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  charIR->addDescriptor(new BLE2902());

  charMotor = service->createCharacteristic(MOTOR_UUID, BLECharacteristic::PROPERTY_WRITE);
  charMotor->setCallbacks(new MotorCallbacks());

  // Match status (robot -> dashboard) and command (dashboard -> robot).
  charStatus = service->createCharacteristic(STATUS_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  charStatus->addDescriptor(new BLE2902());

  charCmd = service->createCharacteristic(CMD_UUID, BLECharacteristic::PROPERTY_WRITE);
  charCmd->setCallbacks(new CmdCallbacks());

  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising as SUMOBOT");

  // Hold all three disabled, then bring sensors up one at a time
  pinMode(EN_LEFT,   OUTPUT); digitalWrite(EN_LEFT,   LOW);
  pinMode(EN_RIGHT,  OUTPUT); digitalWrite(EN_RIGHT,  LOW);
  pinMode(EN_CENTER, OUTPUT); digitalWrite(EN_CENTER, LOW);
  delay(10);

  i2cBusRecovery();

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Serial.println("Bringing up LEFT sensor...");
  if (!initSensorRobust(sensorLeft, EN_LEFT, ADDR_LEFT, Wire))
    Serial.println("LEFT sensor failed after all attempts.");

  Serial.println("Bringing up RIGHT sensor...");
  if (!initSensorRobust(sensorRight, EN_RIGHT, ADDR_RIGHT, Wire))
    Serial.println("RIGHT sensor failed after all attempts.");

  Wire1.begin(SDA2_PIN, SCL2_PIN);
  Wire1.setClock(400000);

  Serial.println("Bringing up CENTER sensor...");
  if (!initSensorRobust(sensorCenter, EN_CENTER, 0x29, Wire1, false))
    Serial.println("CENTER sensor failed after all attempts.");
}

// Call this once you have edge sensors wired.
// Dashboard expects one byte: bit0 = left edge detected, bit1 = right edge.
void notifyIR(bool leftEdge, bool rightEdge) {
  if (!clientConnected) return;
  uint8_t b = (leftEdge ? 0x01 : 0x00) | (rightEdge ? 0x02 : 0x00);
  charIR->setValue(&b, 1);
  charIR->notify();
}

void loop() {
  uint8_t buf[32];

  if (sensorCenter.isDataReady() && sensorCenter.getRangingData(&resultsCenter)) {
    debugPrintFrame("CENTER", resultsCenter);   // TEMP DEBUG
    minFront = closestValid(resultsCenter);     // <-- feeds the targeting logic
    if (clientConnected) {
      packResults(resultsCenter, buf);
      charCenter->setValue(buf, 32);
      charCenter->notify();
    }
  }

  if (sensorLeft.isDataReady() && sensorLeft.getRangingData(&resultsLeft)) {
    debugPrintFrame("LEFT", resultsLeft);       // TEMP DEBUG
    minLeft = closestValid(resultsLeft);
    if (clientConnected) {
      packResults(resultsLeft, buf);
      charLeft->setValue(buf, 32);
      charLeft->notify();
    }
  }

  if (sensorRight.isDataReady() && sensorRight.getRangingData(&resultsRight)) {
    debugPrintFrame("RIGHT", resultsRight);     // TEMP DEBUG
    minRight = closestValid(resultsRight);
    if (clientConnected) {
      packResults(resultsRight, buf);
      charRight->setValue(buf, 32);
      charRight->notify();
    }
  }

  // Run the countdown / attack state machine every loop.
  updateMatch();
}
