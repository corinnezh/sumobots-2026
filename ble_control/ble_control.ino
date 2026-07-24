#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Adafruit_VL53L5CX.h>

// ── ToF sensor XSHUT pins ───────────────────────────────────────
#define XSHUT_FRONT 17
#define XSHUT_LEFT  18
#define XSHUT_RIGHT 16

#define SDA_PIN 21
#define SCL_PIN 22

// None of these may be 0x29 — every VL53L5CX boots at 0x29, so 0x29 has to
// stay free as the handshake address, and each sensor gets moved off it
// immediately after begin() succeeds. Leaving one parked at 0x29 causes an
// address collision as soon as the next sensor powers up.
#define ADDR_FRONT 0x30
#define ADDR_LEFT  0x31
#define ADDR_RIGHT 0x32

// ── Motor pins ──────────────────────────────────────────────────
#define MOTOR_L_PWM 27
#define MOTOR_L_DIR 26
#define MOTOR_R_PWM 13
#define MOTOR_R_DIR 14

#define PWM_FREQ 20000   // 20kHz, above audible range
#define PWM_RES  8       // 8-bit duty (0-255)

// ── BLE UUIDs — these MUST match the dashboard ──────────────────
#define SERVICE_UUID "19b10000-e8f2-537e-4f6c-d104768a1214"
#define FRONT_UUID   "19b10001-e8f2-537e-4f6c-d104768a1214"
#define LEFT_UUID    "19b10003-e8f2-537e-4f6c-d104768a1214"
#define RIGHT_UUID   "19b10004-e8f2-537e-4f6c-d104768a1214"
#define IR_UUID      "19b10005-e8f2-537e-4f6c-d104768a1214"
// Moved off 0x...0004, which the dashboard now uses for the right sensor.
#define MOTOR_UUID   "19b10006-e8f2-537e-4f6c-d104768a1214"

Adafruit_VL53L5CX sensorFront;
Adafruit_VL53L5CX sensorLeft;
Adafruit_VL53L5CX sensorRight;

VL53L5CX_ResultsData resultsFront;
VL53L5CX_ResultsData resultsLeft;
VL53L5CX_ResultsData resultsRight;

BLECharacteristic* charFront = nullptr;
BLECharacteristic* charLeft  = nullptr;
BLECharacteristic* charRight = nullptr;
BLECharacteristic* charIR    = nullptr;
BLECharacteristic* charMotor = nullptr;

bool clientConnected = false;

// ── BLE server callbacks ────────────────────────────────────────
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    clientConnected = true;
    Serial.println("BLE client connected");
  }
  void onDisconnect(BLEServer*) override {
    clientConnected = false;
    Serial.println("BLE client disconnected - restarting advertising");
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

// Expects a 2-byte BLE write: [leftSpeed, rightSpeed], each signed -100..100
class MotorCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = c->getValue();
    if (v.length() < 2) return;
    int8_t left  = (int8_t)v[0];
    int8_t right = (int8_t)v[1];
    setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, left);
    setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, right);
  }
};

void setupMotors() {
  pinMode(MOTOR_L_DIR, OUTPUT);
  pinMode(MOTOR_R_DIR, OUTPUT);

  ledcAttach(MOTOR_L_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_R_PWM, PWM_FREQ, PWM_RES);

  setMotorSpeed(MOTOR_L_DIR, MOTOR_L_PWM, 0);
  setMotorSpeed(MOTOR_R_DIR, MOTOR_R_PWM, 0);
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
bool initSensorRobust(Adafruit_VL53L5CX &sensor, int xshutPin, uint8_t addr,
                      int maxAttempts = 8) {
  for (int attempt = 1; attempt <= maxAttempts; attempt++) {
    Serial.printf("  [pin %d] attempt %d... ", xshutPin, attempt);

    digitalWrite(xshutPin, LOW);
    delay(20);
    digitalWrite(xshutPin, HIGH);
    delay(20);  // sensor boot time

    // begin() must target 0x29 here: that's the address the sensor answers
    // at right after boot, before reassignment below.
    if (sensor.begin(0x29, &Wire)) {
      Serial.println("boot OK at 0x29");

      if (!sensor.setAddress(addr)) {
        Serial.println("    address change FAILED");
        return false;
      }
      Serial.printf("    re-addressed to 0x%02X\n", addr);

      sensor.setResolution(VL53L5CX_RESOLUTION_4X4);
      sensor.startRanging();
      return true;
    }
    Serial.println("failed");
    delay(200 + attempt * 100);  // gradually longer backoff
  }
  return false;
}

// Pack 16 uint16 LE values into 32 bytes (4x4 grid) — matches the
// dashboard's parseSensorData(), which expects exactly 32 bytes.
void packResults(VL53L5CX_ResultsData &results, uint8_t* buf) {
  uint16_t* words = reinterpret_cast<uint16_t*>(buf);
  for (int i = 0; i < 16; i++) {
    int16_t mm = results.distance_mm[i];
    words[i] = (mm > 0) ? (uint16_t)mm : 0;
  }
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

  BLEService* service = server->createService(SERVICE_UUID);

  charFront = service->createCharacteristic(FRONT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  charFront->addDescriptor(new BLE2902());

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

  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising as SUMOBOT");

  // Hold all XSHUT low, then bring sensors up one at a time
  pinMode(XSHUT_FRONT, OUTPUT); digitalWrite(XSHUT_FRONT, LOW);
  pinMode(XSHUT_LEFT,  OUTPUT); digitalWrite(XSHUT_LEFT,  LOW);
  pinMode(XSHUT_RIGHT, OUTPUT); digitalWrite(XSHUT_RIGHT, LOW);
  delay(10);

  i2cBusRecovery();

  Wire.begin();
  Wire.setClock(400000);

  Serial.println("Bringing up FRONT sensor...");
  if (!initSensorRobust(sensorFront, XSHUT_FRONT, ADDR_FRONT))
    Serial.println("FRONT sensor failed after all attempts.");

  Serial.println("Bringing up LEFT sensor...");
  if (!initSensorRobust(sensorLeft, XSHUT_LEFT, ADDR_LEFT))
    Serial.println("LEFT sensor failed after all attempts.");

  Serial.println("Bringing up RIGHT sensor...");
  if (!initSensorRobust(sensorRight, XSHUT_RIGHT, ADDR_RIGHT))
    Serial.println("RIGHT sensor failed after all attempts.");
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

  if (sensorFront.isDataReady() && sensorFront.getRangingData(&resultsFront)) {
    if (clientConnected) {
      packResults(resultsFront, buf);
      charFront->setValue(buf, 32);
      charFront->notify();
    }
  }

  if (sensorLeft.isDataReady() && sensorLeft.getRangingData(&resultsLeft)) {
    if (clientConnected) {
      packResults(resultsLeft, buf);
      charLeft->setValue(buf, 32);
      charLeft->notify();
    }
  }

  if (sensorRight.isDataReady() && sensorRight.getRangingData(&resultsRight)) {
    if (clientConnected) {
      packResults(resultsRight, buf);
      charRight->setValue(buf, 32);
      charRight->notify();
    }
  }
}