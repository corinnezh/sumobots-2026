#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ── XSHUT pins — one per sensor ──────────────────────────────
#define XSHUT_FRONT 32
#define XSHUT_LEFT  33
#define XSHUT_RIGHT 25

// ── I2C addresses assigned at boot ───────────────────────────
#define ADDR_FRONT 0x52
#define ADDR_LEFT  0x54
#define ADDR_RIGHT 0x56

// ── BLE UUIDs (must match ble_control.html) ───────────────────
#define SERVICE_UUID "19b10000-e8f2-537e-4f6c-d104768a1214"
#define FRONT_UUID   "19b10001-e8f2-537e-4f6c-d104768a1214"
#define LEFT_UUID    "19b10003-e8f2-537e-4f6c-d104768a1214"
#define RIGHT_UUID   "19b10004-e8f2-537e-4f6c-d104768a1214"

SparkFun_VL53L5CX sensors[3];
VL53L5CX_ResultsData results;

BLECharacteristic* bleChars[3];
bool clientConnected = false;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*)    override { clientConnected = true;  Serial.println("BLE client connected");    }
  void onDisconnect(BLEServer*) override {
    clientConnected = false;
    Serial.println("BLE client disconnected — restarting advertising");
    BLEDevice::startAdvertising();
  }
};

// Enable one sensor, give it a unique address, then leave it on
bool initSensor(int idx, int xshutPin, uint8_t addr) {
  digitalWrite(xshutPin, HIGH);
  delay(10);
  if (!sensors[idx].begin(addr, Wire)) {
    Serial.printf("Sensor %d not found on pin %d\n", idx, xshutPin);
    return false;
  }
  sensors[idx].setResolution(VL53L5CX_RESOLUTION_8X8);
  sensors[idx].startRanging();
  Serial.printf("Sensor %d ready at 0x%02X\n", idx, addr);
  return true;
}

void setup() {
  Serial.begin(115200);

  // Pull all XSHUT low so only one sensor is on at a time during init
  pinMode(XSHUT_FRONT, OUTPUT); digitalWrite(XSHUT_FRONT, LOW);
  pinMode(XSHUT_LEFT,  OUTPUT); digitalWrite(XSHUT_LEFT,  LOW);
  pinMode(XSHUT_RIGHT, OUTPUT); digitalWrite(XSHUT_RIGHT, LOW);
  delay(10);

  Wire.begin();
  Wire.setClock(400000);

  initSensor(0, XSHUT_FRONT, ADDR_FRONT);
  initSensor(1, XSHUT_LEFT,  ADDR_LEFT);
  initSensor(2, XSHUT_RIGHT, ADDR_RIGHT);

  // ── BLE setup ─────────────────────────────────────────────
  BLEDevice::init("SUMOBOT");
  BLEServer*  server  = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);

  const char* uuids[3] = { FRONT_UUID, LEFT_UUID, RIGHT_UUID };
  for (int i = 0; i < 3; i++) {
    bleChars[i] = service->createCharacteristic(uuids[i], BLECharacteristic::PROPERTY_NOTIFY);
    bleChars[i]->addDescriptor(new BLE2902());
  }

  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising as SUMOBOT");
}

void loop() {
  for (int s = 0; s < 3; s++) {
    if (!sensors[s].isDataReady()) continue;
    if (!sensors[s].getRangingData(&results)) continue;

    // Pack 64 uint16 LE values into 128 bytes
    uint8_t buf[128];
    uint16_t* words = reinterpret_cast<uint16_t*>(buf);
    for (int i = 0; i < 64; i++) {
      int16_t mm = results.distance_mm[i];
      words[i] = (mm > 0) ? (uint16_t)mm : 0;
    }

    if (clientConnected) {
      bleChars[s]->setValue(buf, 128);
      bleChars[s]->notify();
    }
  }
}
