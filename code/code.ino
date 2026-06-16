#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Adafruit_VL53L7CX.h>

#define XSHUT_FRONT 32

#define ADDR_FRONT 0x29

// ── BLE UUIDs (must match ble_control.html) ───────────────────
#define SERVICE_UUID "19b10000-e8f2-537e-4f6c-d104768a1214"
#define FRONT_UUID   "19b10001-e8f2-537e-4f6c-d104768a1214"

Adafruit_VL53L7CX sensor;

VL53L7CX_ResultsData results;

BLECharacteristic* bleChar;
bool clientConnected = false;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*)    override { clientConnected = true;  Serial.println("BLE client connected");    }
  void onDisconnect(BLEServer*) override {
    clientConnected = false;
    Serial.println("BLE client disconnected — restarting advertising");
    BLEDevice::startAdvertising();
  }
};

bool initSensor(int xshutPin, uint8_t addr) {
  digitalWrite(xshutPin, HIGH);
  delay(10);
  if (!sensor.begin(addr, &Wire)) {
    Serial.printf("Sensor not found on pin %d\n", xshutPin);
    return false;
  }
  sensor.setResolution(VL53L7CX_RESOLUTION_4X4);
  sensor.startRanging();
  Serial.printf("Sensor ready at 0x%02X\n", addr);
  return true;
}

void setup() {
  Serial.begin(115200);

  // ── BLE setup first so device is discoverable during sensor init ──
  BLEDevice::init("SUMOBOT");
  BLEServer*  server  = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);

  bleChar = service->createCharacteristic(FRONT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  bleChar->addDescriptor(new BLE2902());

  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising as SUMOBOT");

  // ── Sensor init (VL53L7CX firmware upload takes ~20s) ─────────
  pinMode(XSHUT_FRONT, OUTPUT); digitalWrite(XSHUT_FRONT, LOW);
  delay(10);

  Wire.begin();
  Wire.setClock(400000);

  initSensor(XSHUT_FRONT, ADDR_FRONT);
}

void loop() {
  if (!sensor.isDataReady()) return;
  if (!sensor.getRangingData(&results)) return;

  // Pack 16 uint16 LE values into 32 bytes (4x4 grid)
  uint8_t buf[32];
  uint16_t* words = reinterpret_cast<uint16_t*>(buf);
  for (int i = 0; i < 16; i++) {
    int16_t mm = results.distance_mm[i];
    words[i] = (mm > 0) ? (uint16_t)mm : 0;
  }

  if (clientConnected) {
    bleChar->setValue(buf, 32);
    bleChar->notify();
  }
}
