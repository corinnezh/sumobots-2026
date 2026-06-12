#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

#define SERVICE_UUID "19b10000-e8f2-537e-4f6c-d104768a1214"

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*)    override { Serial.println("Client connected");    }
  void onDisconnect(BLEServer*) override {
    Serial.println("Client disconnected — restarting advertising");
    BLEDevice::startAdvertising();
  }
};

void setup() {
  Serial.begin(115200);

  BLEDevice::init("SUMOBOT");
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);
  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising as SUMOBOT");
}

void loop() {}
