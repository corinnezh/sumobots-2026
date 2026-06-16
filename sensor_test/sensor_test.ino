#include <Wire.h>
#include <Adafruit_VL53L7CX.h>

Adafruit_VL53L7CX sensor;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  if (!sensor.begin(0x29, &Wire)) {
    Serial.println("VL53L7CX not found. Check wiring.");
    while (1) { delay(1000); }
  }

  sensor.setResolution(VL53L7CX_RESOLUTION_4X4);
  sensor.startRanging();
  Serial.println("VL53L7CX ready");
}

void loop() {
  VL53L7CX_ResultsData results;
  if (sensor.isDataReady()) {
    if (sensor.getRangingData(&results)) {
      // Zone 7 is the center of the 4x4 grid
      int16_t dist = results.distance_mm[7];
      Serial.print("Center zone distance: ");
      Serial.print(dist);
      Serial.println(" mm");
    }
  }
  delay(50);
}
