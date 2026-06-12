#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData results;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  if (!sensor.begin()) {
    Serial.println("VL53L5CX not found. Check wiring.");
    while (1);
  }

  sensor.setResolution(VL53L5CX_RESOLUTION_4X4);
  sensor.startRanging();
  Serial.println("VL53L5CX ready");
}

void loop() {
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
