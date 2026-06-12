#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData results;

void setup() {
  Serial.begin(115200);
  pinMode(19, OUTPUT);
  digitalWrite(19, HIGH);
  delay(10);
  Wire.begin();

  if (!sensor.begin()) {
    Serial.println("Sensor not found! Check wiring.");
    while (1);
  }

  sensor.setResolution(4 * 4); // 4x4 zone grid
  sensor.startRanging();
  Serial.println("Sensor ready!");
}

void loop() {
  if (sensor.isDataReady()) {
    sensor.getRangingData(&results);
    // Print the center zone distance
    Serial.print("Distance (mm): ");
    Serial.println(results.distance_mm[7]); // center zone in 4x4 grid
    delay(100);
  }
}