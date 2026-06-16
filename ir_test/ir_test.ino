#define IR_PIN 34

#define EDGE_THRESHOLD 2000

void setup() {
  Serial.begin(115200);
}

void loop() {
  int val = analogRead(IR_PIN);
  Serial.printf("%4d  %s\n", val, val > EDGE_THRESHOLD ? "EDGE" : "RING");
  delay(100);
}
