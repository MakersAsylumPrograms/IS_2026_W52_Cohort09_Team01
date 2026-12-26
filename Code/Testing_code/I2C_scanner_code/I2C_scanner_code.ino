/*
  I2C scanner - ESP32
  Lists the address of every I2C device it can see. Use it when a sensor is "not found".

  Wiring: SDA -> GPIO 21, SCL -> GPIO 22, plus 3V3 and GND
  Serial Monitor: 115200 baud.

  Addresses to expect:
    0x68 (or 0x69)  MPU6050
    0x6B (or 0x6A)  7Semi 6-axis IMU
    0x7E            I3C broadcast address, answered by some IMUs. Ignore it.
*/

#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA_PIN, SCL_PIN);
}

void loop() {
  Serial.println("Scanning...");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("Device at 0x%02X\n", a);
      found++;
    }
  }
  if (found == 0) Serial.println("Nothing found: check power, SDA, SCL");
  delay(3000);
}
