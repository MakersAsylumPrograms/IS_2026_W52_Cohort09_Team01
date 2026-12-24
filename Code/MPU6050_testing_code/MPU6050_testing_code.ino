/*
  MPU6050 accelerometer + gyro test - ESP32 (no extra library needed)

  Wiring:
    VCC -> 3V3     GND -> GND
    SDA -> GPIO 21 SCL -> GPIO 22
    AD0 -> GND (address 0x68)

  Serial Monitor: 115200 baud.
  Lying flat: az is near 1 g, ax and ay near 0, gyro near 0.
*/

#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define MPU 0x68

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {  // high byte first
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Wire.beginTransmission(MPU);
  while (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not found, check wiring");
    delay(1000);
    Wire.beginTransmission(MPU);
  }
  Serial.println("MPU6050 found");

  writeReg(0x6B, 0x00);  // wake up
  delay(100);
  writeReg(0x1B, 0x18);  // gyro range: +/-2000 deg/s
  writeReg(0x1C, 0x18);  // accel range: +/-16 g
}

void loop() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);  // first data register
  Wire.endTransmission(false);

  if (Wire.requestFrom(MPU, 14) != 14) {
    Serial.println("Read failed");
    delay(500);
    return;
  }

  float ax = read16() / 2048.0;  // g
  float ay = read16() / 2048.0;
  float az = read16() / 2048.0;
  read16();                      // skip temperature
  float gx = read16() / 16.4;    // deg/s
  float gy = read16() / 16.4;
  float gz = read16() / 16.4;

  Serial.printf("ax:%.2f ay:%.2f az:%.2f gx:%.1f gy:%.1f gz:%.1f\n",
                ax, ay, az, gx, gy, gz);
  delay(50);
}
