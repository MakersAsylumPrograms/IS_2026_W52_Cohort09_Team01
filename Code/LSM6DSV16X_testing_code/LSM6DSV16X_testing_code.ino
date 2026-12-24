/*
  LSM6DSV16X accelerometer + gyro test - ESP32 (no extra library needed)

  For a board that really carries an LSM6DSV16X (chip ID 0x70).
  Our 7Semi board reports chip ID 0x6B instead, so use 7semi_IMU_testing_code for it.
  With that board, this sketch just keeps printing the scan result.

  Wiring:
    3V3 -> 3V3     GND -> GND
    SDA -> GPIO 21 SCL -> GPIO 22

  Serial Monitor: 115200 baud.
*/

#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22
uint8_t imu = 0;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imu);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t readID(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x0F);  // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return 0;
  return Wire.read();
}

void scan() {
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("Device at 0x%02X, ID 0x%02X\n", a, readID(a));
      found++;
    }
  }
  if (found == 0) Serial.println("Nothing found: check power, SDA, SCL");
}

int16_t read16() {  // low byte first, unlike the MPU6050
  uint8_t lo = Wire.read();
  uint8_t hi = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);  // slower, kinder to long jumpers

  while (imu == 0) {
    if (readID(0x6B) == 0x70) imu = 0x6B;
    else if (readID(0x6A) == 0x70) imu = 0x6A;
    else { scan(); delay(2000); }
  }
  Serial.printf("LSM6DSV16X found at 0x%02X\n", imu);

  writeReg(0x12, 0x44);  // steady reads, auto-increment
  writeReg(0x15, 0x0C);  // gyro range: +/-4000 deg/s
  writeReg(0x17, 0x03);  // accel range: +/-16 g
  writeReg(0x10, 0x08);  // accel on, 480 Hz
  writeReg(0x11, 0x08);  // gyro on, 480 Hz
  delay(100);
}

void loop() {
  Wire.beginTransmission(imu);
  Wire.write(0x22);  // first gyro register
  Wire.endTransmission(false);

  if (Wire.requestFrom(imu, (uint8_t)12) != 12) {
    Serial.println("Read failed");
    delay(500);
    return;
  }

  float gx = read16() * 0.140;     // deg/s
  float gy = read16() * 0.140;
  float gz = read16() * 0.140;
  float ax = read16() * 0.000488;  // g
  float ay = read16() * 0.000488;
  float az = read16() * 0.000488;

  Serial.printf("ax:%.2f ay:%.2f az:%.2f gx:%.1f gy:%.1f gz:%.1f\n",
                ax, ay, az, gx, gy, gz);
  delay(50);
}
