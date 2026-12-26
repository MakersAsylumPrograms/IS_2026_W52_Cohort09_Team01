#include <Wire.h>

#define IMU 0x6B

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  uint8_t lo = Wire.read();
  uint8_t hi = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(21, 22);      // SDA, SCL
  Wire.setClock(100000);

  writeReg(0x12, 0x44);    // steady reads, auto-increment
  writeReg(0x10, 0x64);    // accel: 416 Hz, +/-16 g
  writeReg(0x11, 0x61);    // gyro: 416 Hz, +/-4000 deg/s
  delay(100);
}

void loop() {
  Wire.beginTransmission(IMU);
  Wire.write(0x22);        // first gyro register
  Wire.endTransmission(false);

  if (Wire.requestFrom(IMU, 12) != 12) {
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
  delay(2000);
}
