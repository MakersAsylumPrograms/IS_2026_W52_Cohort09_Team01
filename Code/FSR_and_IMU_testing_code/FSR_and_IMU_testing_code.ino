// Tests all 8 FSRs and the IMU. Board: ESP32 Dev Module. Serial Monitor: 115200
#include <Wire.h>

const int fsrPin[8] = {36, 39, 34, 35, 32, 33, 25, 26};   // SP, SN, G34, G35, G32, G33, G25, G26
const int PRESSED = 800;      // reading that counts as pressed
int imuAddr = 0;              // 0 = not found

void writeReg(int reg, int val) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  int lo = Wire.read();
  int hi = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

void findIMU() {
  imuAddr = 0;
  for (int addr = 0x6A; addr <= 0x6B; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    Wire.beginTransmission(addr);
    Wire.write(0x0F);                       // chip ID
    Wire.endTransmission(false);
    if (Wire.requestFrom(addr, 1) != 1) continue;
    int id = Wire.read();
    Serial.printf("IMU found: address 0x%02X, chip ID 0x%02X\n", addr, id);
    if (id != 0x6B) {
      Serial.println("Unexpected chip ID, check the IMU wires");
      return;
    }
    imuAddr = addr;
    writeReg(0x12, 0x44);
    writeReg(0x10, 0x64);                   // accel +/-16 g
    writeReg(0x11, 0x61);                   // gyro +/-4000 deg/s
    delay(100);
    return;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nSENSOR TEST");
  pinMode(19, OUTPUT);
  digitalWrite(19, HIGH);                   // IMU SDO
  pinMode(18, OUTPUT);
  digitalWrite(18, HIGH);                   // IMU CS
  delay(50);
  analogReadResolution(12);
  Wire.begin(21, 22);                       // SDA, SCL
  Wire.setClock(100000);
  findIMU();
}

void loop() {
  // Force sensors
  Serial.print("FSR ");
  String pressed = "";
  for (int i = 0; i < 8; i++) {
    int value = analogRead(fsrPin[i]);
    Serial.printf("%d:%-5d", i + 1, value);
    if (value > PRESSED) pressed += " " + String(i + 1);
  }

  // IMU
  if (imuAddr == 0) {
    Serial.print("| IMU NOT FOUND ");
    findIMU();
  } else {
    Wire.beginTransmission(imuAddr);
    Wire.write(0x22);
    Wire.endTransmission(false);
    if (Wire.requestFrom(imuAddr, 12) == 12) {
      float gx = read16() * 0.140, gy = read16() * 0.140, gz = read16() * 0.140;
      float ax = read16() * 0.000488, ay = read16() * 0.000488, az = read16() * 0.000488;
      Serial.printf("| turn %4.0f deg/s | gravity %.2f g ",
                    sqrt(gx * gx + gy * gy + gz * gz), sqrt(ax * ax + ay * ay + az * az));
    } else {
      Serial.print("| IMU LOST ");
      imuAddr = 0;
    }
  }

  if (pressed.length() > 0) Serial.print("| PRESSED:" + pressed);
  Serial.println();
  delay(300);
}
