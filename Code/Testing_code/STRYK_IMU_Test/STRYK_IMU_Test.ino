// STRYK - MOTION SENSOR TEST (goes on the BAT, only for testing)
// Board: ESP32 Dev Module.  Serial Monitor: 115200, line ending "New Line".
// Follow what it prints, then send a screenshot of the RESULTS part.
// When you are done, upload the normal bat code again.

#include <Wire.h>

#if !CONFIG_IDF_TARGET_ESP32
#error "This goes on the BAT. Select ESP32 Dev Module and the bat's port."
#endif

const int SDA_PIN = 21, SCL_PIN = 22;
const int CODE_BLADE_AXIS = 1;       // what the bat code uses now
uint8_t imuAddr = 0;
int chipId = 0;
float ax, ay, az;
float offset[3] = {0};

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int readReg(uint8_t reg) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.endTransmission(false);
  if (Wire.requestFrom((int)imuAddr, 1) != 1) return -1;
  return Wire.read();
}

int16_t read16() {
  uint8_t lo = Wire.read();
  uint8_t hi = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool readIMU(float g[3]) {           // turn rates in deg/s, same maths as the bat code
  Wire.beginTransmission(imuAddr);
  Wire.write(0x22);
  Wire.endTransmission(false);
  if (Wire.requestFrom((int)imuAddr, 12) != 12) return false;
  for (int i = 0; i < 3; i++) g[i] = read16() * 0.140 - offset[i];
  ax = read16() * 0.000488;
  ay = read16() * 0.000488;
  az = read16() * 0.000488;
  return true;
}

bool startIMU() {                    // same settings as the bat code
  for (uint8_t addr = 0x6A; addr <= 0x6B; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    imuAddr = addr;
    chipId = readReg(0x0F);
    bool isV16X = chipId == 0x70;
    if (!isV16X && chipId != 0x6B) continue;
    writeReg(0x12, 0x01);
    delay(50);
    writeReg(0x12, 0x44);
    if (isV16X) {
      writeReg(0x15, 0x0C);
      writeReg(0x17, 0x03);
      writeReg(0x10, 0x08);
      writeReg(0x11, 0x08);
    } else {
      writeReg(0x10, 0x64);
      writeReg(0x11, 0x61);
    }
    delay(100);
    return isV16X ? (readReg(0x15) == 0x0C && readReg(0x11) == 0x08) : readReg(0x11) == 0x61;
  }
  return false;
}

void waitForEnter(const char* what) {
  Serial.println();
  Serial.println(what);
  Serial.println(">>> Press Enter to start");
  while (Serial.available()) Serial.read();
  while (!Serial.available()) delay(10);
  delay(50);
  while (Serial.available()) Serial.read();
}

void learnOffset() {                 // what the sensor reads when it is still
  for (int attempt = 0; attempt < 5; attempt++) {
    float sum[3] = {0}, low[3], high[3], g[3];
    for (int i = 0; i < 3; i++) offset[i] = 0;
    int n = 0;
    for (int k = 0; k < 200; k++) {
      if (!readIMU(g)) continue;
      for (int i = 0; i < 3; i++) {
        sum[i] += g[i];
        low[i] = n ? min(low[i], g[i]) : g[i];
        high[i] = n ? max(high[i], g[i]) : g[i];
      }
      n++;
      delay(3);
    }
    bool still = n > 100;
    for (int i = 0; i < 3 && still; i++) if (high[i] - low[i] > 10) still = false;
    if (still) {
      for (int i = 0; i < 3; i++) offset[i] = sum[i] / n;
      return;
    }
    Serial.println("The bat moved. Keep it still...");
  }
}

// Adds up how far the bat turned on each axis. keepSign: back and forth cancels out.
void addTurn(unsigned long ms, bool keepSign, float turned[3], float peak[3], int &reads, int &fails, float &longestGapMs) {
  float g[3];
  for (int i = 0; i < 3; i++) turned[i] = peak[i] = 0;
  reads = fails = 0;
  longestGapMs = 0;
  unsigned long start = millis(), last = micros();
  while (millis() - start < ms) {
    if (!readIMU(g)) { fails++; delay(1); continue; }
    unsigned long t = micros();
    float dt = (t - last) / 1e6;
    last = t;
    longestGapMs = max(longestGapMs, dt * 1000);
    for (int i = 0; i < 3; i++) {
      turned[i] += (keepSign ? g[i] : fabsf(g[i])) * dt;
      peak[i] = max(peak[i], fabsf(g[i]));
    }
    reads++;
    delay(1);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  Serial.println("\n\nSTRYK MOTION SENSOR TEST");
  while (!startIMU()) {
    Serial.printf("Sensor not ready (ID 0x%02X). Check 3V3, GND, SDA=21, SCL=22\n", chipId);
    delay(2000);
  }
  Serial.println("Sensor found.");
}

void loop() {
  float turned[3], peak[3], gap;
  int reads, fails;

  waitForEnter("TEST 1 of 3: TWIST\nHold the handle. You will twist the bat back and forth like a screwdriver.\nPut the bat down and keep it still first.");
  learnOffset();
  Serial.println("Pick it up...");
  delay(2500);
  Serial.println("TWIST NOW (4 seconds)");
  addTurn(4000, false, turned, peak, reads, fails, gap);
  Serial.println("Stop.");
  float tw[3] = {turned[0], turned[1], turned[2]};
  int best = 0;
  for (int i = 1; i < 3; i++) if (tw[i] > tw[best]) best = i;
  float other = 0;
  for (int i = 0; i < 3; i++) if (i != best) other = max(other, tw[i]);
  bool twistClear = tw[best] >= 180 && tw[best] >= other * 2;

  float angle[2][3], total[2];
  for (int n = 0; n < 2; n++) {
    waitForEnter(n == 0 ? "TEST 2 of 3: 90 DEGREE TURN\nLay the bat flat on a table, along one edge. Keep it still."
                        : "Same again: put the bat back along the edge. Keep it still.");
    learnOffset();
    Serial.println("TURN IT EXACTLY 90 DEGREES NOW, flat on the table, then hold still (5 seconds)");
    addTurn(5000, true, angle[n], peak, reads, fails, gap);
    total[n] = sqrtf(angle[n][0] * angle[n][0] + angle[n][1] * angle[n][1] + angle[n][2] * angle[n][2]);
    Serial.printf("Turned %.0f degrees\n", total[n]);
  }

  waitForEnter("TEST 3 of 3: HARD SWINGS\nMake sure nobody is near you. Play 3 hard drives in the air, no ball.");
  delay(1500);
  Serial.println("SWING NOW, 3 times (8 seconds)");
  addTurn(8000, false, turned, peak, reads, fails, gap);
  Serial.println("Stop.");

  Serial.println("\n================ RESULTS (screenshot this) ================");
  Serial.printf("Chip ID 0x%02X at 0x%02X, settings %02X %02X %02X %02X\n",
                chipId, imuAddr, readReg(0x10), readReg(0x11), readReg(0x15), readReg(0x17));
  Serial.printf("1. Twist:  x %.0f  y %.0f  z %.0f degrees\n", tw[0], tw[1], tw[2]);
  if (!twistClear) Serial.println("   NOT CLEAR: do the test again with a bigger, cleaner twist");
  else Serial.printf("   Handle axis = %d, bat code uses %d  ->  %s\n", best + 1, CODE_BLADE_AXIS,
                     best + 1 == CODE_BLADE_AXIS ? "OK" : "WRONG IN THE BAT CODE");
  for (int n = 0; n < 2; n++)
    Serial.printf("2. Turn %d: x %.0f  y %.0f  z %.0f, total %.0f degrees (should be 90)  ->  %s\n", n + 1,
                  angle[n][0], angle[n][1], angle[n][2], total[n], fabsf(total[n] - 90) <= 8 ? "OK" : "OFF");
  Serial.printf("3. Swings: fastest x %.0f  y %.0f  z %.0f deg/s\n", peak[0], peak[1], peak[2]);
  Serial.printf("   %d reads a second, longest gap %.0f ms, %d failed reads\n", reads / 8, gap, fails);
  Serial.println("===========================================================");
  waitForEnter("Done! Take a screenshot of the results.\nTo do it all again:");
}
