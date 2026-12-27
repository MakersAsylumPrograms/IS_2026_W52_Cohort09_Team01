// STRYK - BAT CODE v2.6 (works with wrist code v2 and v3, no wrist change needed)
// New in v2.6: final speed calibration (27 Dec 2026). 5 drives were filmed in slow motion and compared with
//   what the bat showed. Real speed = 2.1x the old reading in 4 of them (1.97 to 2.17), the 5th was 3.2x and
//   was left out. v2.5 only had the 1.6x that comes from the hands moving. It is an estimate, drives only.
//   Good speed is now 50 km/h (24 before calibration), which is the same swing as before.
//   "c":2 tells the app which calibration these speeds use.
// New in v2.4: sends the swing direction ("side" and "turn") so the app can learn shot types,
//   and sends the wrist's exact rating ("r") and zone ("z") so the app always says the same thing.
// New in v2.3: rating uses the same rule as the app, so a shot at good speed is never WEAK.
// Zone names: High blade / Above sweet / Sweet spot / Below sweet (no "middle")
// New in v2.2 (app only, the wrist message is the same):
//   swing time, swing path, shot type GUESS, follow-through, sweet spot speed,
//   and misses are now sent to the app too.
// Board: ESP32 Dev Module (WROOM-32D)
// Tools > Partition Scheme > Huge APP (3MB No OTA/1MB SPIFFS)
// Measures hit spot + swing speed, rates the shot, sends it to the
// wrist (ESP-NOW) and the app (Bluetooth). No extra libraries needed.
//
// The IMU is read by its own task on core 0, so loop() on core 1 can check
// the FSRs non-stop. Ball contact can be as short as 1 ms.
//
// USE WITH THE v2 WRIST CODE. The message changed, so old and new don't mix.
//
// Serial Monitor (115200) commands:
//   t = 90 degree turn test    b = find BLADE_AXIS
//   r = raw IMU readings       f = live FSR readings for 10 s

#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

#if !CONFIG_IDF_TARGET_ESP32
#error "This is the BAT code. Select ESP32 Dev Module and the WROOM's port."
#endif

// ---------------- CHANGE THESE ----------------
#define USE_MUX 0                    // 0 = FSRs wired straight to pins, 1 = CD74HC4051
// Distance from the point the bat really swings around to the sweet spot, metres.
// Measured from video: sweet spot path / bat turn = 0.56 to 0.60 in 5 drives (0.45 to 0.56 if the bat's tilt
// towards the camera is ignored). It is longer than bottom hand to sweet spot (0.35) because the hands move too.
const float RADIUS_M = 0.56;
const int   SWEET_Y_MM = 195;        // sweet spot, mm down from the sticker (same as fsrY for FSR5)
const float SPEED_SCALE = 1.31;      // from the video too: real speed / what the sensor and RADIUS_M give (2.1 / 1.6)
const int   BLADE_AXIS = 1;          // 0 = off, 1/2/3 = IMU x/y/z runs along the blade (ignores wrist twist)
const int   HIT_LEVEL = 1500;        // FSR reading that counts as a ball hit
const int   TOUCH_LEVEL = 800;       // sensor also counts as touched above this
const float MIN_SHOT_DPS = 300;      // slower toe hits than this = ground tap, ignored
const float MIN_BLOCK_DPS = 60;      // slower hits elsewhere count as soft blocks above this
const float MIN_MISS_DPS = 900;      // swing this fast with no hit = missed
const int   MISS_WAIT_MS = 700;      // wait this long before saying "missed", in case it was the backlift
const int   PRESS_MS = 80;           // held longer than this = a hand pressing, not a ball
const uint8_t SET_ID = 1;            // same number in the wrist code. Change both if two sets are nearby
const float FAST_KMH = 50;           // sweet spot speed needed for the best ratings (same as the app's good speed)
// v2.2 extras. All guesses from the IMU, change them if they look wrong:
const int   ACROSS_SIGN = 1;        // if pulls show as CUT (or cuts as PULL), change to -1. Left handers: -1
const float ACROSS_DEG = 40;        // swing tilted more than this = across the line (pull or cut)
const float STRAIGHT_DEG = 20;      // tilted less than this = straight
const float DEFENCE_KMH = 25;       // slower than this at the sweet spot = defence (half the good speed, a guess)
const float FULL_FINISH_DEG = 90;   // bat turned more than this after the hit = full follow-through
const int   FOLLOW_MS = 500;        // how long after the hit to watch the follow-through

// ---------------- SENSORS ----------------
// Direct wiring: FSR 1-8. Labels printed on the 38-pin board, going down the left side:
//   FSR1=SP  FSR2=SN  FSR3=G34  FSR4=G35  FSR5=G32  FSR6=G33  FSR7=G25  FSR8=G26
// Pins 25 and 26 can't read analog while the radio is
// on, so FSR 7 and 8 are read as hit / not hit.
const int fsrPin[8] = {36, 39, 34, 35, 32, 33, 25, 26};
const int TOE_HIT_VALUE = 2500;      // value used when FSR 7 or 8 is hit
// Mux wiring: FSR 1-8 on Y0-Y7, Z on 34, S0/S1/S2 on 25/26/27
const int MUX_Z = 34, MUX_S0 = 25, MUX_S1 = 26, MUX_S2 = 27;

// Sensor centres in mm: from the left edge, and down from the sticker
const int fsrX[8] = {28, 78, 43, 63, 43, 63, 28, 78};
const int fsrY[8] = {22, 22, 95, 145, 195, 245, 318, 318};
// Max 11 letters each (wrist message limit). No "middle": that means a perfect shot.
const char* const zoneName[8] = {"Top left", "Top right", "High blade", "Above sweet",
                                 "Sweet spot", "Below sweet", "Toe left", "Toe right"};

// ---------------- MESSAGE TO THE WRIST (must match the wrist code) ----------------
enum { MSG_ALIVE, MSG_SHOT, MSG_MISS };
enum { PERFECT, GOOD, OKAY, WEAK, MISSED };
const uint16_t NO_SPEED = 65535;     // sent when the IMU isn't working
struct __attribute__((packed)) Packet {
  uint8_t  setId;
  uint8_t  type;
  uint8_t  imuOk;
  uint16_t id;
  uint16_t kmh;
  uint8_t  rating;
  uint16_t xMm;
  uint16_t yMm;
  char     zone[12];
};

// ---------------- APP (Bluetooth) ----------------
#define BLE_NAME     "STRYK-BAT"
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_UUID    "beb5483e-36e1-4688-b7f5-ea07361b26a8"
BLECharacteristic* shotChar = nullptr;
BLEServer* bleServer = nullptr;
volatile bool appConnected = false;

// ---------------- VARIABLES ----------------
uint8_t everyone[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t imuAddr = 0x6B;
volatile bool imuOk = false;
bool offsetLearned = false;
uint16_t packetId = 0;
uint16_t shotCount = 0;
int baseline[8] = {0};

// Written by the IMU task, read by loop(). Only touch these inside histLock.
portMUX_TYPE histLock = portMUX_INITIALIZER_UNLOCKED;
const int HISTORY = 400;             // about the last 1 s of swing (enough for backlift + follow-through)
float latestRate = 0;
uint32_t sampleCount = 0;
float gyroHist[HISTORY] = {0};
float accHist[HISTORY] = {0};
unsigned long timeHist[HISTORY] = {0};
float axisHist[HISTORY][3];          // turn rate per axis (with sign), for the swing path
float gravHist[HISTORY][3];          // accel per axis, for which way is down
int histIndex = 0;
float ax = 0, ay = 0, az = 0;
float gyroOffset[3] = {0};           // gyro reading at rest
float recent[3][5] = {{0}};          // last 5 readings of each axis, to remove glitches
int recentIndex = 0;
float axisPeak[3] = {0};             // biggest turn rate per axis this swing

bool swinging = false;
bool hitThisSwing = false;
float swingPeak = 0;
float lowest = 0;                    // slowest point since the last swing ended
unsigned long swingStart = 0, lastHigh = 0;
unsigned long lastFast = 0, lastAlive = 0;
unsigned long lastShot = 0;          // last real shot
bool hadShot = false;
unsigned long ignoreUntil = 0;       // FSRs are ignored until then
bool missWaiting = false;            // a possible miss, not sent yet
float missPeak = 0;
unsigned long missSince = 0;
unsigned long pressedSince[8] = {0}; // 0 = not pressed
bool stuck[8] = {false};             // pressed for over 2 s, ignored until released

// ---------------- IMU ----------------
const int SDA_PIN = 21, SCL_PIN = 22;    // G21, G22
int readFails = 0;

void startBus() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);             // slower = more reliable on long wires
  Wire.setTimeOut(20);
}

// Checks both wires, frees a stuck IMU, then restarts the connection.
// The IMU board normally pulls both wires HIGH. LOW means no power or a bad wire.
void recoverBus() {
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLDOWN);
  pinMode(SCL_PIN, INPUT_PULLDOWN);
  delay(2);
  Serial.printf("Wire check: SDA %s, SCL %s\n",
                digitalRead(SDA_PIN) ? "HIGH" : "LOW", digitalRead(SCL_PIN) ? "HIGH" : "LOW");
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(10);
  }
  startBus();
}
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  uint8_t lo = Wire.read();
  uint8_t hi = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

int readReg(uint8_t reg) {           // -1 if it fails
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.endTransmission(false);
  if (Wire.requestFrom((int)imuAddr, 1) != 1) return -1;
  return Wire.read();
}

bool readRawIMU(float g[3]) {        // turn rates in deg/s, also updates ax, ay, az
  Wire.beginTransmission(imuAddr);
  Wire.write(0x22);
  Wire.endTransmission(false);
  if (Wire.requestFrom((int)imuAddr, 12) != 12) return false;
  for (int i = 0; i < 3; i++) g[i] = read16() * 0.140;
  ax = read16() * 0.000488;          // g
  ay = read16() * 0.000488;
  az = read16() * 0.000488;
  return true;
}

float median5(const float* in) {
  float v[5];
  memcpy(v, in, sizeof(v));
  for (int i = 1; i < 5; i++)
    for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { float t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
  return v[2];
}

void learnGyroOffset() {             // only used if the bat is still
  float sum[3] = {0}, low[3], high[3], g[3];
  for (int n = 0; n < 200; n++) {
    if (!readRawIMU(g)) return;
    for (int i = 0; i < 3; i++) {
      sum[i] += g[i];
      low[i] = n ? min(low[i], g[i]) : g[i];
      high[i] = n ? max(high[i], g[i]) : g[i];
    }
    delay(3);
  }
  for (int i = 0; i < 3; i++) {
    if (high[i] - low[i] > 10 || fabsf(sum[i] / 200) > 20) {
      Serial.println("Bat was moving, gyro offset not updated");
      return;
    }
  }
  for (int i = 0; i < 3; i++) gyroOffset[i] = sum[i] / 200;
  offsetLearned = true;
  Serial.printf("Gyro offset: %.2f %.2f %.2f deg/s\n", gyroOffset[0], gyroOffset[1], gyroOffset[2]);
}

bool startIMU() {
  for (uint8_t addr = 0x6A; addr <= 0x6B; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    imuAddr = addr;
    Wire.beginTransmission(imuAddr);
    Wire.write(0x0F);                // chip ID
    Wire.endTransmission(false);
    if (Wire.requestFrom((int)imuAddr, 1) != 1) continue;
    int id = Wire.read();
    Serial.printf("IMU at 0x%02X, chip ID 0x%02X\n", imuAddr, id);

    bool isV16X = id == 0x70;        // LSM6DSV16X
    if (!isV16X && id != 0x6B) {     // 0x6B = LSM6DSR / ISM330DHCX
      Serial.println("Unknown IMU chip");
      return false;
    }
    writeReg(0x12, 0x01);            // reset the chip, clears old settings
    delay(50);
    writeReg(0x12, 0x44);            // steady reads, auto-increment
    if (isV16X) {
      writeReg(0x15, 0x0C);          // gyro +/-4000 deg/s
      writeReg(0x17, 0x03);          // accel +/-16 g
      writeReg(0x10, 0x08);          // accel on, 480 Hz
      writeReg(0x11, 0x08);          // gyro on, 480 Hz
    } else {
      writeReg(0x10, 0x64);          // accel 416 Hz, +/-16 g
      writeReg(0x11, 0x61);          // gyro 416 Hz, +/-4000 deg/s
    }
    delay(100);
    // A setting that didn't save would make every speed wrong, so check
    bool saved = isV16X ? (readReg(0x15) == 0x0C && readReg(0x11) == 0x08) : readReg(0x11) == 0x61;
    if (!saved) {
      Serial.println("IMU settings didn't save: check the SDA/SCL wires");
      return false;
    }
    Serial.println("IMU settings OK");
    return true;
  }
  Serial.println("IMU not found: check 3V3, GND, SDA=21, SCL=22");
  return false;
}

bool readIMU() {
  float g[3];
  if (!readRawIMU(g)) return false;
  float v[3], sum = 0;
  for (int i = 0; i < 3; i++) {
    recent[i][recentIndex] = g[i] - gyroOffset[i];
    v[i] = median5(recent[i]);       // one bad reading can't become the top speed
    if (BLADE_AXIS != i + 1) sum += v[i] * v[i];
  }
  recentIndex = (recentIndex + 1) % 5;
  float rate = sqrtf(sum);
  float acc = sqrtf(ax * ax + ay * ay + az * az);
  portENTER_CRITICAL(&histLock);
  for (int i = 0; i < 3; i++) axisPeak[i] = max(axisPeak[i], fabsf(v[i]));
  gyroHist[histIndex] = rate;
  accHist[histIndex] = acc;
  for (int i = 0; i < 3; i++) axisHist[histIndex][i] = v[i];
  gravHist[histIndex][0] = ax;
  gravHist[histIndex][1] = ay;
  gravHist[histIndex][2] = az;
  timeHist[histIndex] = micros();
  histIndex = (histIndex + 1) % HISTORY;
  latestRate = rate;
  sampleCount++;
  portEXIT_CRITICAL(&histLock);
  return true;
}

// Speed of the bat at a point yMm down from the sticker. The toe moves faster than the top.
float toKmh(float dps, float yMm = SWEET_Y_MM) {
  float radius = max(0.05f, RADIUS_M + (yMm - SWEET_Y_MM) / 1000.0f);
  return dps * DEG_TO_RAD * radius * 3.6 * SPEED_SCALE;
}

// Type t in the Serial Monitor, then turn the bat exactly 90 degrees
void turnTest() {
  Serial.println("Hold still...");
  delay(1000);
  learnGyroOffset();
  Serial.println("Turn the bat 90 degrees NOW, then hold still (4 seconds)");
  float angle[3] = {0}, g[3];
  unsigned long start = millis(), last = micros();
  while (millis() - start < 4000) {
    if (!readRawIMU(g)) { Serial.println("IMU read failed"); return; }
    unsigned long t = micros();
    for (int i = 0; i < 3; i++) angle[i] += (g[i] - gyroOffset[i]) * (t - last) / 1e6;
    last = t;
    delay(2);
  }
  Serial.printf("Turned x: %.0f  y: %.0f  z: %.0f  (one of them should be near 90 or -90)\n",
                angle[0], angle[1], angle[2]);
}

// Type r in the Serial Monitor to see raw IMU readings. Keep the bat still.
void rawTest() {
  Serial.printf("Address 0x%02X, ID 0x%02X, settings:", imuAddr, readReg(0x0F));
  for (int reg = 0x10; reg <= 0x19; reg++) Serial.printf(" %02X", readReg(reg));
  Serial.println();
  float g[3];
  int fails = 0;
  for (int n = 0; n < 200; n++) {
    bool ok = readRawIMU(g);
    if (!ok) fails++;
    if (n < 20) {
      if (ok) Serial.printf("gyro %7.1f %7.1f %7.1f  accel %6.2f %6.2f %6.2f\n", g[0], g[1], g[2], ax, ay, az);
      else Serial.println("read failed");
    }
    delay(5);
  }
  Serial.printf("Failed reads: %d of 200\n", fails);
}

// Type b, then roll the bat about its long axis, like turning a screwdriver
void bladeAxisTest() {
  Serial.println("Roll the bat back and forth about its handle for 4 seconds, NOW");
  float turned[3] = {0}, g[3];
  unsigned long start = millis(), last = micros();
  while (millis() - start < 4000) {
    if (!readRawIMU(g)) { Serial.println("IMU read failed"); return; }
    unsigned long t = micros();
    for (int i = 0; i < 3; i++) turned[i] += fabsf(g[i] - gyroOffset[i]) * (t - last) / 1e6;
    last = t;
    delay(2);
  }
  int best = 0;
  for (int i = 1; i < 3; i++) if (turned[i] > turned[best]) best = i;
  float other = 0;
  for (int i = 0; i < 3; i++) if (i != best) other = max(other, turned[i]);
  Serial.printf("Turned x: %.0f  y: %.0f  z: %.0f degrees\n", turned[0], turned[1], turned[2]);
  if (turned[best] < 90 || turned[best] < other * 2) Serial.println("Not clear, try again with a bigger, cleaner roll");
  else Serial.printf("Set BLADE_AXIS = %d\n", best + 1);
}

// ---------------- IMU TASK (core 0) ----------------
volatile bool showFsrs = false;      // set by the f command, used by loop()

void imuStep() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'f') showFsrs = true;
    if (imuOk && c == 't') turnTest();
    if (imuOk && c == 'b') bladeAxisTest();
    if (imuOk && c == 'r') rawTest();
  }
  if (!imuOk) {                      // keep looking for it
    delay(1000);
    recoverBus();
    if (startIMU()) {
      if (!offsetLearned) learnGyroOffset();
      readFails = 0;
      imuOk = true;
      Serial.println("IMU is back");
    }
    return;
  }
  if (readIMU()) readFails = 0;
  else if (++readFails >= 5) {       // ignore a brief glitch
    Serial.println("Lost the IMU");
    imuOk = false;
  }
  delay(1);
}

void imuTask(void*) { for (;;) imuStep(); }

void printSwing(float dps) {
  Serial.printf("  swing %.0f deg/s, axis peaks x: %.0f  y: %.0f  z: %.0f\n",
                dps, axisPeak[0], axisPeak[1], axisPeak[2]);
}

// ---------------- FORCE SENSORS ----------------
int readRaw(int i) {
#if USE_MUX
  digitalWrite(MUX_S0, i & 1);
  digitalWrite(MUX_S1, (i >> 1) & 1);
  digitalWrite(MUX_S2, (i >> 2) & 1);
  delayMicroseconds(10);
  return analogRead(MUX_Z);
#else
  if (i >= 6) return digitalRead(fsrPin[i]) ? TOE_HIT_VALUE : 0;
  return analogRead(fsrPin[i]);
#endif
}

int readFSRs(int v[8]) {             // returns the biggest reading
  int biggest = 0;
  for (int i = 0; i < 8; i++) {
    v[i] = max(0, readRaw(i) - baseline[i]);
    if (stuck[i]) {                  // ignore it until it lets go
      if (v[i] < TOUCH_LEVEL) { stuck[i] = false; Serial.printf("FSR%d released\n", i + 1); }
      v[i] = 0;
    }
    biggest = max(biggest, v[i]);
  }
  return biggest;
}

void checkStuck(const int v[8]) {    // one jammed sensor mustn't block the others
  for (int i = 0; i < 8; i++) {
    if (v[i] < TOUCH_LEVEL) { pressedSince[i] = 0; continue; }
    if (pressedSince[i] == 0) pressedSince[i] = max(1UL, millis());
    else if (millis() - pressedSince[i] > 2000) {
      stuck[i] = true;
      pressedSince[i] = 0;
      Serial.printf("FSR%d is stuck on, ignoring it: check its wiring or pressure\n", i + 1);
    }
  }
}

void setupFSRs() {
  analogReadResolution(12);
#if USE_MUX
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
#else
  pinMode(fsrPin[6], INPUT);
  pinMode(fsrPin[7], INPUT);
#endif
  // Learn the resting value. Don't touch the bat face while it starts.
  for (int i = 0; i < 8; i++) {
    long sum = 0;
    for (int n = 0; n < 50; n++) { sum += readRaw(i); delay(1); }
    baseline[i] = sum / 50;
    Serial.printf("FSR%d resting: %d\n", i + 1, baseline[i]);
    if (baseline[i] > 1000) Serial.printf("  FSR%d is high: check its 10k resistor or pressure\n", i + 1);
  }
}

// ---------------- SWING TRACKING ----------------
// Returns 1 when a new swing starts, 2 when it ends, 0 otherwise.
int trackSwing(float rate, unsigned long now) {
  if (!swinging) {
    lowest = min(lowest, rate);
    // Must clearly speed up again, so the follow-through isn't a second swing
    if (rate > MIN_SHOT_DPS && rate > lowest * 1.5 + 100) {
      swinging = true;
      swingPeak = rate;              // every swing starts fresh
      swingStart = lastFast = lastHigh = now;
      return 1;
    }
    return 0;
  }
  swingPeak = max(swingPeak, rate);
  if (rate > 150) lastFast = now;
  if (rate > swingPeak * 0.5) lastHigh = now;
  if (now - lastFast > 150 || now - lastHigh > 40 || now - swingStart > 1500) {
    swinging = false;
    lowest = rate;
    return 2;
  }
  return 0;
}

// ---------------- SENDING ----------------
void sendWrist(Packet &p, int times) {
  p.setId = SET_ID;
  p.imuOk = imuOk;
  p.id = ++packetId;                 // same id on repeats, so the wrist shows it once
  for (int i = 0; i < times; i++) {
    esp_now_send(everyone, (uint8_t*)&p, sizeof(p));
    if (times > 1) delay(10);
  }
}

// "score" is force added up over the hit, so two sensors that both max out
// can still be told apart.
// r = rating shown on the wrist (0 PERFECT, 1 GOOD, 2 OKAY, 3 WEAK)
// z = zone shown on the wrist: 0-7 = zoneName[], 8 = Top centre, 9 = Toe centre
void sendApp(const int peak[8], const float score[8], int best, float dps, float g, float rotation, int kmh, bool good, int r, int z) {
  if (!appConnected) return;
  // Same words the STRYK app already uses
  // One word per sensor row: TOP, HIGH, ABOVE (sweet spot), SWEET, BELOW (sweet spot), BOTTOM
  const char* const areaName[8] = {"TOP", "TOP", "HIGH", "ABOVE", "SWEET", "BELOW", "BOTTOM", "BOTTOM"};
  const char* area = areaName[best];
  int from = best < 2 ? 0 : best < 6 ? 2 : 6;
  int to = best < 2 ? 2 : best < 6 ? 6 : 8;
  float left = 0, right = 0;
  bool leftHit = false, rightHit = false;
  for (int i = from; i < to; i++) {
    if (i % 2 == 0) { left += score[i];  leftHit  |= peak[i] > TOUCH_LEVEL; }
    else            { right += score[i]; rightHit |= peak[i] > TOUCH_LEVEL; }
  }
  const char* side = left >= right ? "LEFT" : "RIGHT";
  const char* lean = "";
  if (leftHit && rightHit) {
    side = "CENTRE";
    if (left > right * 1.3) lean = "LEFT";
    else if (right > left * 1.3) lean = "RIGHT";
  }
  float size = sqrtf(ax * ax + ay * ay + az * az);
  int angle = size > 0.01 ? (int)degrees(acosf(min(1.0f, fabsf(ax) / size))) : 0;

  // iPhones can allow as little as 182 characters. If it won't fit, first send
  // light FSR readings as 0, then leave out the bat angle (only a rough guess).
  int room = (int)bleServer->getPeerMTU(bleServer->getConnId()) - 3;
  char json[260], angleText[28];
  int len = 0;
  for (int attempt = 0; attempt < 3; attempt++) {
    int f[8];
    for (int i = 0; i < 8; i++) f[i] = (attempt > 0 && peak[i] <= TOUCH_LEVEL) ? 0 : peak[i];
    angleText[0] = 0;
    if (attempt < 2) snprintf(angleText, sizeof(angleText), "\"bat_angle_deg\":%d,", angle);
    len = snprintf(json, sizeof(json),
      "{\"shot\":%u,\"c\":2,\"r\":%d,\"z\":%d,\"speed_kmh\":%d,\"gyro_peak_dps\":%d,\"accel_peak_g\":%.1f,%s"
      "\"rotation_deg\":%d,\"fsr\":[%d,%d,%d,%d,%d,%d,%d,%d],"
      "\"where\":\"%s %s\",\"lean\":\"%s\",\"good\":%s}",
      shotCount, r, z, kmh, (int)dps, g, angleText, (int)rotation,
      f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7],
      area, side, lean, good ? "true" : "false");
    if (len <= room) break;
  }
  if (len > room) Serial.printf("App message may be cut off: %d characters, room for %d\n", len, room);
  shotChar->setValue((uint8_t*)json, len);
  shotChar->notify();
}

// ---------------- SHOTS ----------------
// Copies of the IMU history, taken when the ball hits
static float gyro[HISTORY], acc[HISTORY];
static unsigned long when[HISTORY];
static float axisC[HISTORY][3], gravC[HISTORY][3];

// v2.2 extras, sent to the app FOLLOW_MS after the hit (once the follow-through is done)
bool followPending = false;
unsigned long followHitUs = 0;
uint16_t followShot = 0;
int followKmh = 0, followSwingMs = -1, followPathDeg = -1, followSide = 0;
uint16_t missCount = 0;

// Swing time + swing path, from the top of the backlift to the hit.
// Path: angle of the swing away from a straight up-and-down swing.
//   0 = straight (bat comes down the line), 90 = flat across (like a pull or cut).
// side: +1 = towards the leg side, -1 = off side (flip with ACROSS_SIGN).
float lastTurn[3] = {0};                     // how far the bat turned on each axis in the downswing (deg)
void swingShape(int oldest, unsigned long hitUs, float peak, int &swingMs, int &pathDeg, int &side) {
  swingMs = pathDeg = -1;
  side = 0;
  lastTurn[0] = lastTurn[1] = lastTurn[2] = 0;
  int kHit = -1;
  for (int k = 0; k < HISTORY; k++) {
    int i = (oldest + k) % HISTORY;
    if (when[i] != 0 && (long)(hitUs - when[i]) >= 0) kHit = k;
  }
  if (kHit < 1 || peak < MIN_SHOT_DPS) return;
  int kStart = -1;                            // top of the backlift: bat nearly still
  for (int k = kHit; k >= 0; k--) {
    int i = (oldest + k) % HISTORY;
    if (when[i] == 0 || (long)(hitUs - when[i]) > 900000) break;
    if (gyro[i] < peak * 0.15f) { kStart = k; break; }
  }
  if (kStart < 0) return;
  int iStart = (oldest + kStart) % HISTORY;
  swingMs = (hitUs - when[iStart]) / 1000;
  float turn[3] = {0};                        // which way the bat turned during the downswing
  for (int k = kStart + 1; k <= kHit; k++) {
    int i = (oldest + k) % HISTORY, j = (oldest + k - 1) % HISTORY;
    float dt = (when[i] - when[j]) / 1e6;
    if (dt <= 0 || dt > 0.05) continue;
    for (int a = 0; a < 3; a++) turn[a] += axisC[i][a] * dt;
  }
  for (int a = 0; a < 3; a++) lastTurn[a] = turn[a];   // all 3 axes go to the app (wrist roll helps tell shots apart)
  if (BLADE_AXIS) turn[BLADE_AXIS - 1] = 0;   // wrist roll doesn't count
  float *down = gravC[iStart];                // nearly still, so the accel is just gravity
  float dot = 0, nt = 0, nd = 0;
  for (int a = 0; a < 3; a++) { dot += turn[a] * down[a]; nt += turn[a] * turn[a]; nd += down[a] * down[a]; }
  nt = sqrtf(nt); nd = sqrtf(nd);
  if (nt < 20 || nd < 0.5f) return;           // too small a swing, or the accel was busy
  pathDeg = (int)degrees(asinf(min(1.0f, fabsf(dot) / (nt * nd))));
  side = dot * ACROSS_SIGN > 0 ? 1 : -1;
}

const char* pathName(int deg) {
  return deg < STRAIGHT_DEG ? "STRAIGHT" : deg < ACROSS_DEG ? "SLIGHTLY ACROSS" : "ACROSS";
}

// GUESS only: from speed and swing path
const char* shotGuess(int kmh, int pathDeg, int side) {
  if (kmh < DEFENCE_KMH) return "DEFENCE";
  if (pathDeg < 0) return "";
  if (pathDeg >= ACROSS_DEG) return side > 0 ? "PULL" : "CUT";
  return "DRIVE";
}

// Runs from loop(): once the follow-through is over, send the extras to the app
void finishFollow() {
  if (!followPending || micros() - followHitUs < FOLLOW_MS * 1000UL) return;
  followPending = false;
  portENTER_CRITICAL(&histLock);
  int oldest = histIndex;
  memcpy(gyro, gyroHist, sizeof(gyro));
  memcpy(when, timeHist, sizeof(when));
  portEXIT_CRITICAL(&histLock);
  float turned = 0;
  for (int k = 1; k < HISTORY; k++) {
    int i = (oldest + k) % HISTORY, j = (oldest + k - 1) % HISTORY;
    long after = (long)(when[i] - followHitUs);
    if (when[i] == 0 || after <= 0 || after > FOLLOW_MS * 1000L) continue;
    float dt = (when[i] - when[j]) / 1e6;
    if (dt > 0 && dt < 0.05) turned += gyro[i] * dt;
  }
  const char* finish = turned >= FULL_FINISH_DEG ? "FULL" : "STOPPED";
  const char* guess = shotGuess(followKmh, followPathDeg, followSide);
  Serial.printf("  swing time %d ms, path %d deg %s, guess %s, follow-through %.0f deg %s\n",
                followSwingMs, followPathDeg, followPathDeg < 0 ? "?" : pathName(followPathDeg),
                guess[0] ? guess : "?", turned, finish);
  if (!appConnected) return;
  char json[240], part[130] = "";
  int n = 0;
  if (followSide != 0) n += snprintf(part + n, sizeof(part) - n, ",\"side\":%d", followSide);
  if (lastTurn[0] || lastTurn[1] || lastTurn[2])
    n += snprintf(part + n, sizeof(part) - n, ",\"turn\":[%d,%d,%d]", (int)lastTurn[0], (int)lastTurn[1], (int)lastTurn[2]);
  if (followSwingMs >= 0) n += snprintf(part + n, sizeof(part) - n, ",\"swing_ms\":%d", followSwingMs);
  if (followPathDeg >= 0) n += snprintf(part + n, sizeof(part) - n, ",\"path\":\"%s\",\"path_deg\":%d",
                                        pathName(followPathDeg), followPathDeg);
  int len = snprintf(json, sizeof(json), "{\"shot\":%u,\"c\":2,\"sweet_kmh\":%d%s,\"guess\":\"%s\",\"follow\":\"%s\",\"follow_deg\":%d}",
                     followShot, followKmh, part, guess, finish, (int)turned);
  shotChar->setValue((uint8_t*)json, len);
  shotChar->notify();
}

// Same rule as the app:  sweet spot: fast = PERFECT, slow = GOOD
//                        next to it (high blade, above, below): fast = GOOD, slow = OKAY
//                        top or toe: fast = OKAY, slow = WEAK
// So a shot at good speed (FAST_KMH) is never WEAK.
int rateShot(int sensor, float kmh) {      // sensor is 0-7
  bool fast = kmh >= FAST_KMH;
  if (sensor == 4) return fast ? PERFECT : GOOD;                               // sweet spot
  if (sensor == 2 || sensor == 3 || sensor == 5) return fast ? GOOD : OKAY;    // next to it
  return fast ? OKAY : WEAK;                                                   // top and toe
}

// Returns true if it was a real shot. hitUs is when the ball touched.
bool handleHit(const int peak[8], const float score[8], unsigned long hitUs) {
  portENTER_CRITICAL(&histLock);
  int oldest = histIndex;
  memcpy(gyro, gyroHist, sizeof(gyro));
  memcpy(acc, accHist, sizeof(acc));
  memcpy(when, timeHist, sizeof(when));
  memcpy(axisC, axisHist, sizeof(axisC));
  memcpy(gravC, gravHist, sizeof(gravC));
  portEXIT_CRITICAL(&histLock);

  bool haveSpeed = imuOk;
  float dps = 0, moved = 0, g = 0, rotation = 0;
  for (int k = 0; k < HISTORY; k++) {      // k = 0 is the oldest sample
    int i = (oldest + k) % HISTORY;
    long age = (long)(hitUs - when[i]);    // below 0 = after the ball touched
    if (when[i] == 0 || age > 250000) continue;     // only this swing
    g = max(g, acc[i]);
    moved = max(moved, gyro[i]);
    if (age < 0) continue;                 // the jolt mustn't count as swing speed
    dps = max(dps, gyro[i]);
    if (k > 0) {
      float dt = (when[i] - when[(i + HISTORY - 1) % HISTORY]) / 1e6;
      if (dt > 0 && dt < 0.05) rotation += gyro[i] * dt;
    }
  }

  int best = 0;
  float sum = 0, sumX = 0, sumY = 0;
  for (int i = 0; i < 8; i++) {
    if (score[i] > score[best]) best = i;
    if (peak[i] > TOUCH_LEVEL) {           // average of all touched sensors
      sum += score[i];
      sumX += score[i] * fsrX[i];
      sumY += score[i] * fsrY[i];
    }
  }

  // Several sensors hit almost equally: name the one nearest the average spot
  if (sum > 0) {
    float x = sumX / sum, y = sumY / sum, top = score[best], nearest = 1e9;
    for (int i = 0; i < 8; i++) {
      if (score[i] < top * 0.9) continue;
      float away = (fsrX[i] - x) * (fsrX[i] - x) + (fsrY[i] - y) * (fsrY[i] - y);
      if (away < nearest) { nearest = away; best = i; }
    }
  }

  // A slow toe hit is the bat tapping the ground. Elsewhere it's a soft block.
  if (haveSpeed && best >= 6 && dps < MIN_SHOT_DPS) {
    Serial.printf("Ignored: ground tap (%.0f deg/s)\n", dps);
    return false;
  }
  if (haveSpeed && moved < MIN_BLOCK_DPS) {
    Serial.printf("Ignored: bat was still (%.0f deg/s)\n", moved);
    return false;
  }

  Packet p = {};
  p.type = MSG_SHOT;
  p.xMm = sum > 0 ? sumX / sum : fsrX[best];
  p.yMm = sum > 0 ? sumY / sum : fsrY[best];
  float kmh = haveSpeed ? toKmh(dps, p.yMm) : 0;     // where the ball hit: this is shown
  float swingKmh = haveSpeed ? toKmh(dps) : 0;       // at the sweet spot: used for the rating
  p.kmh = haveSpeed ? (uint16_t)(kmh + 0.5) : NO_SPEED;
  p.rating = rateShot(best, swingKmh);
  const char* zone = zoneName[best];
  int zoneId = best;
  if (best < 2 && min(peak[0], peak[1]) > TOUCH_LEVEL) { zone = "Top centre"; zoneId = 8; }
  if (best > 5 && min(peak[6], peak[7]) > TOUCH_LEVEL) { zone = "Toe centre"; zoneId = 9; }
  strncpy(p.zone, zone, sizeof(p.zone) - 1);

  shotCount++;
  sendWrist(p, 3);
  bool good = p.rating <= GOOD && swingKmh >= FAST_KMH;   // the app's "good" needs speed too
  sendApp(peak, score, best, dps, g, rotation, (int)(kmh + 0.5), good, p.rating, zoneId);
  if (haveSpeed) {                           // extras follow once the follow-through is done
    swingShape(oldest, hitUs, dps, followSwingMs, followPathDeg, followSide);
    followShot = shotCount;
    followKmh = (int)(swingKmh + 0.5);
    followHitUs = hitUs;
    followPending = true;
  }
  Serial.printf("Shot %u: FSR%d, %s, %.0f km/h, rating %u%s\n", shotCount, best + 1, p.zone, kmh, p.rating,
                haveSpeed ? "" : " (no speed, IMU not working)");
  printSwing(dps);
  return true;
}

void sendMiss(float dps) {
  Packet p = {};
  p.type = MSG_MISS;
  p.kmh = (uint16_t)(toKmh(dps) + 0.5);
  p.rating = MISSED;
  strncpy(p.zone, "No contact", sizeof(p.zone) - 1);
  sendWrist(p, 3);
  missCount++;
  if (appConnected) {                        // v2.2: the app counts misses too
    char json[60];
    int len = snprintf(json, sizeof(json), "{\"miss\":%u,\"c\":2,\"sweet_kmh\":%u}", missCount, p.kmh);
    shotChar->setValue((uint8_t*)json, len);
    shotChar->notify();
  }
  Serial.printf("Missed: %u km/h\n", p.kmh);
  printSwing(dps);
}

// ---------------- RADIO SETUP ----------------
class ConnCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) { appConnected = true; }
  void onDisconnect(BLEServer* server) {
    appConnected = false;
    server->startAdvertising();
  }
};

void setupEspNow() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) Serial.println("ESP-NOW failed");
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, everyone, 6);
  peer.channel = 1;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("Peer failed");
}

void setupBLE() {
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(247);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ConnCallbacks());
  BLEService* service = bleServer->createService(SERVICE_UUID);
  shotChar = service->createCharacteristic(CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  shotChar->addDescriptor(new BLE2902());
  service->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();
}

// ---------------- MAIN ----------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("STRYK BAT starting");
  esp_reset_reason_t why = esp_reset_reason();
  if (why == ESP_RST_BROWNOUT) Serial.println("Last restart: power dropped, check the battery and wires");
  else if (why == ESP_RST_TASK_WDT) Serial.println("Last restart: the board froze, check the IMU wires");
  else if (why == ESP_RST_PANIC) Serial.println("Last restart: the code crashed");
  packetId = esp_random();
  startBus();
  imuOk = startIMU();
  if (imuOk) learnGyroOffset();
  setupEspNow();
  setupBLE();
  setupFSRs();
  enableLoopWDT();                   // restarts the board by itself if it ever freezes
  xTaskCreatePinnedToCore(imuTask, "imu", 6144, NULL, 2, NULL, 0);
  Serial.println("Ready");
}

// A swing ended without a hit: wait, because it may only be the backlift
void followSwing(unsigned long now) {
  static uint32_t seen = 0;
  portENTER_CRITICAL(&histLock);
  float rate = latestRate;
  uint32_t count = sampleCount;
  portEXIT_CRITICAL(&histLock);

  if (!imuOk) {
    swinging = missWaiting = false;
  } else if (count != seen) {
    seen = count;
    int change = trackSwing(rate, now);
    if (change == 1) {
      hitThisSwing = hadShot && now - lastShot < 600;   // still following through
      if (!missWaiting) {
        portENTER_CRITICAL(&histLock);
        for (int i = 0; i < 3; i++) axisPeak[i] = 0;
        portEXIT_CRITICAL(&histLock);
      }
    }
    if (change == 2 && !hitThisSwing && swingPeak > MIN_MISS_DPS) {
      missPeak = missWaiting ? max(missPeak, swingPeak) : swingPeak;
      missWaiting = true;
      missSince = now;
    }
  }
  if (missWaiting && !swinging && now - missSince > (unsigned long)MISS_WAIT_MS) {
    missWaiting = false;
    sendMiss(missPeak);
  }
}

void printFsrs() {                   // the f command
  Serial.println("Press each FSR in turn:");
  unsigned long start = millis();
  while (millis() - start < 10000) {
    int v[8];
    readFSRs(v);
    Serial.printf("1:%4d 2:%4d 3:%4d 4:%4d 5:%4d 6:%4d 7:%4d 8:%4d\n",
                  v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
    feedLoopWDT();
    delay(200);
  }
  int v[8], n = 0;
  start = millis();
  while (millis() - start < 200) { readFSRs(v); n++; }
  Serial.printf("FSRs are checked %d times a second\n", n * 5);
}

void loop() {
  // Tell the wrist we're alive, once a second
  if (!swinging && millis() - lastAlive > 1000) {
    lastAlive = millis();
    Packet p = {};
    p.type = MSG_ALIVE;
    sendWrist(p, 1);
    delay(1);                        // let the system tidy up
  }
  if (showFsrs) { showFsrs = false; printFsrs(); }

  followSwing(millis());
  finishFollow();

  // Ball hit?
  int now[8];
  unsigned long scanStart = micros();
  int biggest = readFSRs(now);
  checkStuck(now);
  if (biggest <= HIT_LEVEL || (long)(millis() - ignoreUntil) < 0) return;

  int peak[8];
  float score[8];
  unsigned long hitUs = scanStart, last = micros();
  for (int i = 0; i < 8; i++) { peak[i] = now[i]; score[i] = (float)now[i] * (last - scanStart); }
  bool released = false;
  while (micros() - hitUs < PRESS_MS * 1000UL) {
    biggest = readFSRs(now);
    unsigned long t = micros();
    if (t - hitUs < 15000) {         // the hit itself
      for (int i = 0; i < 8; i++) {
        peak[i] = max(peak[i], now[i]);
        score[i] += (float)now[i] * (t - last);
      }
    } else if (biggest < HIT_LEVEL) { released = true; break; }
    last = t;
  }
  if (!released) {
    Serial.println("Ignored: pressed, not hit");
    ignoreUntil = millis() + 200;
    return;
  }
  if (handleHit(peak, score, hitUs)) {
    hadShot = hitThisSwing = true;
    missWaiting = false;
    lastShot = millis();
    ignoreUntil = lastShot + 600;    // one ball counts once
  } else {
    ignoreUntil = millis() + 60;     // a tap mustn't hide the next shot
  }
}