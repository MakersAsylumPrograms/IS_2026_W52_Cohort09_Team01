// STRYK - FINAL BAT CODE
// Board: ESP32 Dev Module (WROOM-32D)
// Tools > Partition Scheme > Huge APP (3MB No OTA/1MB SPIFFS)
// Measures hit spot + swing speed, rates the shot, sends it to the
// wrist (ESP-NOW) and the app (Bluetooth). No extra libraries needed.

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
const float RADIUS_M = 0.60;         // hands to sweet spot, metres (measure it!)
const int   HIT_LEVEL = 1500;        // FSR reading that counts as a ball hit
const int   TOUCH_LEVEL = 800;       // sensor also counts as touched above this
const float MIN_SHOT_DPS = 300;      // slower than this = ground tap, ignored
const float MIN_MISS_DPS = 700;      // swing this fast with no hit = missed
const float FAST_KMH = 60;           // speed needed for the best ratings

// ---------------- SENSORS ----------------
// Direct wiring: FSR 1-8. Pins 25 and 26 can't read analog while the radio is
// on, so FSR 7 and 8 are read as hit / not hit.
const int fsrPin[8] = {36, 39, 34, 35, 32, 33, 25, 26};
const int TOE_HIT_VALUE = 2500;      // value used when FSR 7 or 8 is hit
// Mux wiring: FSR 1-8 on Y0-Y7, Z on 34, S0/S1/S2 on 25/26/27
const int MUX_Z = 34, MUX_S0 = 25, MUX_S1 = 26, MUX_S2 = 27;

// Sensor centres in mm: from the left edge, and down from the sticker
const int fsrX[8] = {28, 78, 43, 63, 43, 63, 28, 78};
const int fsrY[8] = {22, 22, 95, 145, 195, 245, 318, 318};
const char* const zoneName[8] = {"Top left", "Top right", "Upper mid", "Middle",
                                 "Sweet spot", "Low middle", "Toe left", "Toe right"};

// ---------------- MESSAGE TO THE WRIST (must match the wrist code) ----------------
enum { MSG_ALIVE, MSG_SHOT, MSG_MISS };
enum { PERFECT, GOOD, OKAY, WEAK, MISSED };
struct __attribute__((packed)) Packet {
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
volatile bool appConnected = false;

// ---------------- VARIABLES ----------------
uint8_t everyone[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t imuAddr = 0x6B;
bool imuOk = false;
uint16_t packetId = 0;
uint16_t shotCount = 0;
int baseline[8] = {0};

const int HISTORY = 150;             // about the last 0.3-0.5 s of swing
float gyroHist[HISTORY] = {0};
float accHist[HISTORY] = {0};
unsigned long timeHist[HISTORY] = {0};
int histIndex = 0;
float ax = 0, ay = 0, az = 0;

bool swinging = false;
bool hitThisSwing = false;
float swingPeak = 0;
unsigned long lastFast = 0, lastHit = 0, lastAlive = 0, lastImuTry = 0;

// ---------------- IMU ----------------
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

    writeReg(0x12, 0x44);            // steady reads, auto-increment
    if (id == 0x70) {                // LSM6DSV16X
      writeReg(0x15, 0x0C);          // gyro +/-4000 deg/s
      writeReg(0x17, 0x03);          // accel +/-16 g
      writeReg(0x10, 0x08);          // accel on, 480 Hz
      writeReg(0x11, 0x08);          // gyro on, 480 Hz
    } else if (id == 0x6B) {         // LSM6DSR / ISM330DHCX
      writeReg(0x10, 0x64);          // accel 416 Hz, +/-16 g
      writeReg(0x11, 0x61);          // gyro 416 Hz, +/-4000 deg/s
    } else {
      Serial.println("Unknown IMU chip");
      return false;
    }
    delay(100);
    return true;
  }
  Serial.println("IMU not found: check 3V3, GND, SDA=21, SCL=22");
  return false;
}

bool readIMU(float &rate) {
  Wire.beginTransmission(imuAddr);
  Wire.write(0x22);
  Wire.endTransmission(false);
  if (Wire.requestFrom((int)imuAddr, 12) != 12) return false;
  float gx = read16() * 0.140;       // deg/s
  float gy = read16() * 0.140;
  float gz = read16() * 0.140;
  ax = read16() * 0.000488;          // g
  ay = read16() * 0.000488;
  az = read16() * 0.000488;
  rate = sqrtf(gx * gx + gy * gy + gz * gz);
  gyroHist[histIndex] = rate;
  accHist[histIndex] = sqrtf(ax * ax + ay * ay + az * az);
  timeHist[histIndex] = micros();
  histIndex = (histIndex + 1) % HISTORY;
  return true;
}

float toKmh(float dps) { return dps * DEG_TO_RAD * RADIUS_M * 3.6; }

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
    biggest = max(biggest, v[i]);
  }
  return biggest;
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

// ---------------- SENDING ----------------
void sendWrist(Packet &p, int times) {
  p.imuOk = imuOk;
  p.id = ++packetId;                 // same id on repeats, so the wrist shows it once
  for (int i = 0; i < times; i++) {
    esp_now_send(everyone, (uint8_t*)&p, sizeof(p));
    if (times > 1) delay(10);
  }
}

void sendApp(const int peak[8], int best, float dps, float g, float rotation, int kmh, bool good) {
  if (!appConnected) return;
  // Same words the STRYK app already uses
  const char* area = best < 2 ? "TOP" : best < 6 ? "MIDDLE" : "BOTTOM";
  int from = best < 2 ? 0 : best < 6 ? 2 : 6;
  int to = best < 2 ? 2 : best < 6 ? 6 : 8;
  long left = 0, right = 0;
  bool leftHit = false, rightHit = false;
  for (int i = from; i < to; i++) {
    if (i % 2 == 0) { left += peak[i];  leftHit  |= peak[i] > TOUCH_LEVEL; }
    else            { right += peak[i]; rightHit |= peak[i] > TOUCH_LEVEL; }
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

  char json[260];
  snprintf(json, sizeof(json),
    "{\"shot\":%u,\"speed_kmh\":%d,\"gyro_peak_dps\":%d,\"accel_peak_g\":%.1f,\"bat_angle_deg\":%d,"
    "\"rotation_deg\":%d,\"fsr\":[%d,%d,%d,%d,%d,%d,%d,%d],"
    "\"where\":\"%s %s\",\"lean\":\"%s\",\"good\":%s}",
    shotCount, kmh, (int)dps, g, angle, (int)rotation,
    peak[0], peak[1], peak[2], peak[3], peak[4], peak[5], peak[6], peak[7],
    area, side, lean, good ? "true" : "false");
  shotChar->setValue((uint8_t*)json, strlen(json));
  shotChar->notify();
}

// ---------------- SHOTS ----------------
int rateShot(int sensor, float kmh) {      // sensor is 0-7
  bool fast = kmh >= FAST_KMH;
  if (sensor == 4) return fast ? PERFECT : GOOD;                  // sweet spot
  if (sensor == 3 || sensor == 5) return fast ? GOOD : OKAY;      // next to it
  if (sensor == 2) return OKAY;
  return WEAK;                                                    // top and toe
}

void handleHit(int peak[8]) {
  float dps = 0, g = 0, rotation = 0;
  // k = 0 is the oldest sample. Skip the newest 2 so the jolt isn't counted as speed.
  for (int k = 0; k < HISTORY; k++) {
    int i = (histIndex + k) % HISTORY;
    g = max(g, accHist[i]);
    if (k >= HISTORY - 2) continue;
    dps = max(dps, gyroHist[i]);
    if (k > 0) {
      float dt = (timeHist[i] - timeHist[(i + HISTORY - 1) % HISTORY]) / 1e6;
      if (dt > 0 && dt < 0.05) rotation += gyroHist[i] * dt;
    }
  }
  if (dps < MIN_SHOT_DPS) {
    Serial.printf("Ignored: tap (%.0f deg/s)\n", dps);
    return;
  }

  int best = 0;
  long sum = 0, sumX = 0, sumY = 0;
  for (int i = 0; i < 8; i++) {
    if (peak[i] > peak[best]) best = i;
    if (peak[i] > TOUCH_LEVEL) {           // average of all touched sensors
      sum += peak[i];
      sumX += (long)peak[i] * fsrX[i];
      sumY += (long)peak[i] * fsrY[i];
    }
  }
  float kmh = toKmh(dps);
  Packet p = {};
  p.type = MSG_SHOT;
  p.kmh = (uint16_t)(kmh + 0.5);
  p.rating = rateShot(best, kmh);
  p.xMm = sum ? sumX / sum : fsrX[best];
  p.yMm = sum ? sumY / sum : fsrY[best];
  const char* zone = zoneName[best];
  if (best < 2 && min(peak[0], peak[1]) > TOUCH_LEVEL) zone = "Top centre";
  if (best > 5 && min(peak[6], peak[7]) > TOUCH_LEVEL) zone = "Toe centre";
  strncpy(p.zone, zone, sizeof(p.zone) - 1);

  shotCount++;
  hitThisSwing = true;
  sendWrist(p, 3);
  sendApp(peak, best, dps, g, rotation, p.kmh, p.rating <= GOOD);
  Serial.printf("Shot %u: FSR%d, %s, %u km/h, rating %u\n", shotCount, best + 1, p.zone, p.kmh, p.rating);
}

void sendMiss(float dps) {
  Packet p = {};
  p.type = MSG_MISS;
  p.kmh = (uint16_t)(toKmh(dps) + 0.5);
  p.rating = MISSED;
  strncpy(p.zone, "No contact", sizeof(p.zone) - 1);
  sendWrist(p, 3);
  Serial.printf("Missed: %u km/h\n", p.kmh);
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
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ConnCallbacks());
  BLEService* service = server->createService(SERVICE_UUID);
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
  packetId = esp_random();
  Wire.begin(21, 22);                // SDA, SCL
  Wire.setClock(400000);
  imuOk = startIMU();
  setupEspNow();
  setupBLE();
  setupFSRs();
  Serial.println("Ready");
}

void loop() {
  // Tell the wrist we're alive, once a second
  if (!swinging && millis() - lastAlive > 1000) {
    lastAlive = millis();
    Packet p = {};
    p.type = MSG_ALIVE;
    sendWrist(p, 1);
  }

  // Keep looking for the IMU if it isn't answering
  if (!imuOk) {
    if (millis() - lastImuTry > 1000) {
      lastImuTry = millis();
      imuOk = startIMU();
    }
    return;
  }

  float rate = 0;
  if (!readIMU(rate)) {
    imuOk = false;
    swinging = false;
    return;
  }

  // Follow the swing
  if (!swinging && rate > MIN_SHOT_DPS) {
    swinging = true;
    hitThisSwing = millis() - lastHit < 600;   // still following through
    swingPeak = 0;
    lastFast = millis();
  }
  if (swinging) {
    swingPeak = max(swingPeak, rate);
    if (rate > 150) lastFast = millis();
  }

  // Ball hit?
  int now[8];
  if (readFSRs(now) > HIT_LEVEL && millis() - lastHit > 600) {
    int peak[8];
    memcpy(peak, now, sizeof(peak));
    unsigned long start = millis();
    while (millis() - start < 15) {            // catch the hardest moment
      readFSRs(now);
      for (int i = 0; i < 8; i++) peak[i] = max(peak[i], now[i]);
    }
    handleHit(peak);
    lastHit = millis();
    lastFast = millis();
  }

  // Swing finished without a hit?
  if (swinging && millis() - lastFast > 150) {
    swinging = false;
    if (!hitThisSwing && swingPeak > MIN_MISS_DPS) sendMiss(swingPeak);
  }
  delay(1);
}
