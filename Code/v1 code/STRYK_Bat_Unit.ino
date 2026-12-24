// =====================================================================
// STRYK - BAT UNIT (ESP32 WROOM 32D)                                   // Project name and which board this file is for
// Reads 8 force sensors + 7Semi LSM6DSV16X IMU, detects ball impacts,  // What this program does, line 1
// ignores quick ground taps, works out swing speed and where the ball  // What this program does, line 2
// hit, then sends each shot to the wrist unit (ESP NOW) and the app    // What this program does, line 3
// (Bluetooth BLE).                                                     // What this program does, line 4
// Libraries to install (Arduino IDE > Library Manager):                // Setup instructions start here
//   - "STM32duino LSM6DSV16X" (works on ESP32 too)                     // IMU library name
// Board: "ESP32 Dev Module". Partition: "Huge APP (3MB No OTA)".       // Board settings needed (BLE + WiFi is big)
// =====================================================================

#include <Arduino.h>                // Core Arduino functions (pinMode, analogRead, millis...)
#include <Wire.h>                   // I2C library, used to talk to the IMU
#include <WiFi.h>                   // WiFi library, needed to switch on the radio for ESP NOW
#include <esp_now.h>                // ESP NOW library, sends data to the wrist unit without a router
#include <esp_wifi.h>               // Low level WiFi control, used to fix the radio channel
#include <BLEDevice.h>              // Bluetooth Low Energy core library
#include <BLEServer.h>              // Lets the ESP32 act as a BLE server the app connects to
#include <BLE2902.h>                // Descriptor that lets the app switch on notifications
#include <LSM6DSV16XSensor.h>       // Library for the 7Semi LSM6DSV16X IMU

// ---------------- SENSOR LAYOUT (EDIT THIS WHEN YOUR LAYOUT IS FINAL) ----------------
enum Area { AREA_TOP, AREA_MIDDLE, AREA_BOTTOM };   // Parts of the bat: TOP = just below the sticker, BOTTOM = near the toe
enum Side { SIDE_LEFT, SIDE_RIGHT };                // Which side of the bat face the sensor is on
struct FsrInfo {                                    // Description of one force sensor
  int  pin;                                         // ESP32 pin the sensor is wired to
  Area area;                                        // Which part of the bat it is on
  Side side;                                        // Which side it is on
};                                                  // End of FsrInfo
const FsrInfo FSR[8] = {                            // The 8 sensors (pins match the wiring diagram)
  {36, AREA_TOP,    SIDE_LEFT },                    // FSR1: top pair (below the sticker), left
  {39, AREA_TOP,    SIDE_RIGHT},                    // FSR2: top pair (below the sticker), right
  {34, AREA_MIDDLE, SIDE_LEFT },                    // FSR3: middle, left   (placeholder until layout is decided)
  {35, AREA_MIDDLE, SIDE_RIGHT},                    // FSR4: middle, right  (placeholder until layout is decided)
  {32, AREA_MIDDLE, SIDE_LEFT },                    // FSR5: middle, left   (placeholder until layout is decided)
  {33, AREA_MIDDLE, SIDE_RIGHT},                    // FSR6: middle, right  (placeholder until layout is decided)
  {25, AREA_BOTTOM, SIDE_LEFT },                    // FSR7: bottom pair (near the toe), left
  {26, AREA_BOTTOM, SIDE_RIGHT},                    // FSR8: bottom pair (near the toe), right
};                                                  // End of sensor table

// ---------------- OTHER PIN SETTINGS ----------------
const int I2C_SDA = 21;             // IMU SDA wire goes to GPIO21
const int I2C_SCL = 22;             // IMU SCL wire goes to GPIO22
const uint8_t IMU_ADDRESS = 0xD5;   // 8-bit I2C address for 0x6A; change to 0xD7 if your board uses 0x6B

// ---------------- TUNING SETTINGS (change these after testing) ----------------
const int   IMPACT_THRESHOLD = 1500;   // FSR reading (0-4095) that counts as a ball hit
const int   PAIR_HIT_LEVEL   = 800;    // A sensor above this counts as "hit" when checking if both in a pair were hit
const float LEAN_RATIO       = 1.3;    // If one side is 30% harder than the other, say which side it leaned to
const int   NOISE_FLOOR      = 50;     // FSR readings below this are treated as zero
const unsigned long CAPTURE_MS   = 25; // After a hit, keep reading the FSRs this long to catch the peak
const unsigned long SETTLE_MS    = 150;// Ignore the sensors this long after a hit (stops one hit counting twice)
const unsigned long TAP_WINDOW_MS = 600;// Hits closer together than this are treated as ground taps
const float MIN_SWING_DPS = 300;       // A "hit" with less bat rotation than this is a tap, not a shot
const float PIVOT_TO_SWEETSPOT_M = 0.6;// Distance (metres) from wrists to sweet spot, used for bat speed
const float MIN_GOOD_SPEED_KMH   = 60; // Minimum bat speed for a "good shot"

// ---------------- BLUETOOTH SETTINGS (must match the app) ----------------
#define BLE_NAME     "STRYK-BAT"                              // Name the app looks for
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"   // BLE service ID (same as in the app)
#define CHAR_UUID    "beb5483e-36e1-4688-b7f5-ea07361b26a8"   // BLE characteristic ID (same as in the app)

// ---------------- SHOT DATA (must match the wrist unit code exactly) ----------------
typedef struct __attribute__((packed)) {  // "packed" stops the compiler adding gaps, so both boards agree
  uint16_t shot;          // Shot number since switch on
  float    speedKmh;      // Estimated bat speed in km/h
  float    peakDps;       // Peak rotation speed of the bat in degrees per second
  float    peakG;         // Peak acceleration in g
  float    angleDeg;      // Approximate bat angle from vertical at impact
  float    rotationDeg;   // Total rotation of the bat during the swing
  uint16_t fsr[8];        // Peak reading of each force sensor
  char     where[16];     // Where it hit, e.g. "BOTTOM CENTRE", "TOP LEFT", "MIDDLE"
  char     lean[8];       // Which side was harder when both were hit: "LEFT", "RIGHT" or "" (even)
  uint8_t  good;          // 1 = good shot, 0 = needs improvement
} ShotData;               // Name of this data type

// ---------------- GLOBAL OBJECTS AND VARIABLES ----------------
LSM6DSV16XSensor imu(&Wire, IMU_ADDRESS);   // The IMU object, using the I2C bus at the address above
BLECharacteristic *shotChar = nullptr;      // BLE "channel" the shot JSON is sent on
bool appConnected = false;                  // True while the app is connected over Bluetooth
uint8_t broadcastMac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}; // "Send to everyone" address, so no pairing is needed

const int HISTORY = 150;            // Number of IMU samples kept (about 0.3 s of swing at ~500 Hz)
float gyroHistory[HISTORY];         // Recent bat rotation speeds (degrees per second)
float accelHistory[HISTORY];        // Recent acceleration sizes (g)
unsigned long timeHistory[HISTORY]; // Time (microseconds) of each sample, used to add up rotation
int   historyIndex = 0;             // Where the next sample goes in the history arrays
float lastAx = 0, lastAy = 0, lastAz = 0; // Latest acceleration on each axis (g), used for bat angle
uint16_t shotCount = 0;             // How many real shots so far

ShotData pending;                   // A hit waiting to be confirmed as a real shot (not a tap)
bool havePending = false;           // True while a hit is waiting
int  hitsInBurst = 0;               // How many hits have happened close together
unsigned long lastHitMs = 0;        // Time of the most recent hit

// ---------------- BLUETOOTH CONNECT / DISCONNECT ----------------
class ConnCallbacks : public BLEServerCallbacks {           // Class that reacts when the app connects or leaves
  void onConnect(BLEServer *server) {                       // Runs when the app connects
    appConnected = true;                                    // Remember that the app is connected
  }                                                         // End of onConnect
  void onDisconnect(BLEServer *server) {                    // Runs when the app disconnects
    appConnected = false;                                   // Remember that the app has gone
    server->startAdvertising();                             // Start advertising again so the app can reconnect
  }                                                         // End of onDisconnect
};                                                          // End of ConnCallbacks class

// ---------------- SET UP BLUETOOTH ----------------
void setupBLE() {                                           // Function that starts Bluetooth
  BLEDevice::init(BLE_NAME);                                // Start BLE with the name "STRYK-BAT"
  BLEDevice::setMTU(247);                                   // Allow bigger messages so one shot fits in one message
  BLEServer *server = BLEDevice::createServer();            // Create the BLE server
  server->setCallbacks(new ConnCallbacks());                // Attach the connect/disconnect handler
  BLEService *service = server->createService(SERVICE_UUID);// Create our service using the shared ID
  shotChar = service->createCharacteristic(CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY); // Create the notify channel
  shotChar->addDescriptor(new BLE2902());                   // Let the app turn notifications on
  service->start();                                         // Start the service
  BLEAdvertising *adv = BLEDevice::getAdvertising();        // Get the advertising object
  adv->addServiceUUID(SERVICE_UUID);                        // Include our service ID in the advert
  adv->start();                                             // Start advertising so the app can find the bat
}                                                           // End of setupBLE

// ---------------- SET UP ESP NOW ----------------
void setupEspNow() {                                        // Function that starts ESP NOW
  WiFi.mode(WIFI_STA);                                      // Put the radio in station mode (needed for ESP NOW)
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);           // Use WiFi channel 1 (wrist unit uses the same)
  if (esp_now_init() != ESP_OK) {                           // Start ESP NOW and check it worked
    Serial.println("ESP NOW failed to start");              // Print an error if it failed
    return;                                                 // Stop here, the rest would fail too
  }                                                         // End of error check
  esp_now_peer_info_t peer = {};                            // Empty settings for the receiver
  memcpy(peer.peer_addr, broadcastMac, 6);                  // Send to the broadcast address
  peer.channel = 1;                                         // Same channel as above
  peer.encrypt = false;                                     // No encryption (keeps it simple)
  esp_now_add_peer(&peer);                                  // Register the broadcast receiver
}                                                           // End of setupEspNow

// ---------------- SET UP THE IMU ----------------
void setupIMU() {                                           // Function that starts the IMU
  Wire.begin(I2C_SDA, I2C_SCL, 400000);                     // Start I2C on GPIO21/22 at fast speed (400 kHz)
  if (imu.begin() != 0) {                                   // Start the IMU and check it answered
    Serial.println("IMU not found - check SDA/SCL and address"); // Print a helpful error
  }                                                         // End of error check
  imu.Enable_X();                                           // Switch on the accelerometer
  imu.Enable_G();                                           // Switch on the gyroscope
  imu.Set_X_FS(16);                                         // Accelerometer range: +/- 16 g (bat hits are strong)
  imu.Set_G_FS(4000);                                       // Gyroscope range: +/- 4000 degrees per second (fast swings)
  imu.Set_X_ODR(960.0f);                                    // Accelerometer updates 960 times a second
  imu.Set_G_ODR(960.0f);                                    // Gyroscope updates 960 times a second
}                                                           // End of setupIMU

// ---------------- READ THE IMU ONCE ----------------
void readIMU() {                                            // Function that reads the IMU and stores the result
  int32_t acc[3];                                           // Space for accelerometer x, y, z (in milli-g)
  int32_t gyr[3];                                           // Space for gyroscope x, y, z (in milli-degrees/second)
  imu.Get_X_Axes(acc);                                      // Read the accelerometer
  imu.Get_G_Axes(gyr);                                      // Read the gyroscope
  lastAx = acc[0] / 1000.0f;                                // Convert x acceleration to g
  lastAy = acc[1] / 1000.0f;                                // Convert y acceleration to g
  lastAz = acc[2] / 1000.0f;                                // Convert z acceleration to g
  float gx = gyr[0] / 1000.0f;                              // Convert x rotation to degrees per second
  float gy = gyr[1] / 1000.0f;                              // Convert y rotation to degrees per second
  float gz = gyr[2] / 1000.0f;                              // Convert z rotation to degrees per second
  gyroHistory[historyIndex]  = sqrtf(gx*gx + gy*gy + gz*gz);// Total rotation speed (size of the gyro vector)
  accelHistory[historyIndex] = sqrtf(lastAx*lastAx + lastAy*lastAy + lastAz*lastAz); // Total acceleration size
  timeHistory[historyIndex]  = micros();                    // Save when this sample was taken
  historyIndex = (historyIndex + 1) % HISTORY;              // Move to the next slot, wrapping round at the end
}                                                           // End of readIMU

// ---------------- READ ALL FORCE SENSORS ----------------
int readAllFSR(uint16_t values[8]) {                        // Reads all 8 FSRs and returns the biggest reading
  int biggest = 0;                                          // Start the biggest reading at zero
  for (int i = 0; i < 8; i++) {                             // Go through FSR1 to FSR8
    values[i] = analogRead(FSR[i].pin);                     // Read the voltage on this sensor's pin (0-4095)
    if (values[i] > biggest) biggest = values[i];           // Keep track of the largest reading
  }                                                         // End of loop over sensors
  return biggest;                                           // Give back the largest reading
}                                                           // End of readAllFSR

// ---------------- WORK OUT WHERE THE BALL HIT ----------------
void findWhere(const uint16_t peak[8], char where[16], char lean[8]) { // Fills in the "where" and "lean" text
  int best = 0;                                             // Index of the sensor that was hit hardest
  for (int i = 1; i < 8; i++) if (peak[i] > peak[best]) best = i; // Find the hardest hit sensor
  Area area = FSR[best].area;                               // The part of the bat that took the hit
  long leftForce = 0, rightForce = 0;                       // Total force on the left and right in that part
  int  leftHits = 0, rightHits = 0;                         // How many sensors on each side were clearly hit
  for (int i = 0; i < 8; i++) {                             // Look at every sensor
    if (FSR[i].area != area) continue;                      // Only use sensors in the same part of the bat
    int f = peak[i] > NOISE_FLOOR ? peak[i] - NOISE_FLOOR : 0; // Force above the noise floor
    if (FSR[i].side == SIDE_LEFT) {                         // Left side sensor
      leftForce += f;                                       // Add to left total
      if (peak[i] > PAIR_HIT_LEVEL) leftHits++;             // Count it as hit if strong enough
    } else {                                                // Right side sensor
      rightForce += f;                                      // Add to right total
      if (peak[i] > PAIR_HIT_LEVEL) rightHits++;            // Count it as hit if strong enough
    }                                                       // End of side check
  }                                                         // End of sensor loop
  const char *areaName = area == AREA_TOP ? "TOP" : area == AREA_BOTTOM ? "BOTTOM" : "MIDDLE"; // Name of the part
  strcpy(lean, "");                                         // Start with no lean
  if (leftHits > 0 && rightHits > 0) {                      // Both sides were hit = ball hit the centre of this part
    snprintf(where, 16, "%s CENTRE", areaName);             // e.g. "BOTTOM CENTRE"
    if (leftForce > rightForce * LEAN_RATIO) strcpy(lean, "LEFT");   // Left was clearly harder
    else if (rightForce > leftForce * LEAN_RATIO) strcpy(lean, "RIGHT"); // Right was clearly harder
  } else {                                                  // Only one side was hit
    snprintf(where, 16, "%s %s", areaName, leftForce >= rightForce ? "LEFT" : "RIGHT"); // e.g. "TOP LEFT"
  }                                                         // End of both/one side check
}                                                           // End of findWhere

// ---------------- WORK OUT THE SHOT ----------------
ShotData analyseShot(uint16_t peakFsr[8]) {                 // Turns raw readings into a finished shot
  ShotData s = {};                                          // Start with an empty shot (all zeros)
  float peakDps = 0, peakG = 0, rotation = 0;               // Variables for the swing results
  for (int i = 0; i < HISTORY; i++) {                       // Look at every stored IMU sample
    if (gyroHistory[i] > peakDps) peakDps = gyroHistory[i]; // Find the fastest rotation
    if (accelHistory[i] > peakG) peakG = accelHistory[i];   // Find the biggest acceleration
  }                                                         // End of peak search
  for (int k = 1; k < HISTORY; k++) {                       // Add up rotation over the swing, in time order
    int cur  = (historyIndex + k) % HISTORY;                // Index of this sample (oldest to newest)
    int prev = (historyIndex + k - 1) % HISTORY;            // Index of the sample before it
    float dt = (timeHistory[cur] - timeHistory[prev]) / 1e6f; // Time between the two samples, in seconds
    if (dt > 0 && dt < 0.05f) rotation += gyroHistory[cur] * dt; // Speed x time = degrees turned (skip bad gaps)
  }                                                         // End of rotation sum
  s.peakDps = peakDps;                                      // Store the fastest rotation
  s.peakG = peakG;                                          // Store the biggest acceleration
  s.rotationDeg = rotation;                                 // Store the total rotation
  s.speedKmh = peakDps * (PI / 180.0f) * PIVOT_TO_SWEETSPOT_M * 3.6f; // deg/s -> rad/s, x radius = m/s, x 3.6 = km/h
  float aSize = sqrtf(lastAx*lastAx + lastAy*lastAy + lastAz*lastAz); // Size of the latest acceleration
  s.angleDeg = (aSize > 0.01f) ? degrees(acosf(fabsf(lastAx) / aSize)) : 0; // Rough bat angle (assumes IMU x axis runs along the blade)
  for (int i = 0; i < 8; i++) s.fsr[i] = peakFsr[i];        // Store each sensor's peak reading
  findWhere(peakFsr, s.where, s.lean);                      // Work out where it hit and which side leaned
  bool goodSpot = strstr(s.where, "MIDDLE") || strcmp(s.where, "BOTTOM CENTRE") == 0; // Placeholder sweet spot: middle or bottom centre
  s.good = (goodSpot && s.speedKmh >= MIN_GOOD_SPEED_KMH) ? 1 : 0; // Good = good spot AND fast enough
  return s;                                                 // Give back the finished shot
}                                                           // End of analyseShot

// ---------------- SEND THE SHOT TO THE APP ----------------
void sendToApp(const ShotData &s) {                         // Sends one shot as JSON over Bluetooth
  if (!appConnected) return;                                // Skip if no app is connected
  char json[240];                                           // Text buffer for the JSON message
  snprintf(json, sizeof(json),                              // Build the JSON text
    "{\"shot\":%u,\"speed_kmh\":%d,\"gyro_peak_dps\":%d,\"accel_peak_g\":%.1f,\"bat_angle_deg\":%d,"  // First part (max ~213 chars total, fits one BLE packet)
    "\"rotation_deg\":%d,\"fsr\":[%u,%u,%u,%u,%u,%u,%u,%u],"                                     // Second part of the format
    "\"where\":\"%s\",\"lean\":\"%s\",\"good\":%s}",                                              // Third part of the format
    s.shot, (int)s.speedKmh, (int)s.peakDps, s.peakG, (int)s.angleDeg,                            // Values for the first part
    (int)s.rotationDeg, s.fsr[0], s.fsr[1], s.fsr[2], s.fsr[3],                                   // Values for the second part
    s.fsr[4], s.fsr[5], s.fsr[6], s.fsr[7],                                                       // Remaining FSR values
    s.where, s.lean, s.good ? "true" : "false");                                                  // Values for the third part
  shotChar->setValue((uint8_t *)json, strlen(json));        // Put the JSON into the BLE characteristic
  shotChar->notify();                                       // Push it to the app
}                                                           // End of sendToApp

// ---------------- SEND A CONFIRMED SHOT EVERYWHERE ----------------
void sendShot(ShotData &s) {                                // Sends a real (not tap) shot to the wrist and the app
  s.shot = ++shotCount;                                     // Only real shots get a shot number
  esp_now_send(broadcastMac, (uint8_t *)&s, sizeof(s));     // Send the shot to the wrist unit
  delay(15);                                                // Short gap so WiFi and Bluetooth don't clash
  sendToApp(s);                                             // Send the shot to the app
  Serial.printf("Shot %u: %.0f km/h, %s %s, good %u\n", s.shot, s.speedKmh, s.where, s.lean, s.good); // Print a summary
}                                                           // End of sendShot

// ---------------- SETUP (runs once at power on) ----------------
void setup() {                                              // Arduino setup function
  Serial.begin(115200);                                     // Start the serial monitor for debugging
  analogReadResolution(12);                                 // Make analog readings 0-4095
  for (int i = 0; i < HISTORY; i++) {                       // Clear the IMU history
    gyroHistory[i] = 0;                                     // No rotation yet
    accelHistory[i] = 0;                                    // No acceleration yet
    timeHistory[i] = micros();                              // Set all times to now
  }                                                         // End of clearing loop
  setupIMU();                                               // Start the IMU
  setupEspNow();                                            // Start ESP NOW (link to the wrist unit)
  setupBLE();                                               // Start Bluetooth (link to the app)
  Serial.println("STRYK bat ready");                        // Say we are ready
}                                                           // End of setup

// ---------------- LOOP (runs over and over) ----------------
void loop() {                                               // Arduino loop function
  readIMU();                                                // Take one IMU reading and store it in the history
  uint16_t now[8];                                          // Space for the current FSR readings
  int biggest = readAllFSR(now);                            // Read all FSRs and get the largest
  bool settled = millis() - lastHitMs > SETTLE_MS;          // True once the last hit has finished ringing
  if (biggest > IMPACT_THRESHOLD && settled) {              // A new hard hit
    uint16_t peak[8];                                       // Space for each sensor's peak during the hit
    memcpy(peak, now, sizeof(peak));                        // Start the peaks with the current readings
    unsigned long start = millis();                         // Remember when the hit started
    while (millis() - start < CAPTURE_MS) {                 // Keep reading for the capture window
      uint16_t v[8];                                        // Space for a fresh reading
      readAllFSR(v);                                        // Read all FSRs again
      for (int i = 0; i < 8; i++) if (v[i] > peak[i]) peak[i] = v[i]; // Keep the highest value per sensor
    }                                                       // End of capture window
    bool quickRepeat = (lastHitMs != 0) && (millis() - lastHitMs < TAP_WINDOW_MS); // Did this come soon after the last hit?
    hitsInBurst = quickRepeat ? hitsInBurst + 1 : 1;        // Count hits in a quick burst (or start a new count)
    lastHitMs = millis();                                   // Remember when this hit happened
    pending = analyseShot(peak);                            // Work out the shot details straight away (swing data is fresh)
    havePending = true;                                     // Hold it until we know it wasn't a tap
  }                                                         // End of new hit handling
  if (havePending && millis() - lastHitMs > TAP_WINDOW_MS) {// Things have gone quiet, so decide what the hit was
    bool wasTapping = hitsInBurst >= 2;                     // 2 or more quick hits in a row = tapping the bat on the ground
    bool noSwing = pending.peakDps < MIN_SWING_DPS;         // Hardly any swing = a tap, not a shot
    if (wasTapping || noSwing) {                            // It was a tap
      Serial.println("Ignored: ground tap");                // Note it on the serial monitor, but don't count it
    } else {                                                // It was a real shot
      sendShot(pending);                                    // Send it to the wrist unit and the app
    }                                                       // End of tap check
    havePending = false;                                    // Nothing waiting any more
    hitsInBurst = 0;                                        // Reset the burst counter
  }                                                         // End of decision
  delay(2);                                                 // Wait 2 ms, giving about 500 readings per second
}                                                           // End of loop
