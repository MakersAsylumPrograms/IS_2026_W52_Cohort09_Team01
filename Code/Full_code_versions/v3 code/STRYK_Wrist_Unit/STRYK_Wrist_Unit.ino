// STRYK - WRIST CODE v2
// USE WITH THE v2 BAT CODE. The message changed, so old and new don't mix.
// Board: XIAO_ESP32C3   Library: U8g2 by oliver
// Wiring: OLED SDA -> D4, SCL -> D5, VCC -> 3V3, GND -> GND

#include <Wire.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#if !CONFIG_IDF_TARGET_ESP32C3
#error "This is the WRIST code. Select XIAO_ESP32C3 and the XIAO's port."
#endif

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

const uint8_t SET_ID = 1;    // same number in the bat code

// ---------------- MESSAGE FROM THE BAT (must match the bat code) ----------------
enum { MSG_ALIVE, MSG_SHOT, MSG_MISS };
const uint16_t NO_SPEED = 65535;     // sent when the bat's IMU isn't working
struct __attribute__((packed)) Packet {
  uint8_t  setId;
  uint8_t  type;
  uint8_t  imuOk;
  uint16_t id;
  uint16_t kmh;
  uint8_t  rating;       // 0 perfect, 1 good, 2 okay, 3 weak, 4 missed
  uint16_t xMm;
  uint16_t yMm;
  char     zone[12];
};
const char* const ratingName[5] = {"PERFECT!", "GOOD", "OKAY", "WEAK", "MISSED!"};

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Packet incoming;
bool gotShot = false;
bool batImuOk = false;
unsigned long lastPacket = 0;
uint16_t lastId = 0;
bool haveId = false;

Packet shot;              // the shot on screen
bool blinkOn = true;
unsigned long lastBlink = 0;
unsigned long shotTime = 0;
int screen = 0;           // 0 start, 1 no bat, 2 IMU problem, 3 ready, 4 shot

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
#else
void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
#endif
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (p.setId != SET_ID) return;        // from someone else's bat
  p.zone[sizeof(p.zone) - 1] = 0;
  portENTER_CRITICAL(&lock);
  lastPacket = millis();
  batImuOk = p.imuOk;
  if ((p.type == MSG_SHOT || p.type == MSG_MISS) && (!haveId || p.id != lastId) && p.rating < 5) {
    lastId = p.id;
    haveId = true;
    incoming = p;
    gotShot = true;
  }
  portEXIT_CRITICAL(&lock);
}

// ---------------- DRAWING ----------------
void drawBat(bool showDot) {
  u8g2.drawBox(10, 0, 5, 8);            // handle
  u8g2.drawRFrame(2, 8, 21, 56, 2);     // blade
  if (showDot && shot.type == MSG_SHOT) {
    int x = 2 + shot.xMm / 5;           // mm to pixels
    int y = 17 + shot.yMm * 46L / 350;
    u8g2.drawDisc(constrain(x, 6, 18), constrain(y, 12, 59), 3);
  }
}

void drawFace(int x, int y, int face) { // the emoji
  const uint8_t LOWER = U8G2_DRAW_LOWER_LEFT | U8G2_DRAW_LOWER_RIGHT;
  const uint8_t UPPER = U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT;
  u8g2.drawCircle(x, y, 14);
  if (face == 4) {                      // X eyes
    for (int side = -5; side <= 5; side += 10) {
      u8g2.drawLine(x + side - 2, y - 6, x + side + 2, y - 2);
      u8g2.drawLine(x + side - 2, y - 2, x + side + 2, y - 6);
    }
  } else {
    u8g2.drawDisc(x - 5, y - 4, 1);
    u8g2.drawDisc(x + 5, y - 4, 1);
  }
  switch (face) {
    case 0: u8g2.drawDisc(x, y + 2, 7, LOWER); break;     // big grin
    case 1: u8g2.drawCircle(x, y + 2, 6, LOWER); break;   // smile
    case 2: u8g2.drawHLine(x - 5, y + 6, 11); break;      // neutral
    case 3: u8g2.drawCircle(x, y + 10, 6, UPPER); break;  // sad
    case 4: u8g2.drawCircle(x, y + 7, 3); break;          // shocked
  }
}

void drawShot(bool showDot) {
  char text[16];
  int kmh = shot.kmh == NO_SPEED ? 0 : shot.kmh;
  if (shot.kmh == NO_SPEED) strcpy(text, "-- km/h");
  else snprintf(text, sizeof(text), "%d km/h", kmh);
  u8g2.clearBuffer();
  drawBat(showDot);
  u8g2.setFont(u8g2_font_7x14B_tr);
  u8g2.drawStr(28, 12, ratingName[shot.rating]);
  u8g2.setFont(u8g2_font_6x12_tr);
  u8g2.drawStr(28, 27, shot.zone);
  drawFace(111, 15, shot.rating);
  u8g2.setFont(u8g2_font_ncenB14_tr);
  u8g2.drawStr(28, 49, text);
  u8g2.drawFrame(28, 55, 98, 8);        // speed bar, full at 120 km/h
  u8g2.drawBox(30, 57, constrain(kmh, 0, 120) * 94 / 120, 4);
  u8g2.sendBuffer();
}

void showMessage(const char* line1, const char* line2) {
  Serial.printf("%s - %s\n", line1, line2);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_7x14B_tr);
  u8g2.drawStr(5, 25, line1);
  u8g2.setFont(u8g2_font_6x12_tr);
  u8g2.drawStr(5, 45, line2);
  u8g2.sendBuffer();
}

// ---------------- MAIN ----------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("STRYK WRIST starting");
  Wire.begin(6, 7);                     // SDA = D4, SCL = D5
  Wire.beginTransmission(0x3C);
  if (Wire.endTransmission() != 0) Serial.println("OLED not found: check SDA = D4, SCL = D5, 3V3, GND");
  u8g2.begin();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);        // keep listening all the time
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) Serial.println("ESP-NOW failed");
  esp_now_register_recv_cb(onReceive);
}

void loop() {
  portENTER_CRITICAL(&lock);
  bool fresh = gotShot;
  if (fresh) shot = incoming;
  gotShot = false;
  bool connected = lastPacket != 0 && millis() - lastPacket < 4000;
  bool imuOk = batImuOk;
  portEXIT_CRITICAL(&lock);

  if (fresh) {
    screen = 4;
    blinkOn = true;
    lastBlink = shotTime = millis();
    Serial.printf("%s  %s  %d km/h\n", ratingName[shot.rating], shot.zone, shot.kmh == NO_SPEED ? 0 : shot.kmh);
    drawShot(true);
  } else if (!connected) {
    if (screen != 1) showMessage("Bat not found", "Turn the bat on");
    screen = 1;
  } else if (!imuOk && (screen != 4 || millis() - shotTime > 5000)) {  // show the shot for 5 s first
    if (screen != 2) showMessage("IMU problem", "Check bat wiring");
    screen = 2;
  } else if (screen != 4) {
    if (screen != 3) showMessage("Ready!", "Play a shot");
    screen = 3;
  } else if (millis() - lastBlink > 400) {   // blink the hit spot
    lastBlink = millis();
    blinkOn = !blinkOn;
    drawShot(blinkOn);
  }
  delay(10);
}
