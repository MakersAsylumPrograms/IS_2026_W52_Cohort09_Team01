// STRYK - WRIST CODE v3.1 (portrait screen, bat drawn to scale)
// Same message as wrist v2, so it works with bat code v2.2. Only the screen changed:
// it is now drawn standing up (64 wide x 128 tall) to match the watch case.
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

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R1, U8X8_PIN_NONE);

// If everything shows UPSIDE DOWN on the watch, change this to true and upload again.
const bool FLIP_SCREEN = false;
const int W = 64;            // screen width when standing up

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

// ---------------- DRAWING (portrait: 64 wide x 128 tall) ----------------
//  +------------------+
//  |   PERFECT!       |  rating in a white bar
//  +-----------+------+
//  |  (emoji)  |  ||  |
//  | SPEED     | bat  |  tall bat on the right with
//  |  26       |      |  the blinking hit spot
//  | km/h      |  o   |
//  |           |      |
//  | Sweet spot|      |
//  +-----------+------+
const int M = 6;                        // side margin for messages
const int COL_W = 44;                   // left column width
// Bat drawn to scale: handle about 1/3 of the length, blade about 5x longer than wide
const int BAT_X = 48;                   // bat on the right
const int BAT_W = 14;
const int HANDLE_TOP = 19;
const int HANDLE_W = 6;
const int BLADE_TOP = 55;
const int BLADE_H = 72;
const int BLADE_MM = 108;               // real blade width
const int LENGTH_MM = 350;              // sticker to toe

// mm on the real bat -> pixels on the drawing
int batPx(int xMm) { return BAT_X + 1 + xMm * (BAT_W - 2) / BLADE_MM; }
int batPy(int yMm) { return BLADE_TOP + 10 + yMm * (BLADE_H - 14) / LENGTH_MM; }

// the 8 sensors (same positions as the bat code)
const uint8_t FSR_X[8] = {28, 78, 43, 63, 43, 63, 28, 78};
const uint16_t FSR_Y[8] = {22, 22, 95, 145, 195, 245, 318, 318};

void drawBat(bool showDot) {
  int hx = BAT_X + (BAT_W - HANDLE_W) / 2;
  u8g2.drawRBox(hx, HANDLE_TOP, HANDLE_W, BLADE_TOP - HANDLE_TOP + 1, 2);   // handle
  u8g2.setDrawColor(0);                                                    // grip lines
  for (int y = HANDLE_TOP + 4; y < BLADE_TOP - 12; y += 4) u8g2.drawHLine(hx + 1, y, HANDLE_W - 2);
  u8g2.setDrawColor(1);
  u8g2.drawRFrame(BAT_X, BLADE_TOP, BAT_W, BLADE_H, 3);   // blade
  u8g2.drawHLine(BAT_X + 2, BLADE_TOP + 7, BAT_W - 4);    // sticker line
  if (showDot && shot.type == MSG_SHOT) {
    int x = constrain(batPx(shot.xMm), BAT_X + 4, BAT_X + BAT_W - 5);
    int y = constrain(batPy(shot.yMm), BLADE_TOP + 4, BLADE_TOP + BLADE_H - 5);
    u8g2.drawDisc(x, y, 3);
  }
}

void drawFace(int x, int y, int face) { // the emoji, 11 px radius
  const uint8_t LOWER = U8G2_DRAW_LOWER_LEFT | U8G2_DRAW_LOWER_RIGHT;
  const uint8_t UPPER = U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT;
  u8g2.drawCircle(x, y, 11);
  if (face == 4) {                      // X eyes
    for (int side = -4; side <= 4; side += 8) {
      u8g2.drawLine(x + side - 2, y - 5, x + side + 2, y - 1);
      u8g2.drawLine(x + side - 2, y - 1, x + side + 2, y - 5);
    }
  } else {
    u8g2.drawDisc(x - 4, y - 3, 1);
    u8g2.drawDisc(x + 4, y - 3, 1);
  }
  switch (face) {
    case 0: u8g2.drawDisc(x, y + 1, 6, LOWER); break;     // big grin
    case 1: u8g2.drawCircle(x, y + 1, 5, LOWER); break;   // smile
    case 2: u8g2.drawHLine(x - 4, y + 5, 9); break;       // neutral
    case 3: u8g2.drawCircle(x, y + 9, 5, UPPER); break;   // sad
    case 4: u8g2.drawCircle(x, y + 5, 2); break;          // shocked
  }
}

void drawCentred(int y, const char* text) {
  u8g2.drawStr((W - u8g2.getStrWidth(text)) / 2, y, text);
}

// Writes text in a column of width maxW, one word per line when it doesn't fit.
// Returns the y of the next free line.
int drawWords(int x, int y, int maxW, int lineH, const char* text, bool centre) {
  char buf[32];
  strncpy(buf, text, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;
  char line[32] = "";
  char* word = strtok(buf, " ");
  while (word) {
    char tryLine[64];
    snprintf(tryLine, sizeof(tryLine), "%s%s%s", line, line[0] ? " " : "", word);
    if (line[0] && u8g2.getStrWidth(tryLine) > maxW) {   // line full: print it, start a new one
      u8g2.drawStr(centre ? x + (maxW - u8g2.getStrWidth(line)) / 2 : x, y, line);
      y += lineH;
      strcpy(line, word);
    } else {
      strcpy(line, tryLine);
    }
    word = strtok(nullptr, " ");
  }
  if (line[0]) {
    u8g2.drawStr(centre ? x + (maxW - u8g2.getStrWidth(line)) / 2 : x, y, line);
    y += lineH;
  }
  return y;
}

// Centres text in the left column, so it sits the same distance from the edge and the bat
void drawInColumn(int y, const char* text) {
  u8g2.drawStr((BAT_X - u8g2.getStrWidth(text)) / 2, y, text);
}

void drawLabel(int y, const char* text) {           // small heading
  u8g2.setFont(u8g2_font_4x6_tr);
  drawInColumn(y, text);
}

void drawShot(bool showDot) {
  char num[8];
  int kmh = shot.kmh == NO_SPEED ? 0 : shot.kmh;
  if (shot.kmh == NO_SPEED || shot.type == MSG_MISS) strcpy(num, "--");
  else snprintf(num, sizeof(num), "%d", kmh);

  u8g2.clearBuffer();

  // rating: black text in a white bar
  u8g2.drawRBox(0, 0, W, 16, 3);
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_7x14B_tr);
  drawCentred(13, ratingName[shot.rating]);
  u8g2.setDrawColor(1);

  // left column: emoji, speed, zone, with space between each
  drawFace(BAT_X / 2, 33, shot.rating);

  drawLabel(58, "SPEED");
  u8g2.setFont(strlen(num) > 2 ? u8g2_font_logisoso16_tn : u8g2_font_logisoso20_tn);  // 3 digits: smaller so it clears the bat
  drawInColumn(82, num);
  u8g2.setFont(u8g2_font_5x8_tr);
  drawInColumn(92, "km/h");

  u8g2.setFont(u8g2_font_6x10_tr);                  // where it hit, e.g. "Sweet spot"
  drawWords(0, 112, BAT_X, 11, shot.type == MSG_MISS ? "Missed" : shot.zone, true);

  // right: the bat
  drawBat(showDot);

  u8g2.sendBuffer();
}

void showMessage(const char* line1, const char* line2) {
  Serial.printf("%s - %s\n", line1, line2);
  u8g2.clearBuffer();
  u8g2.drawRBox(0, 0, W, 16, 3);            // same white bar as the shot screen
  u8g2.setDrawColor(0);
  u8g2.setFont(u8g2_font_7x14B_tr);
  drawCentred(13, "STRYK");
  u8g2.setDrawColor(1);
  int y = drawWords(0, 50, W, 16, line1, true);   // what's happening
  u8g2.drawHLine(M + 10, y + 2, W - 2 * M - 20);
  u8g2.setFont(u8g2_font_6x10_tr);
  drawWords(0, y + 22, W, 13, line2, true);       // what to do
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
  u8g2.setDisplayRotation(FLIP_SCREEN ? U8G2_R3 : U8G2_R1);   // stand the screen up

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