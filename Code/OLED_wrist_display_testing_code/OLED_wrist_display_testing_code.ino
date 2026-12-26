#include <Wire.h>
#include <U8g2lib.h>

const int SDA_PIN = 6;   // XIAO D4   (WROOM: 21)
const int SCL_PIN = 7;   // XIAO D5   (WROOM: 22)

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// Where the dot appears on the bat for each sensor (1 to 8)
const int sensorX[8] = {7, 17, 10, 14, 10, 14, 7, 17};
const int sensorY[8] = {20, 20, 29, 36, 43, 49, 59, 59};

struct Shot {
  int sensor;           // 1 to 8, 0 = missed
  const char* rating;   // max 9 letters
  const char* zone;     // max 10 letters
  int face;             // 0 grin, 1 smile, 2 neutral, 3 sad, 4 shocked
  int speed;            // km/h
};

// Fake test data
Shot shots[] = {
  {1, "WEAK",     "High left",  3, 48},
  {2, "WEAK",     "High right", 3, 52},
  {3, "OKAY",     "Upper mid",  2, 66},
  {4, "GOOD",     "Middle",     1, 81},
  {5, "PERFECT!", "Sweet spot", 0, 98},
  {6, "GOOD",     "Low middle", 1, 85},
  {7, "WEAK",     "Toe left",   3, 60},
  {8, "WEAK",     "Toe right",  3, 57},
  {0, "MISSED!",  "No contact", 4, 105},
};
const int SHOT_COUNT = sizeof(shots) / sizeof(shots[0]);

void drawBat(int hitSensor, bool showHit) {
  u8g2.drawBox(10, 0, 5, 8);            // handle
  u8g2.drawRFrame(2, 8, 21, 56, 2);     // blade

  if (showHit && hitSensor > 0) {
    u8g2.drawDisc(sensorX[hitSensor - 1], sensorY[hitSensor - 1], 3);   // hit spot
  }
}

void drawFace(int x, int y, int face) {
  const uint8_t LOWER = U8G2_DRAW_LOWER_LEFT | U8G2_DRAW_LOWER_RIGHT;
  const uint8_t UPPER = U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT;

  u8g2.drawCircle(x, y, 14);

  if (face == 4) {                      // X eyes
    for (int side = -5; side <= 5; side += 10) {
      u8g2.drawLine(x + side - 2, y - 6, x + side + 2, y - 2);
      u8g2.drawLine(x + side - 2, y - 2, x + side + 2, y - 6);
    }
  } else {                              // normal eyes
    u8g2.drawDisc(x - 5, y - 4, 1);
    u8g2.drawDisc(x + 5, y - 4, 1);
  }

  switch (face) {                       // mouth
    case 0: u8g2.drawDisc(x, y + 2, 7, LOWER); break;
    case 1: u8g2.drawCircle(x, y + 2, 6, LOWER); break;
    case 2: u8g2.drawHLine(x - 5, y + 6, 11); break;
    case 3: u8g2.drawCircle(x, y + 10, 6, UPPER); break;
    case 4: u8g2.drawCircle(x, y + 7, 3); break;
  }
}

void drawShot(int i, bool showHit) {
  u8g2.clearBuffer();

  drawBat(shots[i].sensor, showHit);

  u8g2.setFont(u8g2_font_7x14B_tr);
  u8g2.drawStr(28, 12, shots[i].rating);
  u8g2.setFont(u8g2_font_6x12_tr);
  u8g2.drawStr(28, 27, shots[i].zone);

  drawFace(111, 15, shots[i].face);

  char text[16];
  snprintf(text, sizeof(text), "%d km/h", shots[i].speed);
  u8g2.setFont(u8g2_font_ncenB14_tr);
  u8g2.drawStr(28, 49, text);

  // Speed bar, full at 120 km/h
  int width = constrain(shots[i].speed, 0, 120) * 94 / 120;
  u8g2.drawFrame(28, 55, 98, 8);
  u8g2.drawBox(30, 57, width, 4);

  u8g2.sendBuffer();
}

void setup() {
  Wire.begin(SDA_PIN, SCL_PIN);
  u8g2.begin();
}

void loop() {
  for (int i = 0; i < SHOT_COUNT; i++) {
    for (int blink = 0; blink < 6; blink++) {
      drawShot(i, blink % 2 == 0);
      delay(500);
    }
  }
}
