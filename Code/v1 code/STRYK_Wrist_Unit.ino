// =====================================================================
// STRYK - WRIST UNIT (Seeed Studio XIAO ESP32C3 + Waveshare 1.69in LCD) // Project name and which board this file is for
// Receives each shot from the bat over ESP NOW and shows it on the LCD // What this program does
// with an emoji, the bat speed, where the ball hit and which side was  // What this program shows, line 1
// harder.                                                              // What this program shows, line 2
// Libraries to install (Arduino IDE > Library Manager):                // Setup instructions start here
//   - "Adafruit ST7735 and ST7789 Library"                             // Screen driver library
//   - "Adafruit GFX Library"                                           // Drawing library (shapes and text)
// Board: "XIAO_ESP32C3".                                               // Board to pick in the Arduino IDE
// =====================================================================

#include <Arduino.h>                // Core Arduino functions
#include <WiFi.h>                   // WiFi library, needed to switch on the radio for ESP NOW
#include <esp_now.h>                // ESP NOW library, receives data from the bat
#include <esp_wifi.h>               // Low level WiFi control, used to fix the radio channel
#include <SPI.h>                    // SPI library, used to talk to the screen
#include <Adafruit_GFX.h>           // Drawing functions (text, circles, rectangles)
#include <Adafruit_ST7789.h>        // Driver for the ST7789V2 screen chip

// ---------------- PIN SETTINGS (same as the wiring diagram) ----------------
#define TFT_CS   D1                 // LCD CS  -> XIAO D1
#define TFT_DC   D3                 // LCD DC  -> XIAO D3
#define TFT_RST  D0                 // LCD RST -> XIAO D0
#define TFT_BL   D6                 // LCD BL (backlight) -> XIAO D6
// LCD DIN -> D10 (MOSI) and LCD CLK -> D8 (SCK) are the XIAO's hardware SPI pins, so they are set automatically

// ---------------- SHOT DATA (must match the bat unit code exactly) ----------------
typedef struct __attribute__((packed)) {  // "packed" stops the compiler adding gaps, so both boards agree
  uint16_t shot;          // Shot number since switch on
  float    speedKmh;      // Estimated bat speed in km/h
  float    peakDps;       // Peak rotation speed of the bat in degrees per second
  float    peakG;         // Peak acceleration in g
  float    angleDeg;      // Approximate bat angle from vertical at impact
  float    rotationDeg;   // Total rotation of the bat during the swing
  uint16_t fsr[8];        // Peak reading of each force sensor
  char     where[16];     // Where it hit, e.g. "BOTTOM CENTRE", "TOP LEFT", "MIDDLE CENTRE"
  char     lean[8];       // Which side was harder when both were hit: "LEFT", "RIGHT" or "" (even)
  uint8_t  good;          // 1 = good shot, 0 = needs improvement
} ShotData;               // Name of this data type

// ---------------- GLOBAL OBJECTS AND VARIABLES ----------------
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST); // The screen object using hardware SPI
volatile bool newShot = false;      // Set to true when a shot arrives ("volatile" because it changes in the radio callback)
ShotData latest;                    // The most recent shot received

// ---------------- WHEN A SHOT ARRIVES OVER ESP NOW ----------------
void handlePacket(const uint8_t *data, int len) {           // Shared code for both ESP32 library versions
  if (len != sizeof(ShotData)) return;                      // Ignore anything that is not a shot (wrong size)
  memcpy((void *)&latest, data, sizeof(ShotData));          // Copy the received bytes into our shot variable
  newShot = true;                                           // Tell the main loop there is a new shot to draw
}                                                           // End of handlePacket

#if ESP_ARDUINO_VERSION_MAJOR >= 3                          // If you have ESP32 board package version 3 or newer
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) { // Newer callback format
  handlePacket(data, len);                                  // Pass the data to the shared handler
}                                                           // End of onReceive (new version)
#else                                                       // If you have an older board package (version 2)
void onReceive(const uint8_t *mac, const uint8_t *data, int len) { // Older callback format
  handlePacket(data, len);                                  // Pass the data to the shared handler
}                                                           // End of onReceive (old version)
#endif                                                      // End of the version check

// ---------------- DRAW A FACE EMOJI ----------------
void drawFace(bool happy) {                                 // Draws a smiley (good shot) or a frown (bad shot)
  int cx = 120, cy = 90, r = 45;                            // Centre and size of the face
  tft.fillCircle(cx, cy, r, ST77XX_YELLOW);                 // Yellow face
  tft.fillCircle(cx - 16, cy - 13, 6, ST77XX_BLACK);        // Left eye
  tft.fillCircle(cx + 16, cy - 13, 6, ST77XX_BLACK);        // Right eye
  for (int a = 30; a <= 150; a += 3) {                      // Go round part of a circle to draw the mouth
    float rad = a * PI / 180.0;                             // Convert the angle to radians
    int mx = cx + cos(rad) * 25;                            // Mouth point x
    int my = happy ? cy + 5 + sin(rad) * 18                 // Happy: curve goes down (smile)
                   : cy + 32 - sin(rad) * 13;               // Sad: curve goes up (frown)
    tft.fillCircle(mx, my, 3, ST77XX_BLACK);                // Draw a thick dot to build the mouth line
  }                                                         // End of mouth loop
}                                                           // End of drawFace

// ---------------- DRAW THE WHOLE SHOT SCREEN ----------------
void drawShot(const ShotData &s) {                          // Shows one shot on the screen
  tft.fillScreen(s.good ? 0x0320 : 0x6000);                 // Background: dark green for good, dark red for bad
  tft.setTextColor(ST77XX_WHITE);                           // White text
  tft.setTextSize(2);                                       // Medium text
  tft.setCursor(10, 10);                                    // Top left corner
  tft.printf("STRYK  #%u", s.shot);                         // Title and shot number
  drawFace(s.good);                                         // Draw the emoji face
  tft.setCursor(10, 145);                                   // Below the face
  if (s.good) {                                             // Good shot message
    tft.println("Kudos!");                                  // First line
    tft.setCursor(10, 165);                                 // Next line
    tft.println("That's a shot!!");                         // Second line
  } else {                                                  // Bad shot message
    tft.println("Keep going!");                             // First line
    tft.setCursor(10, 165);                                 // Next line
    tft.println(s.speedKmh < 60 ? "Swing faster" : "Find the middle"); // Tip: speed if too slow, otherwise aim
  }                                                         // End of message choice
  tft.setTextSize(3);                                       // Big text for the speed
  tft.setCursor(10, 192);                                   // Position for the speed
  tft.printf("%.0f km/h", s.speedKmh);                      // Show the bat speed
  tft.setTextSize(2);                                       // Medium text for where it hit
  tft.setCursor(10, 228);                                   // Near the bottom of the screen
  tft.print(s.where);                                       // Show where the ball hit, e.g. "BOTTOM CENTRE"
  if (strlen(s.lean) > 0) {                                 // If one side was clearly harder
    tft.setCursor(10, 252);                                 // Line below
    tft.printf("More %s side", s.lean);                     // e.g. "More LEFT side"
  }                                                         // End of lean check
}                                                           // End of drawShot

// ---------------- SETUP (runs once at power on) ----------------
void setup() {                                              // Arduino setup function
  Serial.begin(115200);                                     // Start the serial monitor for debugging
  pinMode(TFT_BL, OUTPUT);                                  // Backlight pin is an output
  digitalWrite(TFT_BL, HIGH);                               // Turn the backlight on
  tft.init(240, 280);                                       // Start the 240 x 280 screen
  tft.setRotation(0);                                       // Portrait orientation
  tft.fillScreen(ST77XX_BLACK);                             // Clear the screen to black
  tft.setTextColor(ST77XX_WHITE);                           // White text
  tft.setTextSize(3);                                       // Big text
  tft.setCursor(55, 100);                                   // Roughly centred
  tft.println("STRYK");                                     // Show the project name
  tft.setTextSize(2);                                       // Medium text
  tft.setCursor(25, 150);                                   // Below the name
  tft.println("Waiting for bat");                           // Waiting message
  WiFi.mode(WIFI_STA);                                      // Put the radio in station mode (needed for ESP NOW)
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);           // Use WiFi channel 1 (same as the bat)
  if (esp_now_init() != ESP_OK) {                           // Start ESP NOW and check it worked
    tft.setCursor(25, 180);                                 // Below the waiting message
    tft.println("Radio error");                             // Show an error on screen
    return;                                                 // Stop setup here
  }                                                         // End of error check
  esp_now_register_recv_cb(onReceive);                      // Tell ESP NOW to call onReceive when data arrives
  Serial.println("STRYK wrist ready");                      // Say we are ready
}                                                           // End of setup

// ---------------- LOOP (runs over and over) ----------------
void loop() {                                               // Arduino loop function
  if (newShot) {                                            // A new shot has arrived
    newShot = false;                                        // Clear the flag so we only draw it once
    ShotData copy;                                          // Local copy so the data can't change while drawing
    memcpy(&copy, (const void *)&latest, sizeof(copy));     // Copy the latest shot
    drawShot(copy);                                         // Draw it on the screen
  }                                                         // End of new shot check
  delay(10);                                                // Small pause so the loop doesn't run flat out
}                                                           // End of loop
