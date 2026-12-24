/*
  FSR (force sensitive resistor) test - ESP32

  Wiring:
    3V3 ---- FSR ----+---- 10k resistor ---- GND
                     |
                  GPIO 34

  Use 3V3, not 5V. GPIO 34 is an ADC1 pin, so it still works with Wi-Fi / ESP-NOW on.
  Open the Serial Plotter at 115200 baud: near 0 untouched, rising as you press.

  Note: delay(50) is fine for checking the wiring, but too slow to catch a ball impact.
*/

const int FSR_PIN = 34;

void setup() {
  Serial.begin(115200);
}

void loop() {
  Serial.println(analogRead(FSR_PIN));  // 0 to 4095
  delay(50);
}
