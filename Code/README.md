# STRYK code

All Arduino code for STRYK. Each sketch is in its own folder so it opens straight in the Arduino IDE.

## Final versions

| Folder | What it is |
|---|---|
| `v1 code` | First version of the bat and wrist code. |
| `v2 code` | `Bat_Final.ino` (ESP32 WROOM in the bat) and `Wrist_Final.ino` (XIAO ESP32C3 on the wrist). The bat reads the FSRs and IMU and sends each shot to the wrist over ESP-NOW and to the app over Bluetooth. |
| `v3 code` | Bat code v2.1 and wristband code v2, the latest versions. Same idea as v2 with better IMU handling, miss detection and self-checks. |

## Test code

| Folder | What it does |
|---|---|
| `FSR_and_IMU_testing_code` | Whole-bat test on the ESP32: prints all 8 FSR readings and which are pressed, finds the IMU (address 0x6A/0x6B, chip ID 0x6B) and prints total turn speed (deg/s) and gravity (g). Says if the IMU is missing or lost. |
| `IMU_register_testing_code` | IMU only: sets +/-16 g and +/-4000 deg/s and prints acceleration and rotation on all 3 axes every 2 seconds. |
| `OLED_wrist_display_testing_code` | Wrist display test with fake data: cycles through 9 made-up shots on the SH1106 OLED (rating, zone, face, speed bar and a blinking hit spot on a small bat). No sensors needed. |
| `FSR_testing_code` | Tests the force sensors on their own. |
| `7semi_IMU_testing_code` | Tests the 7Semi IMU board. |
| `LSM6DSV16X_testing_code` | Tests an LSM6DSV16X IMU. |
| `MPU6050_testing_code` | Tests the MPU6050 IMU we tried first. |
| `I2C_scanner_code` | Lists the address of every I2C device connected, to check the IMU and OLED are wired. |

## Wiring

| Part | Pins |
|---|---|
| FSRs 1 to 8 | GPIO 36, 39, 34, 35, 32, 33, 25, 26 (top left, top right, upper mid, middle, sweet spot, low middle, toe left, toe right) |
| IMU (bat) | SDA 21, SCL 22. SDO on GPIO 19 and CS on GPIO 18, both held HIGH |
| OLED (wrist) | SDA D4, SCL D5, VCC 3V3, GND |
