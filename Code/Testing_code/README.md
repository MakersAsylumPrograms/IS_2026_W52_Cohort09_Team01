# Testing code

Small sketches we used to test each part on its own before putting the full code together. Sorted newest first.

| Folder | Added | What it does |
|---|---|---|
| `STRYK_IMU_Test` | 27 Dec (NEW) | Checks the bat's motion sensor step by step: twist, 90 degree turn and hard swings, then prints a results box. We used it while calibrating the speed. |
| `FSR_and_IMU_testing_code` | 26 Dec | Whole-bat test on the ESP32: prints all 8 FSR readings and which are pressed, finds the IMU (address 0x6A/0x6B, chip ID 0x6B) and prints total turn speed (deg/s) and gravity (g). Says if the IMU is missing or lost. |
| `IMU_register_testing_code` | 26 Dec | IMU only: sets +/-16 g and +/-4000 deg/s and prints acceleration and rotation on all 3 axes every 2 seconds. |
| `OLED_wrist_display_testing_code` | 26 Dec | Wrist screen test with fake data: cycles through 9 made-up shots on the SH1106 OLED (rating, zone, face, speed bar and a blinking hit spot). No sensors needed. |
| `7semi_IMU_testing_code` | 24 Dec | Tests the 7Semi IMU board. |
| `LSM6DSV16X_testing_code` | 24 Dec | Tests an LSM6DSV16X IMU. |
| `MPU6050_testing_code` | 24 Dec | Tests the MPU6050 IMU we tried first. |
| `FSR_testing_code` | 24 Dec | Reads one force sensor and prints its value, to check the wiring. |
| `I2C_scanner_code` | 24 Dec | Lists the address of every I2C device connected, to check the IMU and OLED are wired. |

`FSR_and_IMU_testing_code` checks the whole bat in one go, so start with that one.
