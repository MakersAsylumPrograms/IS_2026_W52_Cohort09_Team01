# STRYK code

All Arduino code for STRYK, in two folders.

| Folder | What's inside |
|---|---|
| [`Full_code_versions`](Full_code_versions) | The complete bat + wrist code: `v1 code` to `v6 code`. **`v6 code` is the latest, use this one** (bat code v2.6 with the calibrated speed, wrist code v3.1 with the portrait watch screen). |
| [`Testing_code`](Testing_code) | Small test sketches for each part (FSRs, IMU, OLED, I2C scanner, motion sensor check). The newest are marked NEW in its README. |

Each folder has its own README explaining every file.

## Wiring

| Part | Pins |
|---|---|
| FSRs 1 to 8 | GPIO 36, 39, 34, 35, 32, 33, 25, 26 (top left, top right, high blade, above sweet, sweet spot, below sweet, toe left, toe right) |
| IMU (bat) | SDA 21, SCL 22, VCC 3V3, GND. (Older test code also used SDO on GPIO 19 and CS on GPIO 18; the newest code doesn't use them.) |
| OLED (wrist) | SDA D4, SCL D5, VCC 3V3, GND |


## Wrist screen

Wrist code v3 draws the screen standing up (64 x 128) to fit the watch case. If it shows upside down, set `FLIP_SCREEN = true` near the top of `STRYK_Wrist_Unit.ino` and upload again.
