# STRYK code

All Arduino code for STRYK, in two folders.

| Folder | What's inside |
|---|---|
| [`Full_code_versions`](Full_code_versions) | The complete bat + wrist code: `v1 code`, `v2 code` and `v3 code` (LATEST, use this one). |
| [`Testing_code`](Testing_code) | Small test sketches for each part (FSRs, IMU, OLED, I2C scanner). The newest are marked NEW in its README. |

Each folder has its own README explaining every file.

## Wiring

| Part | Pins |
|---|---|
| FSRs 1 to 8 | GPIO 36, 39, 34, 35, 32, 33, 25, 26 (top left, top right, upper mid, middle, sweet spot, low middle, toe left, toe right) |
| IMU (bat) | SDA 21, SCL 22. SDO on GPIO 19 and CS on GPIO 18, both held HIGH |
| OLED (wrist) | SDA D4, SCL D5, VCC 3V3, GND |
