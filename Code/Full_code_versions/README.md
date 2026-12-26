# Full code versions

The complete bat and wrist code, from our first version to the latest. Newest first.

| Version | Added | Files | What changed |
|---|---|---|---|
| `v3 code` (LATEST) | 26 Dec | `STRYK_Bat_Unit/STRYK_Bat_Unit.ino` (bat code v2.1), `STRYK_Wrist_Unit/STRYK_Wrist_Unit.ino` (wrist code v2) | Current code on the bat. IMU on its own task so no ball hit is missed, works with the LSM6DSR (ID 0x6B) and LSM6DSV16X, self-checks and auto-recovers the IMU, ignores ground taps and hand presses, detects missed swings, sends each shot to the wrist (ESP-NOW) and the app (Bluetooth) with a PERFECT / GOOD / OKAY / WEAK rating. |
| `v2 code` | 25 Dec | `Bat_Final.ino`, `Wrist_Final.ino` | First full working version: bat measures hit spot and swing speed and rates the shot, wrist shows it on the OLED, app gets it over Bluetooth. |
| `v1 code` | 24 Dec | `STRYK_Bat_Unit.ino`, `STRYK_Wrist_Unit.ino` | First version of the bat and wrist code. |

Use `v3 code` for the bat and wrist. The bat and wrist must be on the same version, because the message between them changed.
