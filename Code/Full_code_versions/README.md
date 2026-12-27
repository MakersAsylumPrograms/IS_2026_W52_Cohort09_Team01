# Full code versions

The complete bat and wrist code, from our first version to the latest. Newest first.

| Version | Added | Files | What changed |
|---|---|---|---|
| `v5 code` (LATEST) | 27 Dec | `STRYK_Bat_Unit/STRYK_Bat_Unit.ino` (bat code v2.3), `STRYK_Wrist_Unit/STRYK_Wrist_Unit.ino` (wrist code v3) | Rating now uses the same rule on the bat, wrist and app: sweet spot = PERFECT (fast) or GOOD (slow), next to it = GOOD or OKAY, top or toe = OKAY or WEAK, where fast = 24 km/h or more. A shot at good speed is never WEAK. Wrist screen now stands up (portrait, 64 x 128) to fit the watch case: rating in a white bar on top, emoji, speed and zone on the left, a tall bat with the blinking hit spot on the right. A missed ball shows "--" and "Missed". If the screen is upside down, set `FLIP_SCREEN = true` in the wrist code. The message between bat and wrist is unchanged. |
| `v4 code` | 26 Dec | `STRYK_Bat_Unit/STRYK_Bat_Unit.ino` (bat code v2.2), `STRYK_Wrist_Unit/STRYK_Wrist_Unit.ino` (wrist code v2, unchanged) | Bat now also sends the app: swing time, swing path (straight or across the line), a shot type guess (drive, pull, cut, defence), follow-through (full or stopped), speed at the sweet spot, and misses. The wrist message is the same, so the v2 wrist code still works. |
| `v3 code` | 26 Dec | `STRYK_Bat_Unit/STRYK_Bat_Unit.ino` (bat code v2.1), `STRYK_Wrist_Unit/STRYK_Wrist_Unit.ino` (wrist code v2) | IMU on its own task so no ball hit is missed, works with the LSM6DSR (ID 0x6B) and LSM6DSV16X, self-checks and auto-recovers the IMU, ignores ground taps and hand presses, detects missed swings, sends each shot to the wrist (ESP-NOW) and the app (Bluetooth) with a PERFECT / GOOD / OKAY / WEAK rating. |
| `v2 code` | 25 Dec | `Bat_Final.ino`, `Wrist_Final.ino` | First full working version: bat measures hit spot and swing speed and rates the shot, wrist shows it on the OLED, app gets it over Bluetooth. |
| `v1 code` | 24 Dec | `STRYK_Bat_Unit.ino`, `STRYK_Wrist_Unit.ino` | First version of the bat and wrist code. |

Use `v5 code` for the bat and wrist. Bat v2.3 works with wrist v2 and wrist v3. Older bat codes (v1, v2) don't mix with the v2 wrist, because the message between them changed.
