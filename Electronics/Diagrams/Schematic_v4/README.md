# STRYK Schematic v4 (Team01)

![STRYK Schematic v4](Team01_STRYK_Schematic_v4.png)

This schematic matches the latest code in `Code/Full_code_versions/v4 code`:
**bat code v2.2** and **wrist code v2**. If the wiring and the code ever disagree, the pin numbers in the code are the ones that run.

## Files in this folder

| File | What it is |
|---|---|
| `Team01_STRYK_Schematic_v4.png` | The schematic as an image (for the wiki and quick viewing) |
| `Team01_STRYK_Schematic_v4.pdf` | Same drawing as a PDF (for printing, zooms without blurring) |
| `Team01_STRYK_Schematic_v4.svg` | Same drawing as an editable vector file |
| `README.md` | This file |

## What changed from v3

- **IMU:** the MPU6050 is replaced by the **7Semi 6 axis IMU** at I2C address **0x6B**. Same pins: SDA on GPIO21, SCL on GPIO22, power from 3V3.
- **Wrist display:** the 1.69in SPI LCD is replaced by a **1.3in SH1106 OLED (128×64)** on I2C. It needs only 4 wires: VCC, GND, SDA, SCL.
- **New section:** "How the parts talk" shows the wireless links (ESP-NOW and Bluetooth), which no wire diagram shows.
- **New table:** which FSR sits on which pin and which part of the bat.

---

## 1. Bat unit

The bat unit sits on the back of the bat. It finds **where** the ball hit and **how fast** the bat was swung.

### Parts
| Part | Job |
|---|---|
| ESP32 WROOM 32D (38 pin dev board) | The brain. Reads all sensors, works out the shot, sends it out wirelessly |
| 8 × FSR (force sensitive resistor) | Stuck on the back of the blade. Pressed harder = lower resistance |
| 8 × 10kΩ resistor | One per FSR, from the signal pin to GND |
| 7Semi IMU (accelerometer + gyroscope) | Measures how fast the bat turns, which gives the swing speed |
| Battery holder with a Li-ion cell, 5V USB out | Powers the ESP32 through its USB port |

### How the FSRs are wired
Each FSR and its 10kΩ resistor make a **voltage divider**:

```
3V3 ──[ FSR ]──┬── GPIO pin (analog read)
               │
            [ 10kΩ ]
               │
              GND
```

- No force: the FSR resistance is very high, so the pin reads close to 0.
- Ball hits: the FSR resistance drops, so the pin voltage and reading go up.
- The code counts a reading above **1500** (`HIT_LEVEL`) as a hit.

### FSR map
| FSR | ESP32 pin | Place on the bat | Read as |
|---|---|---|---|
| FSR1 | GPIO36 (VP) | Top left | Analog |
| FSR2 | GPIO39 (VN) | Top right | Analog |
| FSR3 | GPIO34 | High on the blade | Analog |
| FSR4 | GPIO35 | Above the sweet spot | Analog |
| FSR5 | GPIO32 | Sweet spot (195 mm from the sticker) | Analog |
| FSR6 | GPIO33 | Below the sweet spot | Analog |
| FSR7 | GPIO25 | Toe left | Hit / no hit |
| FSR8 | GPIO26 | Toe right | Hit / no hit |

**Why FSR7 and FSR8 are only hit / no hit:** GPIO25 and GPIO26 are ADC2 pins. On the ESP32, ADC2 can't read analog while the radio (ESP-NOW or Bluetooth) is on. The code reads them as digital pins instead.

### How the IMU is wired
| IMU pin | ESP32 pin |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

The code looks for the IMU at **0x6B** first, then **0x6A**.

### Power
- The battery holder's 5V USB output goes into the ESP32's USB port (the **VIN / 5V** line).
- The ESP32 board makes its own **3V3**. The FSRs and the IMU run from that 3V3 pin.
- **Never** connect an FSR or the IMU to 5V. The ESP32's input pins only take up to 3.3V.

---

## 2. Wrist unit

The wrist unit is worn by the batter and shows the result straight after each shot.

### Parts
| Part | Job |
|---|---|
| Seeed XIAO ESP32C3 | Receives the shot from the bat and draws it on the screen |
| 1.3in OLED, SH1106, 128×64 | The screen. I2C address 0x3C |
| LiPo cell | Powers the XIAO through the BAT+ / BAT− pads on its back |

### Wiring
| OLED pin | XIAO pin |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | D4 (GPIO6) |
| SCL | D5 (GPIO7) |

| LiPo wire | XIAO pad (on the back) |
|---|---|
| Red (+) | BAT+ |
| Black (−) | BAT− |

**Check the LiPo polarity before soldering.** The wrong way round can damage the XIAO.

---

## 3. How the parts talk (no wires)

| Link | From → to | What it carries |
|---|---|---|
| **ESP-NOW** | Bat → wrist | One small packet per shot: speed, rating, where it hit. No WiFi router needed. Both codes must use the same `SET_ID` (now **1**). Change it on both if two STRYK sets are close together |
| **Bluetooth LE** | Bat → app | The bat shows up as **STRYK-BAT**. It sends each shot as text, plus extra swing data 0.5 s later |
| **Internet** | App ↔ server | The app saves shots to the server (Render) and the database (MongoDB Atlas), so each player's progress is kept |

---

## 4. Checking the wiring

Open the Serial Monitor at 115200 baud after uploading the code.

| Message | What to check |
|---|---|
| `IMU not found: check 3V3, GND, SDA=21, SCL=22` | IMU wires, and that it gets 3V3 |
| `IMU settings didn't save: check the SDA/SCL wires` | Loose or swapped SDA / SCL |
| `FSRx is high: check its 10k resistor or pressure` | The 10kΩ resistor on that FSR is missing or loose, or something is pressing the sensor |
| `OLED not found: check SDA = D4, SCL = D5, 3V3, GND` (wrist) | OLED wires. Swapped SDA / SCL is the usual cause |

## 5. Not shown on this drawing

- **Power switch:** if your build has a switch between the battery and the ESP32, it goes on the 5V line. It is not drawn because it doesn't change any pins.
- **Exact battery and LiPo specs:** see the BOM page for part numbers and capacity.
