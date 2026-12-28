# How we calibrated the motion sensor (IMU)

The bat has a motion sensor (IMU) on the back. It measures how fast the bat **turns**, and our code converts that into a **speed in km/h**. This page explains why we had to calibrate that conversion, how we did it and how far the numbers can be trusted.

## In short

- Our first speeds were too low: our hardest shots only read about 36 km/h.
- We filmed 5 drives in slow motion, worked out the real bat speed from the video, and compared it with what the bat showed.
- In 4 of the 5 drives, the real speed was about **2.1 times** our reading, so we corrected the code by that amount.
- The speed is still an **estimate**. We have not checked it against a professional sensor yet.

## Why it needed calibrating

An IMU can't measure km/h directly. It gives a turn rate in degrees per second. To get a speed, the code also needs to know how far the hitting point is from the point the bat swings around (the radius):

```
speed = turn rate x radius
```

Before this, we used 0.35 m, the distance from the bottom hand to the sweet spot. That assumes the bat spins around the hands while the hands stay still. In a real swing the arms and hands move forward too, so the bat really swings around a point further away. Using 0.35 m made every speed too low.

This matters because the rating depends on speed. If the speed is wrong, the player gets the wrong feedback.

## Step 1: Check the sensor itself

Before changing the maths, we made sure the sensor was giving sensible readings:

| Check | Why |
|---|---|
| Set the range to +/-4000 deg/s | A cricket swing is fast. On a smaller range, the reading would hit its limit and stop rising. |
| Measure the sensor while the bat is still | It never reads exactly zero at rest, so the code subtracts this offset. |
| Filter out single odd readings | One glitch could look like a very fast swing. |
| Twist the bat like a screwdriver | This finds which sensor axis runs along the blade. Twisting isn't bat speed, so the code ignores that axis. |
| Turn the bat by 90 degrees | The code should also report about 90 degrees. |

The test sketch is [`STRYK_IMU_Test`](../Code/Testing_code/STRYK_IMU_Test). It confirmed that the code was ignoring the correct axis.

## Step 2: Film real drives

We recorded 5 drives in slow motion while the bat was running, and noted the speed it showed for each one.

In each video, we marked both ends of the bat frame by frame, just before it hit the ball. The bat is 76 cm long, which gave us the scale to turn pixels into real distance. We also allowed for the bat tilting towards or away from the camera, because that makes it look shorter than it is.

## Step 3: Compare

| Drive | Bat showed (old code) | Speed from video | Video / bat |
|:---:|:---:|:---:|:---:|
| 1 | 26 km/h | 56 +/- 8 km/h | 2.1x |
| 2 | 18 km/h | 38 +/- 5 km/h | 2.1x |
| 3 | 22 km/h | 48 +/- 6 km/h | 2.2x |
| 4 | 18 km/h | 35 +/- 5 km/h | 2.0x |
| 5 | 20 km/h | 63 +/- 6 km/h | 3.2x (left out) |

Four drives agreed closely, between 1.97x and 2.17x. The fifth was very different and we don't know why, so we left it out instead of letting one odd result change the average.

## Step 4: Correct the code

The 2.1x correction is split into two settings in the bat code (v2.6):

| Setting | Before | After | What it corrects |
|---|:---:|:---:|---|
| `RADIUS_M` | 0.35 | 0.56 | The hands move too. The videos gave a radius of about 0.56 to 0.60 m. This makes speeds 1.6x higher. |
| `SPEED_SCALE` | 1.0 | 1.31 | The rest of the difference between the video and the sensor. |

Together: 1.6 x 1.31 = 2.1.

We raised the speed needed for a good shot by the same amount, from 24 to 50 km/h. **The same swing still counts as good.** Only the number is more realistic.

## How far to trust it

- **Small test:** 5 drives, with one left out. More shots and more players would make it more reliable.
- **Drives only:** we haven't checked pulls, cuts or other shots.
- **Video has errors too:** the bat blurs when it moves fast, and we used one camera. The speeds in the table are averages over the last few frames before the hit, because the peak speed was too uncertain to use.
- **Comparing shots is safer than one exact number:** "this swing was faster than that one" is more reliable than "this was exactly 56 km/h".

## What's next

1. Check the speed against a professional sensor.
2. Repeat the test with more players and more types of shot.

## Is this the same as training the AI?

No. Calibration corrects the **speed**, using measurements from video. The AI in our app is a separate feature that learns **which shot was played** (drive, pull, cut and so on) from examples the player records.

## Code

- [Bat code v2.6 with the calibrated speed](../Code/Full_code_versions/v6%20code/STRYK_Bat_Unit)
- [Motion sensor test sketch](../Code/Testing_code/STRYK_IMU_Test)
