# Carina Star ⭐

**A star that leads back to your car (and a Christmas present)**

<p align="center"><img src="star-hero.png" alt="Carina Star: a frosted 3D printed star with a round screen showing a green arrow, 450 ft, go this way" width="420"></p>

One of my close friends finds getting back to her car after a day out really annoying. Find My technically solves this, but she doesn't love the UI, and I didn't want her Christmas present to be another app to learn. People have used the North Star to find their way for centuries, so I made her a star that leads back to her car.

It's a little 3D printed star with a round screen that shows an arrow, a distance, and a few words like "turn left" or "go this way." No phone, no account, skip airtags and map... (Carina is a real constellation, and it also happens to start with "car.")

## It works!

Gifted as a Christmas present!! (after passing three field tests: a Whole Foods run, a drive across town, and a walk around a neighborhood)

## How it works

1. **Tap the screen when you park.** The star saves the spot.
2. **Walk back.** GPS works out how far the car is and in which direction, the compass works out which way you're facing, and the arrow shows the difference. Gold means turn, green means walk.
3. **"You made it"** shows once you've actually left and come back.

Hold the screen for a second for the menu (battery, set compass, turn off). It sleeps after five minutes and wakes on touch.

### Carina Car (for when you forget to tap)

I kept asking myself what happens if you forget to tap, because I definitely would, or abandon the device altogether for sake of increased friction in habitual user experience. So there's a second piece: a tiny ESP32-C3 in a snap-together box that plugs into the car's USB port and sends out a Bluetooth signal while the car is on. When the car turns off, the signal stops, and the star saves the spot all by itself (and buzzes once, even with the screen off).

<p align="center"><img src="preview.png" alt="The Carina Car case: a small rounded box with a star on the lid and a USB-C slot" width="420"></p>

### Everything it can say

<p align="center"><img src="star%20preview.gif" alt="The star's screens animating" width="300"></p>

<p align="center"><img src="all-screens.png" alt="All of the star's screens: just parked, car saved, turn left, go this way, you made it, enjoy the ride and more" width="100%"></p>

<details>
<summary>Every screen, and when it shows up (there are a lot of them)</summary>

| Situation | On screen |
|---|---|
| Nothing saved yet | "just parked?" / "tap to save" |
| Looking for GPS while saving | "finding GPS" / "stay by the car" |
| Spot just saved | "car saved" / "have fun", then "car is saved" / "off you go" |
| Walking back | "turn left", "turn right", "turn around" or "go this way", plus the distance |
| Back at the car | "you made it" / "look around" |
| Driving, with the car unit | "enjoy the ride" / "I'll save the spot" |
| Car just switched off | "car is off" / "saving the spot" |
| Saved by itself | "car spot saved" / "all by itself" (or "may be a bit off") |
| No position at all | "no GPS here" / "tap at the car" |
| Tapping when a spot exists | "parked again?" with "yes, here" and "no, go back" |
| Tapping after an automatic save | "new spot?", plus a "last spot" button that brings the previous one back |
| GPS drops out on the walk | "GPS lost", still pointing from the last position |
| Metal or a magnet close by | "metal nearby" |

</details>

## What's inside...

<p align="center"><img src="2%20clear%20exploded.png" alt="Exploded render of the star case with the electronics inside" width="420"></p>

| Part | What it does |
|---|---|
| Waveshare ESP32-S3-Touch-LCD-1.28 | The brain and the round 240 x 240 touchscreen, with USB-C and a battery charger |
| SparkFun ICM-20948 | 9-axis IMU, used as the compass |
| SEQURE M10-18 GPS | Position (u-blox M10, 115200 baud) |
| 10 x 3 mm coin vibration motor + dual MOSFET board | The buzz (the motor draws ~85 mA, too much for a GPIO) |
| MakerFocus 1000 mAh LiPo | Battery, charged over USB-C |
| ESP32-C3 SuperMini | Carina Car |
| 3 x M3 x 20 mm screws | Close the case |

**Code:** C++ for Arduino. The only outside library is SparkFun's ICM-20948; the screen, touch, GPS parsing (UBX and NMEA) and pixel art UI are all hand-rolled in the sketch.

**Case:** a two-part star, about 107 x 103 x 30 mm, printed in clear PETG on my Elegoo Centauri Carbon, with a lanyard hole through the right tip and "Carina Star" engraved on the side.

<p align="center"><img src="v2.3_look.png" alt="Case v2.3 in Blender: both halves, inside and out, and the lanyard hole" width="100%"></p>

## The compass

An arrow is only as good as its idea of which way you're facing, so this part got a lot of attention:

1. **Set compass.** Roll the star around in every direction once. It fits an ellipsoid to the magnetic readings, which finds and removes the star's own field (the motor, screws and battery).
2. **A Kalman filter** predicts each turn from the gyro, then corrects it with gravity and the magnetic field. It trusts each one less when it looks disturbed, and it learns the gyro's drift.
3. **Lay me flat, then stand me up.** Gravity tells the star which way its top points. This replaced "set north", because for something inspired by the North Star, it had one pretty ironic problem: you had to find north yourself to set it up.

Both setups are saved and survive power off (so nobody has to roll a star around a parking lot twice).

### The Kalman filter (the real MVP)

The first version pointed the arrow straight from the raw sensor readings, and on the drive across town it went all over the place. Walking shakes the accelerometer, the gyro slowly drifts, and every car, lamppost and phone nearby bends the magnetic field. Each sensor is wrong in its own way, so v7 lets them check each other. It's an error-state Kalman filter I wrote by hand in C++ (`Attitude` in `CarinaStar/compass.h`, no libraries) that runs on every IMU reading:

- **State:** six numbers. Three small rotation errors in the star's idea of up and north, and three gyro drifts, so it learns the gyro's bias as it goes.
- **Predict:** the gyro turns up and north, and the covariance grows by the rotation noise (0.7°/√s) and the bias wander (0.03°/s/√s).
- **Correct with gravity:** the accelerometer's noise is set to 0.12 + 2 × (how far the reading is from 1 g), so walking and bumps count for less. Past 0.4 g of shake it's skipped.
- **Correct with the magnet:** a yaw-only correction (the magnet may turn the compass, never tilt it), with noise of 25° + 400° × (how far the field strength is from what calibration expects). More than 40% off and it's skipped; past 25% off the screen says "metal nearby".
- **Knowing when it's wrong:** if a steady magnet disagrees by more than 35° for 2.5 seconds, the filter assumes it's the one that's confused and loosens up so it can swing back. Clearly tilted for half a second after a knock, and it starts over.
- **Before the filter:** the ICM-20948's own low-pass filters, which the library leaves off, are switched on.

| Heading error, typical (simulated) | Before | v7 |
|---|---|---|
| On a table | 1.0° | 0.2° |
| Held in a hand | 1.1° | 0.3° |
| Walking | 5.5° | 3.9° |

In real life, the arrow went from twitchy to calm.

Bonus: a second, smaller Kalman filter (`PositionFilter` in `position.h`) smooths the GPS position: it moves with the measured walking speed and corrects toward each reading, weighted by the GPS's own error estimate. One reading far off is ignored, but four in a row means the filter is the one that's lost, so it starts over.

## Building...

Two weeks, start to finish, and a lot of it in the last three days.

- **The map got cut.** I originally wanted local map data and real walking directions. An arrow and a distance turned out to be way simpler (and cuter).
- **The look.** The screens went through several looks in a single day, from curved text and cute characters (too juvenile) to the pixel art star that stayed.
- **The GPS...** I realized two days before Christmas that I had never ordered it. It showed up on Christmas Eve, got wired in that evening (inhaled plenty of solder smoke yum), and the star and the car unit were talking by 11:30 PM.
- **Christmas Day.** The M2 screw heads stripped and the compass solder joints kept failing, so the case went to v2.3 with M3 screws and the joints got redone.
- **The first drive across town broke too many times to count.** It told me I'd reached my car about three seconds after I saved the spot, the arrow went all over the place, and one automatic save kept the old target 2.5 miles away. v7 fixed all of it:

| Problem | Fix in v7 |
|---|---|
| "You made it" right after saving (I had not made it) | Arrival needs leaving and coming back, and the car spot is averaged for up to 45 seconds |
| Setting north was too hard | Lay flat, stand up |
| A save kept the old target | Old trips can't leak into new ones, and an old position is never saved as the new spot |
| The arrow jumped around | Kalman filter, plus the IMU's own low-pass filters |

Before v7 went on the star, I checked it against simulated walks and drives (the checks in `test/`):

| | Before | v7 |
|---|---|---|
| Heading error, walking | 5.5° | 3.9° |
| Saved spot error, open sky | 2.5 m | 1.5 m |
| Saved spot error, GPS just switched on | 11.5 m | 4.7 m |
| Saved spot error, between buildings | 9.8 m | 6.7 m |

In real use, expect about 15 to 25 ft at best, and GPS is weak or missing in parking garages.

## What I learned...

- **Design for the person, not the spec sheet!** Every feature was weighed against "would she ever have to think about this?" That killed the map, the button, the slide switch and setting north.
- **Order the long-lead part first** (looking at you, GPS).
- **Test where it'll actually be used.** The desk never showed the early arrival or the jumpy arrow, and one drive across town did.
- **Simulate what you can't easily repeat.** 300 simulated drives are a lot faster than 300 real ones (and easier on the gas bill).

---

## Build it yourself

The serious part, for anyone who wants a star of their own (or me in six months, when I've forgotten all of this).

- `CarinaStar/` is the handheld star (Waveshare ESP32-S3-Touch-LCD-1.28).
- `CarinaCar/` is the small unit that stays in the car (ESP32-C3 SuperMini).
- `test/` holds checks that run on a computer, no hardware needed.

### Upload the star

1. Open `CarinaStar/CarinaStar.ino` in the Arduino IDE (built with 2.3.11 and Espressif's esp32 package 4.0.0).
2. Board: **ESP32S3 Dev Module**. PSRAM: **Disabled** (it would take over the motor pin). Erase All Flash Before Sketch Upload: **Disabled**, so the setup and car spot are kept.
3. Library: SparkFun 9DoF IMU Breakout, ICM 20948.
4. Upload.

Settings like the sleep time, units (`USE_FEET`) and magnetic declination are at the top of `CarinaStar/config.h`.

### Upload the car unit

Board: **Nologo ESP32C3 Super Mini**. No library and no wiring needed. If it won't connect, hold BOOT, tap RST, release BOOT and upload again.

### First start

Close the case first, then go outdoors, away from metal. The star asks for these once and remembers them:

1. **Set up compass**: roll it around in every direction.
2. **Lay me flat**, then **stand me up** with the USB port at the bottom. It moves on by itself.

Redo step 1 after changing the battery, motor, screws or wiring. Redo step 2 if the compass board moves inside the case: send `n` in the Serial Monitor (115200 baud). Send `h` for all the commands.

### Wiring

These are the colors of the 12-wire cable on the star's side.

| Part | Wire | Star pin |
|---|---|---|
| Compass DA | brown | GPIO15 |
| Compass CL | orange | GPIO16 |
| GPS TX | green | GPIO17 |
| GPS RX | blue | GPIO18 |
| Motor board TRIG | gray | GPIO33 |
| GPS power | red (VSYS, wire 2) | |
| Compass and motor board power | red (3V3, wire 6) | |

There are two reds and two greens on that cable, so count from the RESET button end of the plug. Keep the GPS's ceramic side facing the front, and keep the motor, battery and screws as far from the compass as the case allows.

### Run the checks

```
cd test
g++ -std=c++17 trip.cpp -o trip && ./trip              # automatic parking save
g++ -std=c++17 position.cpp -o position && ./position  # car spot and arrival
g++ -std=c++17 -O2 noise.cpp -o noise && ./noise       # compass filter, before and after
```

On a Mac, `trip` currently ends with "FAILED" (rude). In 3 of the 300 simulated drives, the star misses the car's signal a few times in a row and saves an extra spot mid-drive. It saves again when the car really parks, so the final spot is still right. The Mac's random numbers make this show up; with a different generator the same 300 drives pass, and over 20,000 drives it happens about once in 1,000.

## Font

The lettering uses Soft Type, under the SIL Open Font License (`CarinaStar/font-license.txt`).
