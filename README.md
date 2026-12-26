# Carina Star

A star-shaped compass that points back to your car.

- `CarinaStar/` is the handheld star (Waveshare ESP32-S3-Touch-LCD-1.28).
- `CarinaCar/` is the small unit that stays in the car (ESP32-C3 SuperMini).
- `test/` holds checks that run on a computer, no hardware needed.

## Upload the star

1. Open `CarinaStar/CarinaStar.ino` in the Arduino IDE.
2. Board: **ESP32S3 Dev Module**. PSRAM: **Disabled**. Erase All Flash Before Sketch Upload: **Disabled**.
3. Library: SparkFun 9DoF IMU Breakout, ICM 20948.
4. Upload.

Settings such as the sleep time are at the top of `CarinaStar/config.h`.

## Upload the car unit

Board: **Nologo ESP32C3 Super Mini**. No library and no wiring needed.

## First start

The star asks for these once, and remembers them:

1. **Set up compass**: roll it around in every direction, outdoors and away from metal.
2. **Lay me flat**, then **stand me up** with the USB port at the bottom. It moves on by itself. This replaces setting north.

Do step 2 again if the compass board moves inside the case: send `n` in the Serial Monitor (115200). Send `h` for all commands.

## Wiring

| Part | Wire | Star pin |
|---|---|---|
| Compass DA | brown | 15 |
| Compass CL | orange | 16 |
| GPS TX | green | 17 |
| GPS RX | blue | 18 |
| Motor board TRIG | gray | 33 |

These are the colors of the 12-wire cable on the star's side.

## Run the checks

```
cd test
g++ -std=c++17 trip.cpp -o trip && ./trip              # automatic parking save
g++ -std=c++17 position.cpp -o position && ./position  # car spot and arrival
g++ -std=c++17 -O2 noise.cpp -o noise && ./noise       # compass filter, before and after
```

## Changes in v7

- Compass: Kalman filter, plus the sensor's own noise filter is switched on.
- No more setting north.
- Car spot: averages GPS readings for up to 45 seconds and takes off how far you have walked.
- "You made it" only shows after you have left the car and come back.
- Automatic save: old messages no longer show up for a new trip, and an old position is never saved as the new spot.
