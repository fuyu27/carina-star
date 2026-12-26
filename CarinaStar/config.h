// Pins and settings. This is the file to edit.
#pragma once
#include <stdint.h>

// ---------- Settings you may want to change ----------

// Set to true if the picture is upside down in the case.
// The top of the picture must be the star point opposite the USB port.
constexpr bool FLIP_SCREEN = false;

// Angle between magnetic north and true north, in degrees (west is negative).
// From the World Magnetic Model for December 2026:
// Ann Arbor -7.0, Detroit -7.5, Grand Rapids -5.8.
constexpr float DECLINATION_DEG = -7.0f;

constexpr bool  USE_FEET = true;              // false shows meters and km
constexpr float ARRIVE_RADIUS_M = 8.0f;       // "You're here" inside this distance
constexpr float SAVE_MAX_ERROR_M = 15.0f;     // wait for GPS at least this good before saving
constexpr float SAVE_FALLBACK_ERROR_M = 50.0f;           // accepted once the wait below is over
constexpr uint32_t SAVE_FALLBACK_AFTER_MS = 45000;
constexpr uint32_t AUTO_OFF_MS = 5UL * 60UL * 1000UL;   // sleep after this long with no touch
constexpr uint8_t BACKLIGHT = 200;            // 0 to 255

// ---------- Your wiring (the 12-pin cable) ----------
constexpr int PIN_IMU_SDA = 15;   // brown
constexpr int PIN_IMU_SCL = 16;   // orange
constexpr int PIN_GPS_RX  = 17;   // green (the one next to blue), goes to GPS TX
constexpr int PIN_GPS_TX  = 18;   // blue, goes to GPS RX
constexpr int PIN_MOTOR   = 33;   // gray, goes to MOSFET TRIG

// ---------- Inside the Waveshare board (from Waveshare's demo code) ----------
constexpr int PIN_LCD_DC = 8, PIN_LCD_CS = 9, PIN_LCD_CLK = 10, PIN_LCD_MOSI = 11;
constexpr int PIN_LCD_RST = 14, PIN_LCD_BL = 2;
constexpr int PIN_TOUCH_SDA = 6, PIN_TOUCH_SCL = 7, PIN_TOUCH_INT = 5, PIN_TOUCH_RST = 13;
constexpr int PIN_BATTERY = 1;                // battery voltage divided by 3
