// Talks to the parts: screen, touch, motor, battery, GPS wires.
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "driver/gpio.h"
#include "config.h"
#include "gfx.h"
#include "gps.h"

// ---------- Screen (GC9A01) ----------
class Display {
 public:
  void begin() {
    pinMode(PIN_LCD_DC, OUTPUT);
    pinMode(PIN_LCD_CS, OUTPUT);
    pinMode(PIN_LCD_RST, OUTPUT);
    digitalWrite(PIN_LCD_CS, HIGH);
    spi_.begin(PIN_LCD_CLK, -1, PIN_LCD_MOSI, -1);
    digitalWrite(PIN_LCD_RST, HIGH); delay(20);
    digitalWrite(PIN_LCD_RST, LOW);  delay(20);
    digitalWrite(PIN_LCD_RST, HIGH); delay(120);

    // Startup values from Waveshare's demo. Each row: command, count, data.
    static const uint8_t init[] = {
      0xEF, 0, 0xEB, 1, 0x14, 0xFE, 0, 0xEF, 0, 0xEB, 1, 0x14, 0x84, 1, 0x40, 0x85, 1, 0xFF,
      0x86, 1, 0xFF, 0x87, 1, 0xFF, 0x88, 1, 0x0A, 0x89, 1, 0x21, 0x8A, 1, 0x00, 0x8B, 1, 0x80,
      0x8C, 1, 0x01, 0x8D, 1, 0x01, 0x8E, 1, 0xFF, 0x8F, 1, 0xFF, 0xB6, 2, 0x00, 0x20,
      0x36, 1, FLIP_SCREEN ? 0xC8 : 0x08, 0x3A, 1, 0x05, 0x90, 4, 0x08, 0x08, 0x08, 0x08,
      0xBD, 1, 0x06, 0xBC, 1, 0x00, 0xFF, 3, 0x60, 0x01, 0x04, 0xC3, 1, 0x13, 0xC4, 1, 0x13,
      0xC9, 1, 0x22, 0xBE, 1, 0x11, 0xE1, 2, 0x10, 0x0E, 0xDF, 3, 0x21, 0x0C, 0x02,
      0xF0, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A, 0xF1, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
      0xF2, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A, 0xF3, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
      0xED, 2, 0x1B, 0x0B, 0xAE, 1, 0x77, 0xCD, 1, 0x63,
      0x70, 9, 0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03, 0xE8, 1, 0x34,
      0x62, 12, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70,
      0x63, 12, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70,
      0x64, 7, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07,
      0x66, 10, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00,
      0x67, 10, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98,
      0x74, 7, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00, 0x98, 2, 0x3E, 0x07, 0x35, 0, 0x21, 0};
    for (size_t i = 0; i < sizeof(init); i += 2 + init[i + 1]) command(init[i], &init[i + 2], init[i + 1]);
    command(0x11); delay(120);
    command(0x29); delay(20);
  }

  void show(const Canvas &c) {
    static const uint8_t all[4] = {0, 0, 0, SCREEN - 1};
    command(0x2A, all, 4);
    command(0x2B, all, 4);
    command(0x2C);
    spi_.beginTransaction(settings_);
    digitalWrite(PIN_LCD_DC, HIGH);
    digitalWrite(PIN_LCD_CS, LOW);
    spi_.writePixels(c.px, sizeof(c.px));
    digitalWrite(PIN_LCD_CS, HIGH);
    spi_.endTransaction();
  }

  void light(uint8_t level) { analogWrite(PIN_LCD_BL, level); }

  void sleep() { command(0x28); command(0x10); delay(120); }

 private:
  SPIClass spi_{FSPI};
  SPISettings settings_{80000000, MSBFIRST, SPI_MODE0};

  void command(uint8_t cmd, const uint8_t *data = nullptr, int n = 0) {
    spi_.beginTransaction(settings_);
    digitalWrite(PIN_LCD_CS, LOW);
    digitalWrite(PIN_LCD_DC, LOW);
    spi_.write(cmd);
    digitalWrite(PIN_LCD_DC, HIGH);
    if (n) spi_.writeBytes(data, n);
    digitalWrite(PIN_LCD_CS, HIGH);
    spi_.endTransaction();
  }
};

// ---------- Touch (CST816S) ----------
enum class Touch { None, Tap, Hold };

class TouchPad {
 public:
  int x = 0, y = 0;  // where the finger went down

  void begin() {
    pinMode(PIN_TOUCH_INT, INPUT_PULLUP);
    pinMode(PIN_TOUCH_RST, OUTPUT);
    digitalWrite(PIN_TOUCH_RST, LOW);  delay(10);
    digitalWrite(PIN_TOUCH_RST, HIGH); delay(60);
    Wire1.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL, 400000);
    Wire1.setTimeOut(20);
    attachInterrupt(PIN_TOUCH_INT, onInterrupt, FALLING);
  }

  // The chip only answers while touched, so wait for its interrupt first.
  Touch poll(uint32_t now) {
    bool poked = fired_;
    fired_ = false;
    if (!down_ && !poked) return Touch::None;

    int tx, ty;
    bool finger = read(tx, ty);
    if (finger) {
      lastSeen_ = now;
      if (!down_) {
        down_ = true; held_ = false; since_ = now;
        x = FLIP_SCREEN ? SCREEN - 1 - tx : tx;
        y = FLIP_SCREEN ? SCREEN - 1 - ty : ty;
      }
    }
    if (!down_) return Touch::None;
    if (!held_ && lastSeen_ - since_ > 1000) { held_ = true; return Touch::Hold; }
    if (!finger && now - lastSeen_ > 60) {
      down_ = false;
      if (!held_) return Touch::Tap;
    }
    return Touch::None;
  }

  bool touching() const { return down_; }

 private:
  static inline volatile bool fired_ = false;
  static void ARDUINO_ISR_ATTR onInterrupt() { fired_ = true; }
  bool down_ = false, held_ = false;
  uint32_t since_ = 0, lastSeen_ = 0;

  bool read(int &tx, int &ty) {
    Wire1.beginTransmission(0x15);
    Wire1.write(0x02);
    if (Wire1.endTransmission() != 0) return false;
    if (Wire1.requestFrom(0x15, 5) != 5) return false;
    uint8_t b[5];
    for (auto &v : b) v = Wire1.read();
    tx = (b[1] & 0x0F) << 8 | b[2];
    ty = (b[3] & 0x0F) << 8 | b[4];
    return (b[0] & 0x0F) > 0 && tx < SCREEN && ty < SCREEN;
  }
};

// ---------- Motor ----------
class Motor {
 public:
  void begin() { pinMode(PIN_MOTOR, OUTPUT); digitalWrite(PIN_MOTOR, LOW); }

  void buzz(int times, int ms) { left_ = times * 2; ms_ = ms; next_ = millis(); }

  void update(uint32_t now) {
    if (left_ == 0 || (int32_t)(now - next_) < 0) return;
    left_--;
    digitalWrite(PIN_MOTOR, left_ & 1);
    next_ = now + ((left_ & 1) ? ms_ : 130);
    if (!(left_ & 1)) stoppedAt_ = now;
  }

  // The motor shakes the compass, so its readings are skipped while it runs.
  bool quiet(uint32_t now) const { return left_ == 0 && now - stoppedAt_ > 100; }

 private:
  int left_ = 0, ms_ = 0;
  uint32_t next_ = 0, stoppedAt_ = 0;
};

// ---------- GPS wires ----------
class Gps {
 public:
  void begin() {
    Serial1.setRxBufferSize(2048);
    tryNextBaud(millis());
  }

  const GpsData &data() const { return parser_.data; }
  uint32_t baud() const { return BAUDS[index_]; }
  bool talking(uint32_t now) const { return found_ && now - parser_.data.messageAt < 4000; }
  bool hasFix(uint32_t now) const { return parser_.data.fix && now - parser_.data.fixAt < 3000; }

  void update(uint32_t now) {
    for (int n = Serial1.available(); n > 0; n--) {
      if (parser_.feed(Serial1.read(), now) && !found_) {
        found_ = true;
        Serial.printf("GPS found at %lu baud\n", (unsigned long)baud());
        sendSetup();
      }
    }
    if (!found_ && now - triedAt_ > 1500) tryNextBaud(now);
    if (found_ && now - parser_.data.messageAt > 6000) {
      Serial.println("GPS went quiet, searching again");
      found_ = false;
      tryNextBaud(now);
    }
  }

  void sleep() {
    uint8_t b[32];
    Serial1.write(b, GpsParser::buildSleep(b));
    Serial1.flush();
    leaveOn();
  }

  // Before deep sleep. Holds the wire still, because any twitch on it wakes a sleeping GPS.
  void leaveOn() {
    Serial1.flush();
    gpio_hold_en((gpio_num_t)PIN_GPS_TX);
    Serial1.end();
  }

 private:
  static constexpr uint32_t BAUDS[] = {115200, 38400, 9600, 57600, 230400};
  static constexpr int BAUD_COUNT = 5;
  GpsParser parser_;
  int index_ = BAUD_COUNT - 1;
  bool found_ = false;
  uint32_t triedAt_ = 0;

  void tryNextBaud(uint32_t now) {
    index_ = (index_ + 1) % BAUD_COUNT;
    Serial1.end();
    Serial1.begin(BAUDS[index_], SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    gpio_hold_dis((gpio_num_t)PIN_GPS_TX);  // it was held still during sleep
    triedAt_ = now;
    static const uint8_t wake[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    Serial1.write(wake, sizeof(wake));
    sendSetup();
  }

  void sendSetup() {
    uint8_t b[40];
    Serial1.write(b, GpsParser::buildSetup(b));
  }
};

inline float readBatteryVolts() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_BATTERY);
  return sum / 16 * 3 / 1000.0f;
}
