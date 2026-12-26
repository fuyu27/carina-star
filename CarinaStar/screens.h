// Everything the screen can show. Drawing only, no decisions.
// The scenery is pixel art, the words follow the round edge in full resolution.
#pragma once
#include <stdio.h>
#include "geo.h"
#include "gfx.h"
#include "pixels.h"

enum class Screen { Hello, Home, ConfirmSave, Message, Menu, Intro, Calibrate, LayFlat, StandUp };
enum class Home { NoCompass, NoCar, Saving, WaitingForGps, Guide, Parked, Arrived, Riding, Parking };
enum class Mood { Happy, Joy, Love, Wink, Sleepy, Dizzy, Sad };

struct View {
  uint32_t now = 0;        // milliseconds, drives every animation
  uint32_t since = 0;      // when the current screen opened
  Screen screen = Screen::Home;
  Home home = Home::NoCar;
  float heading = 0;       // true heading of the star's top
  float carBearing = 0;    // true bearing to the car
  float meters = 0;
  bool feet = true;
  bool aimed = false;      // facing the car
  bool stale = false;      // GPS dropped out, showing the last known position
  bool gpsTalking = false;
  bool gpsFix = false;
  int satellites = 0;
  float batteryV = 0;
  float progress = 0;      // calibration
  bool interference = false;
  const char *top = "", *bottom = "";  // words for Message
  bool canUndo = false;                // offer the last spot when saving again
  Mood mood = Mood::Happy;             // face for Message
};

// Buttons, shared with the touch code.
constexpr int MENU_Y[3] = {78, 120, 162};
constexpr int MENU_H = 36, MENU_W = 174;
constexpr int SETUP_Y = 99, OFF_Y = 144;  // the menu
constexpr int CONFIRM_SAVE_Y = 129, CONFIRM_KEEP_Y = 171;
constexpr float AIMED_DEG = 15;  // the arrow turns green inside this angle

inline float wave(uint32_t now, float period, float phase = 0) {
  return sinf((now % 600000) * 0.001f * 6.2831853f / period + phase);
}
inline float random01(int seed) {
  uint32_t h = (uint32_t)seed * 2654435761u;
  h ^= h >> 15; h *= 2246822519u; h ^= h >> 13;
  return (h & 0xFFFF) / 65536.0f;
}
inline float fraction(float v) { return v - floorf(v); }

inline Point polar(float cx, float cy, float r, float deg) {
  float a = deg / 57.29578f;
  return {cx + r * sinf(a), cy - r * cosf(a)};
}

inline Art art;  // the small picture behind the words

// ---------- Words around the edge ----------

// Typed out letter by letter when the words change. Now and then a small hop runs along them.
class RimText {
 public:
  explicit RimText(bool top) : top_(top) {}
  void draw(Canvas &g, const char *s, uint16_t c, uint32_t now, uint32_t screenSince) {
    if (strcmp(s, last_) != 0 || screenSince != screen_) {
      strncpy(last_, s, sizeof(last_) - 1);
      since_ = now; screen_ = screenSince;
    }
    // Top letters stand on the inner circle, bottom letters hang from the outer one.
    float base = top_ ? 91 : 111, middle = 101, x = -Canvas::textWidth(fontSmall, s) * 0.5f;
    int shown = (now - since_) / 35, hopping = (int)((now - since_) % 4200 / 60) - 20;
    for (int i = 0; s[i] && i < shown; i++) {
      if (s[i] < fontSmall.first || s[i] > fontSmall.last) continue;
      float adv = fontSmall.glyphs[s[i] - fontSmall.first].advance;
      float a = (x + adv * 0.5f) / middle, r = base + (i == hopping ? (top_ ? 4 : -4) : 0);
      float px = 120 + r * sinf(a), py = top_ ? 120 - r * cosf(a) : 120 + r * cosf(a), turn = top_ ? a : -a;
      for (int k = 0; k < 3; k++) g.letterTurned(fontSmall, s[i], px + (k - 1) * 2, py + 2, turn, 1, color::ink);
      g.letterTurned(fontSmall, s[i], px, py, turn, 1, c);
      x += adv;
    }
  }
 private:
  bool top_;
  char last_[40] = "";
  uint32_t since_ = 0, screen_ = 1;
};
inline RimText rimTop(true), rimBottom(false);

inline void words(Canvas &g, const View &v, const char *top, uint16_t topColor, const char *bottom, uint16_t bottomColor) {
  rimTop.draw(g, top, topColor, v.now, v.since);
  rimBottom.draw(g, bottom, bottomColor, v.now, v.since);
}

// Straight text with a dark drop shadow.
inline void shadowText(Canvas &g, const Font &f, int x, int cy, const char *s, uint16_t c) {
  g.text(f, x, cy + 3, s, color::ink);
  g.text(f, x, cy, s, c);
}
inline void shadowCentered(Canvas &g, const Font &f, int cy, const char *s, uint16_t c) {
  shadowText(g, f, 120 - Canvas::textWidth(f, s) / 2, cy, s, c);
}

// ---------- Scenery ----------

inline void drawStars(uint32_t now, int below) {
  for (int i = 0; i < 22; i++) {
    int x = (int)(random01(i) * 80), y = (int)(random01(i + 40) * below);
    float glow = wave(now, 2.5f + random01(i + 80) * 3, i);
    art.dot(x, y, glow > 0.3f ? color::cream : (glow > -0.5f ? color::soft : color::grayDark));
    if (i % 6 == 0 && glow > 0.6f) {
      art.dot(x - 1, y, color::soft); art.dot(x + 1, y, color::soft);
      art.dot(x, y - 1, color::soft); art.dot(x, y + 1, color::soft);
    }
  }
}

constexpr int GROUND = 55;  // where the car stands

inline void drawSky(uint32_t now) { art.clear(color::sky0); drawStars(now, 78); }

// A plain rounded hill for the car.
inline void drawGround() {
  art.disc(40, GROUND + 110, 111, color::groundEdge);
  art.disc(40, GROUND + 110, 110, color::ground);
}

inline void sparkle(int x, int y, int size, uint16_t c) {
  art.dot(x, y, c);
  for (int i = 1; i <= size; i++) { art.dot(x - i, y, c); art.dot(x + i, y, c); art.dot(x, y - i, c); art.dot(x, y + i, c); }
}

// ---------- The star ----------
enum class Face { Awake, Happy, Asleep, Sad };

// The main character: a faceted star with two eyes. x, y is its middle, tilt in degrees.
inline void drawStar(float x, float y, float size, float tilt, Face face, uint32_t now) {
  bool sad = face == Face::Sad, asleep = face == Face::Asleep;
  uint16_t light = sad ? color::soft : color::goldLight, mid = sad ? color::gray : color::gold, dark = sad ? color::grayDark : color::goldDark;
  if (!sad) {  // a soft glow, every other pixel
    float r = size * (asleep ? 1.05f : 1.22f) + 0.8f * wave(now, 2.4f);
    for (int v = (int)(y - r); v <= (int)(y + r); v++) for (int u = (int)(x - r); u <= (int)(x + r); u++)
      if (((u + v) & 1) && (u - x) * (u - x) + (v - y) * (v - y) < r * r) art.dot(u, v, color::sky2);
  }
  Point tip[5], notch[5];  // notch[i] sits clockwise of tip[i]
  for (int i = 0; i < 5; i++) {
    tip[i] = polar(x, y, size, tilt + i * 72);
    notch[i] = polar(x, y, size * 0.52f, tilt + i * 72 + 36);
  }
  Point middle = {x, y};
  for (int k = 0; k < 9; k++) for (int i = 0; i < 5; i++) {  // dark outline
    float dx = k % 3 - 1, dy = k / 3 - 1;
    Point before = notch[(i + 4) % 5], t[4] = {middle, before, tip[i], notch[i]};
    for (Point &q : t) { q.x += dx; q.y += dy; }
    art.polygon(t, 4, color::ink);
  }
  for (int i = 0; i < 5; i++) {
    Point left[3] = {middle, notch[(i + 4) % 5], tip[i]}, right[3] = {middle, tip[i], notch[i]};
    art.polygon(left, 3, i == 0 || i == 4 ? light : mid);
    art.polygon(right, 3, i == 0 || i == 4 ? mid : dark);
  }
  art.disc(x, y, size * 0.46f, mid);

  // Eyes stay upright and level.
  int ex = (int)floorf(x), ey = (int)floorf(y) - 1, gap = size > 13 ? 5 : 4;
  bool blink = asleep || now % 3600 < 140;
  for (int side = -1; side <= 1; side += 2) {
    int e = ex + side * gap - (side < 0 ? 0 : 1);
    if (face == Face::Happy) { art.dot(e - 1, ey + 1, color::ink); art.dot(e, ey, color::ink); art.dot(e + 1, ey + 1, color::ink); }
    else if (blink) art.rect(e - 1, ey + 1, 3, 1, color::ink);
    else {
      art.rect(side < 0 ? e : e - 1, ey, 2, sad ? 2 : 3, color::ink);
      if (!sad) art.dot(side < 0 ? e : e - 1, ey, color::cream);
    }
  }
  // A small mouth.
  if (sad) { art.rect(ex - 1, ey + 4, 2, 1, color::ink); art.dot(ex - 2, ey + 5, color::ink); art.dot(ex + 1, ey + 5, color::ink); }
  else if (!asleep) { art.rect(ex - 1, ey + 4, 2, 1, color::ink); art.dot(ex - 2, ey + 3, color::ink); art.dot(ex + 1, ey + 3, color::ink); }
}

// A few twinkles that take turns around the star.
inline void twinkles(float x, float y, float r, uint32_t now) {
  for (int i = 0; i < 4; i++) {
    int step = (now / 110 + i * 4) % 16;
    if (step > 4) continue;
    Point p = polar(x, y, r, 40 + i * 90 + (now / 1760 + i) % 5 * 13);
    sparkle((int)p.x, (int)p.y, step == 2 ? 2 : (step == 1 || step == 3 ? 1 : 0), color::cream);
  }
}

inline void confetti(float t) {
  static const uint16_t c[5] = {color::gold, color::goldLight, color::goldDark, color::tealLight, color::cream};
  for (int i = 0; i < 26; i++) {
    float fall = t * (14 + 14 * random01(i)) - 24 * random01(i + 60);
    if (fall < 0) continue;
    int x = (int)(random01(i + 30) * 80 + 3 * sinf(t * 3 + i)), y = (int)fall;
    if (y < GROUND + 4) art.rect(x, y, 1 + (((int)(t * 6) + i) & 1), 1 + (i & 1), c[i % 5]);
  }
}

// ---------- Compass and arrow ----------
inline void drawCompass(int cx, int cy, int r, float deg) {
  art.disc(cx, cy, r + 2.6f, color::ink);
  art.disc(cx, cy, r + 1.6f, color::goldDark);
  art.disc(cx, cy, r + 0.9f, color::gold);
  art.disc(cx, cy, r - 1.0f, color::cream);
  for (int i = 0; i < 4 && r > 9; i++) { Point p = polar(cx, cy, r - 2.8f, i * 90); art.dot((int)p.x, (int)p.y, color::gray); }
  float wide = r < 10 ? 1.8f : 2.4f;
  Point tip = polar(cx, cy, r - 2, deg), tail = polar(cx, cy, r - 2, deg + 180), a = polar(cx, cy, wide, deg + 90), b = polar(cx, cy, wide, deg - 90);
  Point n[3] = {tip, a, b}, s[3] = {tail, a, b};
  art.polygon(n, 3, color::red);
  art.polygon(s, 3, color::grayDark);
  art.dot(cx, cy, color::gold);
}

inline void drawArrow(float cx, float cy, float size, float deg, uint16_t light, uint16_t mid, uint16_t dark) {
  float a = deg / 57.29578f, s = sinf(a), c = cosf(a);
  auto at = [&](float u, float v, float dx = 0, float dy = 0) {
    return Point{cx + size * (u * c - v * s) + dx, cy + size * (u * s + v * c) + dy};
  };
  for (int k = 0; k < 9; k++) {  // dark outline: the same shape nudged every way
    float dx = k % 3 - 1, dy = k / 3 - 1;
    Point p[4] = {at(0, -1, dx, dy), at(0.72f, 0.74f, dx, dy), at(0, 0.38f, dx, dy), at(-0.72f, 0.74f, dx, dy)};
    art.polygon(p, 4, color::ink);
  }
  Point left[3] = {at(0, -1), at(0, 0.38f), at(-0.72f, 0.74f)}, right[3] = {at(0, -1), at(0.72f, 0.74f), at(0, 0.38f)};
  Point shine[3] = {at(0, -1), at(-0.34f, 0.30f), at(-0.72f, 0.74f)};
  art.polygon(left, 3, mid);
  art.polygon(right, 3, dark);
  art.polygon(shine, 3, light);
}

// ---------- Screens ----------

inline void drawBattery(float volts, uint32_t now) {
  if (volts < 2.5f || volts > 3.6f || now % 1600 > 1200) return;  // blinks when it is getting low
  art.rect(61, 27, 7, 11, color::ink); art.rect(63, 26, 3, 1, color::ink);
  art.rect(62, 28, 5, 9, color::soft); art.rect(63, 29, 3, 5, color::ink); art.rect(63, 34, 3, 2, color::red);
}

inline void formatDistance(float m, bool feet, char *num, size_t n, const char *&unitName) {
  if (feet) {
    float ft = m * 3.28084f;
    if (ft < 995) { snprintf(num, n, "%d", (int)(ft / 5 + 0.5f) * 5); unitName = "ft"; }
    else {
      float mi = ft / 5280;
      snprintf(num, n, mi < 9.95f ? "%.1f" : "%.0f", mi); unitName = "mi";
      if (mi < 0.95f) snprintf(num, n, "%.2f", mi);
    }
  } else {
    if (m < 995) { snprintf(num, n, "%d", (int)(m + 0.5f)); unitName = "m"; }
    else { snprintf(num, n, m < 9950 ? "%.1f" : "%.0f", m / 1000); unitName = "km"; }
  }
}

// Rough charge left in a one-cell lithium battery, in steps of 5%.
inline int batteryPercent(float volts) {
  static const float curve[][2] = {{3.30f, 0}, {3.60f, 8}, {3.68f, 18}, {3.73f, 30}, {3.78f, 45},
                                   {3.85f, 58}, {3.95f, 75}, {4.05f, 88}, {4.15f, 100}};
  constexpr int n = sizeof(curve) / sizeof(curve[0]);
  if (volts <= curve[0][0]) return 0;
  for (int i = 1; i < n; i++) {
    if (volts > curve[i][0]) continue;
    float t = (volts - curve[i - 1][0]) / (curve[i][0] - curve[i - 1][0]);
    return (int)((curve[i - 1][1] + t * (curve[i][1] - curve[i - 1][1])) / 5 + 0.5f) * 5;
  }
  return 100;
}

// A button. The bright one is the usual choice.
inline void drawButton(int y, bool bright) {
  int h = MENU_H / 3, w = MENU_W / 3, x = 40 - w / 2, top = y / 3 - h / 2;
  uint16_t edge = bright ? color::goldLight : color::groundEdge;
  art.rect(x + 1, top, w - 2, h, edge); art.rect(x, top + 1, w, h - 2, edge);
  art.rect(x + 1, top + 1, w - 2, h - 2, bright ? color::gold : color::ground);
}

// The arrow points at the car, the little star on the rim shows the same direction.
inline void drawGuide(Canvas &g, const View &v) {
  // Ease toward the real direction so the arrow swings instead of jumping.
  static float shown = 0;
  static uint32_t last = 0;
  float rel = wrap180(v.carBearing - v.heading), dt = (v.now - last) * 0.001f;
  last = v.now;
  if (dt > 0.5f) shown = rel;
  else shown = wrap180(shown + wrap180(rel - shown) * least(1, dt * 7));
  bool go = v.aimed && !v.stale;

  art.clear(color::sky0);
  drawStars(v.now, 46);
  // The star keeps to the upper half, clear of the number.
  Point s = polar(40, 40, 33, most(-88, least(88, shown)));
  int sx = (int)floorf(s.x + 0.5f), sy = (int)floorf(s.y + 0.5f);
  if (!v.stale) {
    art.sprite(starSmall, sx - 5, sy - 5);
    if (go) twinkles(sx, sy, 8, v.now);
  }
  Point at = polar(40, 29, go ? (float)(v.now / 200 % 3) - 1 : 0, shown);
  if (v.stale) drawArrow(at.x, at.y, 16, shown, color::soft, color::gray, color::grayDark);
  else if (go) drawArrow(at.x, at.y, 16, shown, color::leafLight, color::leaf, color::leafDark);
  else drawArrow(at.x, at.y, 16, shown, color::goldLight, color::gold, color::goldDark);
  drawBattery(v.batteryV, v.now);
  art.show(g);

  char buf[16];
  const char *unitName;
  formatDistance(v.meters, v.feet, buf, sizeof(buf), unitName);
  int w = Canvas::textWidth(fontBig, buf), x = 120 - (w + 6 + Canvas::textWidth(fontMedium, unitName)) / 2;
  shadowText(g, fontBig, x, 160, buf, color::cream);
  shadowText(g, fontMedium, x + w + 6, 167, unitName, color::soft);

  const char *say;
  if (v.stale) say = "GPS lost";
  else if (v.interference) say = "metal nearby";
  else if (go) say = "go this way";
  else if (fabsf(rel) > 135) say = "turn around";
  else say = rel > 0 ? "turn right" : "turn left";
  rimBottom.draw(g, say, v.stale || v.interference ? color::redLight : (go ? color::leafLight : color::gold), v.now, v.since);
}

inline void drawHome(Canvas &g, const View &v) {
  uint32_t t = v.now;
  if (v.home == Home::Guide) { drawGuide(g, v); return; }
  drawSky(t);
  drawBattery(v.batteryV, t);
  float bob = wave(t, 2.8f) * 1.4f;
  switch (v.home) {
    case Home::NoCompass:
      drawStar(40, 40, 18, 0, Face::Sad, t);
      art.show(g);
      words(g, v, "no compass", color::redLight, "check my wires", color::cream);
      break;

    case Home::NoCar:
      drawStar(40, 41 + bob, 18, 4 * wave(t, 4), Face::Awake, t);
      twinkles(40, 41, 24, t);
      art.show(g);
      words(g, v, "just parked?", color::cream, "tap to save", color::gold);
      break;

    case Home::Arrived:
      drawGround();
      art.sprite(carSide, 23, GROUND - 14);
      confetti((t - v.since) * 0.001f);
      drawStar(40, 28 - 3 * fabsf(wave(t, 1.4f)), 12, 10 * wave(t, 1.4f), Face::Happy, t);
      twinkles(40, 28, 19, t);
      art.show(g);
      words(g, v, "you made it", color::gold, "look around", color::cream);
      break;

    case Home::Parked:
      drawGround();
      art.sprite(carSide, 23, GROUND - 14);
      drawStar(40, 27 + bob, 12, 3 * wave(t, 4), Face::Awake, t);
      twinkles(40, 27, 19, t);
      art.show(g);
      words(g, v, "car is saved", color::gold, "off you go", color::cream);
      break;

    case Home::Riding: {
      // The road runs by under the car.
      drawGround();
      for (int i = 0; i < 5; i++) art.rect(78 - (int)(t / 45 + i * 19) % 95, GROUND + 6, 8, 2, color::groundEdge);
      art.sprite(carSide, 23, GROUND - 14 - (int)(t / 260 % 2));
      drawStar(40, 27 + bob, 12, 0, Face::Happy, t);
      art.show(g);
      words(g, v, "enjoy the ride", color::gold, "I'll save the spot", color::cream);
      break;
    }

    case Home::Parking:
      drawGround();
      art.sprite(carSide, 23, GROUND - 14);
      drawStar(40, 27, 12, 0, Face::Awake, t);
      for (int i = 0; i < 3; i++) art.rect(34 + i * 5, GROUND + 6, 2, 2, (int)(t / 300 % 4) > i ? color::gold : color::groundEdge);
      art.show(g);
      words(g, v, "car is off", color::gold, "saving the spot", color::cream);
      break;

    default: {  // Saving, WaitingForGps
      // A satellite circles the star until it answers.
      Point p = polar(40, 40, 25, t * 0.09f);
      for (int i = 0; i < 12; i++) { Point d = polar(40, 40, 25, i * 30); art.dot((int)d.x, (int)d.y, color::grayDark); }
      drawStar(40, 40, 15, 0, Face::Awake, t);
      art.sprite(satellite, (int)p.x - 4, (int)p.y - 3);
      art.show(g);
      words(g, v, v.gpsTalking ? "finding GPS" : "no GPS yet", color::gold,
            v.home == Home::Saving ? "stay by the car" : "stay outside", color::cream);
    }
  }
}

inline void drawMessage(Canvas &g, const View &v, float t) {
  uint32_t now = v.now;
  float hop = 6 * fabsf(sinf(t * 6)) * expf(-t * 1.1f);
  drawSky(now);
  switch (v.mood) {
    case Mood::Love:   // car saved
      drawGround();
      art.sprite(carSide, 23, GROUND - 14);
      drawStar(40, 28 - hop, 12, 0, Face::Happy, now);
      twinkles(40, 28, 19, now);
      break;
    case Mood::Sleepy: drawStar(40, 42 + wave(now, 4), 18, -8, Face::Asleep, now); break;
    case Mood::Sad: drawStar(40, 40, 18, 0, Face::Sad, now); break;
    default:
      if (v.mood == Mood::Joy) confetti(t);
      drawStar(40, 41 - hop, 18, 0, Face::Happy, now);
      twinkles(40, 41, 24, now);
  }
  art.show(g);
  if (v.mood == Mood::Sleepy)
    for (int i = 0; i < 3; i++) {
      float u = fraction(t * 0.4f + i * 0.33f);
      g.letterTurned(fontSmall, 'z', 156 + (int)(7 * u) * 3, 96 - (int)(12 * u) * 3, 0, 1, u < 0.7f ? color::cream : color::gray);
    }
  words(g, v, v.top, v.mood == Mood::Sad ? color::redLight : color::gold, v.bottom, color::cream);
}

inline void drawScreen(Canvas &g, const View &v) {
  char buf[16];
  uint32_t now = v.now;
  float t = (now - v.since) * 0.001f;  // seconds on this screen
  switch (v.screen) {
    case Screen::Hello: {
      // The star falls in with a trail, then settles.
      float in = least(1, t / 0.8f), away = (1 - in) * (1 - in);
      drawSky(now);
      for (int i = 1; i < 14 && in < 1; i++) {
        Point p = {40 + 60 * away + i * 3, 41 - 50 * away - i * 2.5f};
        art.disc(p.x, p.y, 5 - i * 0.35f, i < 5 ? color::gold : (i < 9 ? color::goldDark : color::sky3));
      }
      drawStar(40 + 60 * away, 41 - 50 * away, 18, 200 * away, in < 1 ? Face::Awake : Face::Happy, now);
      if (in >= 1) twinkles(40, 41, 24, now);
      art.show(g);
      words(g, v, "Carina Star", color::gold, "find your car", color::cream);
      break;
    }
    case Screen::Home: drawHome(g, v); break;
    case Screen::Message: drawMessage(g, v, t); break;
    case Screen::ConfirmSave:
      drawSky(now);
      if (v.canUndo) {
        for (int i = 0; i < 3; i++) drawButton(MENU_Y[i], i == 0);
        art.show(g);
        g.textCentered(fontSmall, 120, MENU_Y[0] - 1, "yes, here", color::ink);
        shadowCentered(g, fontSmall, MENU_Y[1] - 2, "last spot", color::cream);
        shadowCentered(g, fontSmall, MENU_Y[2] - 2, "no, go back", color::cream);
        rimTop.draw(g, "new spot?", color::gold, now, v.since);
        break;
      }
      art.sprite(carSide, 23, 17);
      drawButton(CONFIRM_SAVE_Y, true);
      drawButton(CONFIRM_KEEP_Y, false);
      art.show(g);
      g.textCentered(fontSmall, 120, CONFIRM_SAVE_Y - 1, "yes, here", color::ink);
      shadowCentered(g, fontSmall, CONFIRM_KEEP_Y - 2, "no, go back", color::cream);
      rimTop.draw(g, "parked again?", color::gold, now, v.since);
      break;
    case Screen::Menu:
      art.clear(color::sky0);
      drawButton(SETUP_Y, false);
      drawButton(OFF_Y, false);
      art.show(g);
      shadowCentered(g, fontSmall, SETUP_Y - 2, "set compass", color::cream);
      shadowCentered(g, fontSmall, OFF_Y - 2, "turn off", color::cream);
      {
        int left = batteryPercent(v.batteryV);
        if (v.batteryV < 2.5f) snprintf(buf, sizeof(buf), "no battery");
        else snprintf(buf, sizeof(buf), "battery %d%%", left);
        words(g, v, buf, left > 40 ? color::leafLight : (left > 15 ? color::gold : color::redLight), "back", color::gold);
      }
      break;
    case Screen::Intro:
      drawSky(now);
      drawCompass(40, 40, 18, 70 * wave(now, 3.0f) + 25 * wave(now, 1.1f));
      art.show(g);
      words(g, v, "set up compass", color::cream, "tap to start", color::gold);
      break;
    case Screen::Calibrate:
      art.clear(color::sky0);
      // A ring of lamps that light up as more directions are covered.
      for (int i = 0; i < 24; i++) {
        Point p = polar(39.5f, 39.5f, 26.5f, i * 15);
        bool lit = i < v.progress * 24, next = i == (int)(v.progress * 24) && now / 200 % 2;
        art.rect((int)p.x - 1, (int)p.y - 1, 3, 3, lit ? color::gold : (next ? color::goldDark : color::sky2));
        if (lit) art.dot((int)p.x - 1, (int)p.y - 1, color::goldLight);
      }
      drawStar(40, 36, 13, now * 0.12f, Face::Awake, now);  // it rolls, so do the same with the handheld
      art.show(g);
      snprintf(buf, sizeof(buf), "%d%%", (int)(v.progress * 100));
      shadowCentered(g, fontSmall, 166, buf, color::cream);
      words(g, v, "roll me around", color::gold, "every direction", color::cream);
      break;
    case Screen::LayFlat:
      // The handheld from the side, coming to rest on a table.
      art.clear(color::sky0);
      drawStars(now, 40);
      art.rect(12, 52, 56, 3, color::goldDark);
      art.rect(12, 55, 56, 1, color::ink);
      {
        int y = 45 - (int)(10 * most(0, wave(now, 3)));
        art.rect(26, y, 28, 6, color::gold);
        art.rect(26, y, 28, 2, color::goldLight);
        art.rect(33, y - 1, 14, 1, color::cream);
      }
      art.show(g);
      words(g, v, "lay me flat", color::gold, "screen facing up", color::cream);
      break;
    case Screen::StandUp:
      drawSky(now);
      {
        int y = 12 - (int)(2 * wave(now, 1.2f));   // an arrow at the top point
        for (int i = 0; i < 4; i++) art.rect(40 - i, y + i, 2 * i, 1, color::leafLight);
        art.rect(39, y + 4, 2, 4, color::leaf);
      }
      drawStar(40, 43, 19, 0, Face::Happy, now);
      art.rect(12, 62, 56, 2, color::goldDark);
      art.show(g);
      words(g, v, "stand me up", color::gold, "USB at the bottom", color::cream);
      break;
  }
}
