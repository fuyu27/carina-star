// Pixel art: a small 80 x 80 picture shown three times bigger, plus the sprites.
#pragma once
#include "gfx.h"

constexpr int ART = 80, ART_SCALE = SCREEN / ART;

namespace color {
constexpr uint16_t ink = rgb(38, 24, 44);
constexpr uint16_t sky0 = rgb(22, 20, 50), sky1 = rgb(38, 32, 78), sky2 = rgb(70, 46, 102), sky3 = rgb(122, 66, 112), sky4 = rgb(190, 100, 104);
constexpr uint16_t ground = rgb(44, 40, 84), groundEdge = rgb(98, 86, 146);
constexpr uint16_t cream = rgb(255, 240, 206), soft = rgb(196, 184, 214), gray = rgb(140, 134, 166), grayDark = rgb(92, 86, 122);
constexpr uint16_t gold = rgb(255, 206, 84), goldLight = rgb(255, 240, 160), goldDark = rgb(214, 136, 48);
constexpr uint16_t leaf = rgb(126, 218, 112), leafLight = rgb(204, 248, 160), leafDark = rgb(54, 150, 92);
constexpr uint16_t red = rgb(240, 92, 84), redLight = rgb(255, 156, 132), redDark = rgb(166, 50, 72);
constexpr uint16_t teal = rgb(72, 158, 172), tealLight = rgb(128, 208, 206), tealDark = rgb(40, 98, 128);
}

// Letters in the sprites below stand for these colors. '.' is see-through.
inline bool spriteColor(char k, uint16_t &c) {
  switch (k) {
    case 'o': c = color::ink; return true;
    case 'y': c = color::gold; return true;
    case 'Y': c = rgb(232, 164, 60); return true;
    case 'L': c = color::goldLight; return true;
    case 't': c = color::teal; return true;
    case 'T': c = color::tealDark; return true;
    case 'l': c = color::tealLight; return true;
    case 'w': c = color::cream; return true;
    case 'g': c = color::gray; return true;
    case 'R': c = color::red; return true;
    case 'q': c = color::redLight; return true;
    case 'D': c = color::redDark; return true;
    default: return false;
  }
}

template <int H> struct Sprite { const char *row[H]; };

// ---------- Things ----------
const Sprite<16> carSide = {{
  "...........oooooooooooo...........",
  ".........ooRqqqqqqqqqqRoo.........",
  "........oRRoooooooooooRRRo........",
  ".......oRRollllollllloRRRo........",
  "......oRRolwlllolwllllooRRo.......",
  ".....oRRollwllloollwllloRRRo......",
  "..oooRRRollllllollllllloRRRRooooo.",
  ".oqqqqqqqRRRRRRoRRRRRRRRqqqqqqqqqo",
  "oDRRRRRRRRRRRRRoRRRwwRRRRRRRRRRLLo",
  "oDDRRRRRRRRRRRRoRRRRRRRRRRRRRRRLLo",
  "oDRRRooooRRRRRRoRRRRRRRoooooRRRRRo",
  "ogDDoooooooDDDDoDDDDDDoooooooDDDgo",
  ".ooooogggoooooooooooooooggggoooooo",
  "....oogwgoo............oogwgoo....",
  "....oogggoo............oogggoo....",
  ".....ooooo..............ooooo.....",
}};
const Sprite<11> starSmall = {{   // sits on the rim and shows where the car is
  ".....o.....",
  "....oLo....",
  "....oyo....",
  "ooooLyYoooo",
  "oLLLyyyyYYo",
  ".oLyyyyyYo.",
  "..oyyyyYo..",
  "..oyyyyYo..",
  ".oLyYoyYYo.",
  ".oyYo.oYYo.",
  "..oo...oo..",
}};
const Sprite<7> satellite = {{"tto...ott", "tlooooolt", "ttogwgott", "ooowwwooo", "ttogwgott", "tlooooolt", "tto...ott"}};

// ---------- The small picture ----------
class Art {
 public:
  uint16_t px[ART * ART];

  void clear(uint16_t c) { for (auto &p : px) p = c; }
  void dot(int x, int y, uint16_t c) { if (x >= 0 && y >= 0 && x < ART && y < ART) px[y * ART + x] = c; }
  void rect(int x, int y, int w, int h, uint16_t c) {
    for (int j = y; j < y + h; j++) for (int i = x; i < x + w; i++) dot(i, j, c);
  }
  void disc(float cx, float cy, float r, uint16_t c) {
    for (int y = (int)(cy - r); y <= cy + r; y++) for (int x = (int)(cx - r); x <= cx + r; x++) {
      float dx = x + 0.5f - cx, dy = y + 0.5f - cy;
      if (dx * dx + dy * dy < r * r) dot(x, y, c);
    }
  }
  // Hard-edged shape, up to 12 corners.
  void polygon(const Point *p, int n, uint16_t c) {
    for (int y = 0; y < ART; y++) {
      float sy = y + 0.5f, xs[12];
      int k = 0;
      for (int i = 0, j = n - 1; i < n; j = i++)
        if ((p[j].y <= sy) != (p[i].y <= sy) && k < 12)
          xs[k++] = p[j].x + (sy - p[j].y) * (p[i].x - p[j].x) / (p[i].y - p[j].y);
      for (int i = 1; i < k; i++)
        for (int j = i; j > 0 && xs[j] < xs[j - 1]; j--) { float t = xs[j]; xs[j] = xs[j - 1]; xs[j - 1] = t; }
      for (int i = 0; i + 1 < k; i += 2)
        for (int x = (int)ceilf(xs[i] - 0.5f); x + 0.5f < xs[i + 1]; x++) dot(x, y, c);
    }
  }
  // flip mirrors it, turns is a number of quarter turns.
  template <int H> void sprite(const Sprite<H> &s, int x, int y, bool flip = false, int turns = 0) {
    int w = (int)strlen(s.row[0]);
    for (int j = 0; j < H; j++) for (int i = 0; i < w && s.row[j][i]; i++) {
      uint16_t c;
      if (!spriteColor(s.row[j][i], c)) continue;
      int u = flip ? w - 1 - i : i, v = j;
      switch (turns & 3) {
        case 1: { int t = u; u = H - 1 - v; v = t; break; }
        case 2: u = w - 1 - u; v = H - 1 - v; break;
        case 3: { int t = u; u = v; v = w - 1 - t; break; }
      }
      dot(x + u, y + v, c);
    }
  }

  void show(Canvas &g) const {
    for (int y = 0; y < ART; y++) {
      uint16_t *row = g.px + y * ART_SCALE * SCREEN, *d = row;
      for (int x = 0; x < ART; x++) for (int k = 0; k < ART_SCALE; k++) *d++ = px[y * ART + x];
      for (int k = 1; k < ART_SCALE; k++) memcpy(row + k * SCREEN, row, SCREEN * sizeof(uint16_t));
    }
  }
};
