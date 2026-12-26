// Smooth-edged drawing into a 240 x 240 picture held in memory.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "fonts.h"

constexpr int SCREEN = 240;

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)((r & 0xF8) << 8 | (g & 0xFC) << 3 | b >> 3);
}

struct Point { float x, y; };

// Quicker than fminf and fmaxf, which are real function calls on this chip.
inline float least(float a, float b) { return a < b ? a : b; }
inline float most(float a, float b) { return a > b ? a : b; }

class Canvas {
 public:
  uint16_t px[SCREEN * SCREEN];

  void clear(uint16_t c) { for (auto &p : px) p = c; }

  // Mixes color c into one pixel. a is 0 to 255.
  void blend(int x, int y, uint16_t c, int a) {
    if (x < 0 || y < 0 || x >= SCREEN || y >= SCREEN || a <= 0) return;
    uint16_t &d = px[y * SCREEN + x];
    if (a >= 255) { d = c; return; }
    int r = (d >> 11) + ((((c >> 11) - (d >> 11)) * a) >> 8);
    int g = ((d >> 5) & 63) + (((((c >> 5) & 63) - ((d >> 5) & 63)) * a) >> 8);
    int b = (d & 31) + ((((c & 31) - (d & 31)) * a) >> 8);
    d = (uint16_t)(r << 11 | g << 5 | b);
  }

  void fillRow(int y, int x0, int x1, uint16_t c) {
    for (uint16_t *p = px + y * SCREEN + x0, *end = px + y * SCREEN + x1; p < end; p++) *p = c;
  }

  // Any simple shape, up to 12 corners.
  void polygon(const Point *p, int n, uint16_t c) {
    float top = 1e9, bottom = -1e9;
    for (int i = 0; i < n; i++) { top = least(top, p[i].y); bottom = most(bottom, p[i].y); }
    int y0 = (int)most(0, floorf(top)), y1 = (int)least(SCREEN - 1, ceilf(bottom));
    constexpr int SUB = 4;
    for (int y = y0; y <= y1; y++) {
      float xs[SUB][12];
      int k[SUB];
      bool simple = true;
      for (int s = 0; s < SUB; s++) {
        float sy = y + (s + 0.5f) / SUB;
        float *x = xs[s];
        int m = 0;
        for (int i = 0, j = n - 1; i < n; j = i++) {
          Point a = p[j], b = p[i];
          if ((a.y <= sy) != (b.y <= sy) && m < 12) x[m++] = a.x + (sy - a.y) * (b.x - a.x) / (b.y - a.y);
        }
        for (int i = 1; i < m; i++)
          for (int j = i; j > 0 && x[j] < x[j - 1]; j--) { float t = x[j]; x[j] = x[j - 1]; x[j - 1] = t; }
        for (int i = 0; i < m; i++) x[i] = most(0, least(SCREEN, x[i]));
        k[s] = m;
        simple = simple && m == k[0];
      }
      // With the same number of edges all the way through the row, each span has a
      // solid middle that can be filled quickly. Otherwise treat the row as one span.
      int spans = simple ? k[0] / 2 : 1;
      for (int e = 0; e < spans; e++) {
        float lo = SCREEN, hi = 0, inL = 0, inR = SCREEN;
        for (int s = 0; s < SUB; s++) {
          if (k[s] < 2) continue;
          float l = xs[s][simple ? 2 * e : 0], r = xs[s][simple ? 2 * e + 1 : k[s] - 1];
          lo = least(lo, l); hi = most(hi, r); inL = most(inL, l); inR = least(inR, r);
        }
        if (hi <= lo) continue;
        int a = (int)lo, b = (int)hi, solidA = (int)inL + 1, solidB = (int)inR;
        if (b > SCREEN - 1) b = SCREEN - 1;
        bool solid = simple && solidB > solidA;
        for (int x = a; x <= b; x++) {
          if (solid && x == solidA) { fillRow(y, solidA, solidB, c); x = solidB; if (x > b) break; }
          float sum = 0;
          for (int s = 0; s < SUB; s++) {
            for (int i = simple ? 2 * e : 0; i + 1 < (simple ? 2 * e + 2 : k[s]); i += 2) {
              float w = least(xs[s][i + 1], x + 1) - most(xs[s][i], x);
              if (w > 0) sum += w;
            }
          }
          blend(x, y, c, (int)(sum * (255.0f / SUB) + 0.5f));
        }
      }
    }
  }

  // Straight line with smooth edges.
  void line(Point a, Point b, float w, uint16_t c) {
    // Cut off what is outside the screen.
    float t0 = 0, t1 = 1, dx = b.x - a.x, dy = b.y - a.y, m = w + 1;
    auto cut = [&](float d, float lo, float hi) {
      if (fabsf(d) < 1e-6f) return lo <= 0 && hi >= 0;
      float p = lo / d, q = hi / d;
      if (p > q) { float t = p; p = q; q = t; }
      t0 = most(t0, p); t1 = least(t1, q);
      return t0 < t1;
    };
    if (!cut(dx, -m - a.x, SCREEN + m - a.x) || !cut(dy, -m - a.y, SCREEN + m - a.y)) return;
    b = {a.x + dx * t1, a.y + dy * t1};
    a = {a.x + dx * t0, a.y + dy * t0};
    bool steep = fabsf(dy) > fabsf(dx);
    if (steep) { float t = a.x; a.x = a.y; a.y = t; t = b.x; b.x = b.y; b.y = t; }
    if (a.x > b.x) { Point t = a; a = b; b = t; }
    float run = b.x - a.x, slope = run > 1e-3f ? (b.y - a.y) / run : 0;
    float half = w * 0.5f * sqrtf(1 + slope * slope);
    int x0 = (int)floorf(a.x), x1 = (int)floorf(b.x);
    if (x0 < 0) x0 = 0;
    if (x1 > SCREEN - 1) x1 = SCREEN - 1;
    for (int x = x0; x <= x1; x++) {
      float ends = least(b.x, x + 1) - most(a.x, x);
      if (ends <= 0) continue;
      float mid = a.y + (x + 0.5f - a.x) * slope, lo = mid - half, hi = mid + half;
      for (int y = (int)floorf(lo); y < hi; y++) {
        int k = (int)((least(y + 1, hi) - most(y, lo)) * least(1, ends) * 255);
        if (steep) blend(y, x, c, k); else blend(x, y, c, k);
      }
    }
  }

  void disc(float cx, float cy, float r, uint16_t c) { ellipse(cx, cy, r, r, c); }

  void ellipse(float cx, float cy, float rx, float ry, uint16_t c) {
    if (rx < 0.3f || ry < 0.3f) return;
    float m = least(rx, ry), edge = 1 / m;
    for (int y = (int)floorf(cy - ry - 1); y <= cy + ry + 1; y++) {
      if (y < 0 || y >= SCREEN) continue;
      float dy = (y + 0.5f - cy) / ry, room = (1 - edge) * (1 - edge) - dy * dy;
      int solidA = SCREEN * 2, solidB = 0;
      if (edge < 1 && room > 0) {
        float h = rx * sqrtf(room);
        solidA = (int)most(0, ceilf(cx - h - 0.5f)); solidB = (int)least(SCREEN, floorf(cx + h + 0.5f));
      }
      for (int x = (int)floorf(cx - rx - 1); x <= cx + rx + 1; x++) {
        if (x >= solidA && x < solidB) { fillRow(y, x, solidB, c); x = solidB - 1; continue; }
        float dx = (x + 0.5f - cx) / rx, d2 = dx * dx + dy * dy;
        if (d2 > (1 + edge) * (1 + edge)) continue;
        blend(x, y, c, (int)(least(1, (1 - sqrtf(d2)) * m + 0.5f) * 255));
      }
    }
  }

  // A shape with soft round corners, like a pillow. r is how much rounder it gets.
  void puffy(const Point *p, int n, float r, uint16_t c) {
    polygon(p, n, c);
    for (int i = 0; i < n; i++) {
      Point a = p[i], b = p[(i + 1) % n];
      float dx = b.x - a.x, dy = b.y - a.y, len = sqrtf(dx * dx + dy * dy);
      if (len < 0.01f) continue;
      dx *= r / len; dy *= r / len;
      Point side[4] = {{a.x - dy, a.y + dx}, {b.x - dy, b.y + dx}, {b.x + dy, b.y - dx}, {a.x + dy, a.y - dx}};
      polygon(side, 4, c);
      disc(p[i].x, p[i].y, r, c);
    }
  }


  // Filled band between two radii. With sweep under 360 it is an arc that
  // starts at the top and runs clockwise.
  void ring(float cx, float cy, float r0, float r1, uint16_t c, float sweep = 360) {
    for (int y = (int)(cy - r1 - 1); y <= cy + r1 + 1; y++)
      for (int x = (int)(cx - r1 - 1); x <= cx + r1 + 1; x++) {
        float dx = x + 0.5f - cx, dy = y + 0.5f - cy, d2 = dx * dx + dy * dy;
        if (d2 > (r1 + 1) * (r1 + 1) || (r0 > 1 && d2 < (r0 - 1) * (r0 - 1))) continue;
        float d = sqrtf(d2), a = least(1, r1 - d + 0.5f);
        if (r0 > 0) a = least(a, d - r0 + 0.5f);
        if (a <= 0) continue;
        if (sweep < 360) {
          float ang = atan2f(dx, -dy) * 57.29578f;
          if (ang < 0) ang += 360;
          if (ang > sweep) continue;
        }
        blend(x, y, c, (int)(a * 255));
      }
  }

  void roundRect(float cx, float cy, float w, float h, float r, uint16_t c) {
    for (int y = (int)(cy - h / 2 - 1); y <= cy + h / 2 + 1; y++)
      for (int x = (int)(cx - w / 2 - 1); x <= cx + w / 2 + 1; x++) {
        float qx = fabsf(x + 0.5f - cx) - w / 2 + r, qy = fabsf(y + 0.5f - cy) - h / 2 + r;
        float ox = most(qx, 0), oy = most(qy, 0);
        float d = sqrtf(ox * ox + oy * oy) + least(most(qx, qy), 0) - r;
        blend(x, y, c, (int)(least(1, 0.5f - d) * 255));
      }
  }

  static int textWidth(const Font &f, const char *s) {
    int w = 0;
    for (; *s; s++) if (*s >= f.first && *s <= f.last) w += f.glyphs[*s - f.first].advance;
    return w;
  }

  // x is the left edge, cy the middle of the capital letters.
  void text(const Font &f, int x, int cy, const char *s, uint16_t c) {
    int base = cy + f.ascent / 2;
    for (; *s; s++) {
      if (*s < f.first || *s > f.last) continue;
      const Glyph &g = f.glyphs[*s - f.first];
      const uint8_t *b = f.bits + g.at;
      for (int i = 0; i < g.w * g.h; i++) {
        int v = i & 1 ? b[i / 2] & 15 : b[i / 2] >> 4;
        if (v) blend(x + g.dx + i % g.w, base + g.dy + i / g.w, c, v * 17);
      }
      x += g.advance;
    }
  }

  void textCentered(const Font &f, int cx, int cy, const char *s, uint16_t c) {
    text(f, cx - textWidth(f, s) / 2, cy, s, c);
  }

  // One letter, turned by angle (radians, clockwise). x, y is the middle of its baseline.
  void letterTurned(const Font &f, char ch, float x, float y, float angle, float size, uint16_t c) {
    if (ch < f.first || ch > f.last || size < 0.05f) return;
    const Glyph &g = f.glyphs[ch - f.first];
    if (!g.w) return;
    const uint8_t *b = f.bits + g.at;
    float cs = cosf(angle), sn = sinf(angle), ox = g.dx - g.advance * 0.5f, x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
    for (int k = 0; k < 4; k++) {
      float u = (ox + (k & 1 ? g.w : 0)) * size, v = (g.dy + (k & 2 ? g.h : 0)) * size;
      float px = x + u * cs - v * sn, py = y + u * sn + v * cs;
      x0 = least(x0, px); x1 = most(x1, px); y0 = least(y0, py); y1 = most(y1, py);
    }
    auto ink = [&](int i, int j) {
      if (i < 0 || j < 0 || i >= g.w || j >= g.h) return 0;
      int k = j * g.w + i;
      return k & 1 ? b[k / 2] & 15 : b[k / 2] >> 4;
    };
    float inv = 1 / size;
    for (int py = (int)floorf(y0) - 1; py <= y1 + 1; py++)
      for (int px = (int)floorf(x0) - 1; px <= x1 + 1; px++) {
        float dx = (px + 0.5f - x) * inv, dy = (py + 0.5f - y) * inv;
        float u = dx * cs + dy * sn - ox - 0.5f, v = -dx * sn + dy * cs - g.dy - 0.5f;
        if (u < -1 || v < -1 || u > g.w || v > g.h) continue;
        int i = (int)floorf(u), j = (int)floorf(v);
        float fu = u - i, fv = v - j;
        float a = (ink(i, j) * (1 - fu) + ink(i + 1, j) * fu) * (1 - fv) +
                  (ink(i, j + 1) * (1 - fu) + ink(i + 1, j + 1) * fu) * fv;
        blend(px, py, c, (int)(a * 17));
      }
  }
};
