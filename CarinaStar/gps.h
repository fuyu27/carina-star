// Reads the GPS. Understands both u-blox UBX (NAV-PVT) and plain NMEA (GGA),
// because we do not know yet which one the M10-18 sends.
// No hardware access here: feed() takes bytes, buildSetup() makes bytes.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "geo.h"

struct GpsData {
  bool fix = false;
  LatLon pos;
  float errorM = 999;     // estimated position error
  int satellites = 0;
  uint32_t fixAt = 0;     // time of the last good fix
  uint32_t fixes = 0;     // counts the good fixes
  bool hasSpeed = false;  // only u-blox messages carry it
  Offset speed;           // meters per second
  uint32_t messageAt = 0; // time of the last valid message, fix or not
  bool everMessage = false;
};

// Where the star is right now. known: had a fix at some point, fix: has one now.
struct Here { bool fix, known; LatLon pos; float errorM; };

class GpsParser {
 public:
  GpsData data;

  // Returns true when this byte completed a valid message.
  bool feed(uint8_t c, uint32_t now) {
    bool a = feedUbx(c, now), b = feedNmea(c, now);
    return a || b;
  }

  // Adds the u-blox header and checksum. Returns the total length.
  static int frame(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *payload, int len) {
    out[0] = 0xB5; out[1] = 0x62; out[2] = cls; out[3] = id;
    out[4] = len & 0xFF; out[5] = len >> 8;
    memcpy(out + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a += out[i]; b += a; }
    out[6 + len] = a; out[7 + len] = b;
    return len + 8;
  }

  // Asks a u-blox M10 for NAV-PVT messages. Stored in its RAM only.
  static int buildSetup(uint8_t *out) {
    const uint8_t p[] = {0, 1, 0, 0,                 // version, layer = RAM
                         0x07, 0x00, 0x91, 0x20, 1,  // MSGOUT NAV-PVT on UART1
                         0x01, 0x00, 0x74, 0x10, 1,  // UART1 sends UBX
                         0x21, 0x00, 0x11, 0x20, 0}; // motion model: portable
    return frame(out, 0x06, 0x8A, p, sizeof(p));
  }

  // Tells the GPS to sleep until it sees activity on its RX wire.
  static int buildSleep(uint8_t *out) {
    const uint8_t p[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0x06, 0, 0, 0, 0x08, 0, 0, 0};
    return frame(out, 0x02, 0x41, p, sizeof(p));
  }

 private:
  // ----- UBX -----
  int st_ = 0, len_ = 0, got_ = 0;
  uint8_t cls_ = 0, id_ = 0, ckA_ = 0, ckB_ = 0, buf_[100];
  bool ckOk_ = false;
  uint32_t pvtAt_ = 0;
  bool everPvt_ = false;

  void ck(uint8_t c) { ckA_ += c; ckB_ += ckA_; }

  bool feedUbx(uint8_t c, uint32_t now) {
    switch (st_) {
      case 0: st_ = c == 0xB5 ? 1 : 0; break;
      case 1: st_ = c == 0x62 ? 2 : (c == 0xB5 ? 1 : 0); ckA_ = ckB_ = 0; break;
      case 2: cls_ = c; ck(c); st_ = 3; break;
      case 3: id_ = c; ck(c); st_ = 4; break;
      case 4: len_ = c; ck(c); st_ = 5; break;
      case 5: len_ |= c << 8; ck(c); got_ = 0; st_ = len_ > 1024 ? 0 : (len_ ? 6 : 7); break;
      case 6:
        if (got_ < (int)sizeof(buf_)) buf_[got_] = c;
        ck(c);
        if (++got_ == len_) st_ = 7;
        break;
      case 7: ckOk_ = c == ckA_; st_ = 8; break;
      case 8:
        st_ = 0;
        if (!ckOk_ || c != ckB_) break;
        data.messageAt = now; data.everMessage = true;
        if (cls_ == 0x01 && id_ == 0x07 && len_ == 92) readPvt(now);
        return true;
    }
    return false;
  }

  int32_t i32(int o) const {
    return (int32_t)((uint32_t)buf_[o] | (uint32_t)buf_[o + 1] << 8 |
                     (uint32_t)buf_[o + 2] << 16 | (uint32_t)buf_[o + 3] << 24);
  }

  void readPvt(uint32_t now) {
    pvtAt_ = now; everPvt_ = true;
    int fixType = buf_[20];
    data.satellites = buf_[23];
    data.fix = (buf_[21] & 1) && (fixType == 2 || fixType == 3 || fixType == 4);
    if (!data.fix) return;
    data.pos.lon = i32(24);
    data.pos.lat = i32(28);
    data.errorM = (uint32_t)i32(40) * 0.001f;
    data.hasSpeed = true;
    data.speed = {i32(48) * 0.001f, i32(52) * 0.001f};
    data.fixAt = now;
    data.fixes++;
  }

  // ----- NMEA -----
  char line_[100];
  int n_ = 0;
  bool inLine_ = false;

  bool feedNmea(uint8_t c, uint32_t now) {
    if (c == '$') { inLine_ = true; n_ = 0; return false; }
    if (!inLine_) return false;
    if (c == '\r' || c == '\n') {
      inLine_ = false;
      line_[n_] = 0;
      return readLine(now);
    }
    if (c < 32 || c > 126 || n_ >= (int)sizeof(line_) - 1) { inLine_ = false; return false; }
    line_[n_++] = c;
    return false;
  }

  bool readLine(uint32_t now) {
    char *star = strchr(line_, '*');
    if (!star || strlen(star) < 3) return false;
    uint8_t sum = 0;
    for (char *p = line_; p < star; p++) sum ^= (uint8_t)*p;
    if (strtoul(star + 1, nullptr, 16) != sum) return false;
    *star = 0;
    data.messageAt = now; data.everMessage = true;
    // UBX carries a real error estimate, so prefer it when it is there.
    if (everPvt_ && now - pvtAt_ < 3000) return true;
    if (strlen(line_) < 6 || strncmp(line_ + 2, "GGA", 3) != 0) return true;

    char *f[15];
    int nf = 0;
    for (char *p = line_; nf < 15; ) {
      f[nf++] = p;
      p = strchr(p, ',');
      if (!p) break;
      *p++ = 0;
    }
    if (nf < 9) return true;
    data.satellites = atoi(f[7]);
    data.fix = atoi(f[6]) > 0 && f[2][0] && f[4][0];
    if (!data.fix) return true;
    data.pos.lat = degrees7(f[2], f[3][0] == 'S');
    data.pos.lon = degrees7(f[4], f[5][0] == 'W');
    float hdop = f[8][0] ? atof(f[8]) : 5;
    data.errorM = fmaxf(3.0f, hdop * 4.0f);  // rough guess
    data.hasSpeed = false;
    data.fixAt = now;
    data.fixes++;
    return true;
  }

  // "4216.80000" (degrees and minutes) to degrees times 1e7.
  static int32_t degrees7(const char *s, bool negative) {
    double v = atof(s);
    int deg = (int)(v / 100);
    double d = deg + (v - deg * 100.0) / 60.0;
    int32_t r = (int32_t)llround(d * 1e7);
    return negative ? -r : r;
  }
};
