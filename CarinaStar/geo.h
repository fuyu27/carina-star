// Distance and direction between two GPS points.
#pragma once
#include <math.h>
#include <stdint.h>

// Degrees times 10,000,000. A float would round a position by up to a few meters.
struct LatLon { int32_t lat = 0, lon = 0; };

constexpr float DEG = 57.2957795f;

inline float wrap360(float a) { a = fmodf(a, 360.0f); return a < 0 ? a + 360.0f : a; }
inline float wrap180(float a) { a = wrap360(a); return a > 180.0f ? a - 360.0f : a; }

// Flat-earth math. The error is tiny at walking and parking distances.
inline void distanceAndBearing(LatLon from, LatLon to, float &meters, float &bearingDeg) {
  constexpr double M_PER_UNIT = 0.0111194927;  // meters per 1e-7 degree of latitude
  double dLat = (double)to.lat - from.lat;
  double dLon = (double)to.lon - from.lon;
  if (dLon > 1.8e9) dLon -= 3.6e9;
  if (dLon < -1.8e9) dLon += 3.6e9;
  double midLat = ((double)from.lat + to.lat) * 0.5e-7 / 57.29577951308232;
  double north = dLat * M_PER_UNIT;
  double east = dLon * M_PER_UNIT * cos(midLat);
  meters = (float)sqrt(north * north + east * east);
  bearingDeg = wrap360((float)atan2(east, north) * DEG);
}

// Moves a point by meters north and east, and the other way around.
struct Offset { float north = 0, east = 0; };

inline LatLon moved(LatLon p, Offset by) {
  double lonScale = cos(p.lat * 1e-7 / 57.29577951308232);
  return {p.lat + (int32_t)lround(by.north / 0.0111194927), p.lon + (int32_t)lround(by.east / 0.0111194927 / lonScale)};
}
inline Offset offsetBetween(LatLon from, LatLon to) {
  float m, deg;
  distanceAndBearing(from, to, m, deg);
  return {m * cosf(deg / DEG), m * sinf(deg / DEG)};
}
inline float distanceM(LatLon a, LatLon b) { float m, deg; distanceAndBearing(a, b, m, deg); return m; }
