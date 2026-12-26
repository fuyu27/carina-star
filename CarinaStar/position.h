// Makes the most of the GPS: a steadier position, a better car spot, and a careful
// "you made it". No hardware access here, so it can be tested on a computer.
#pragma once
#include "geo.h"

// One GPS reading. The speeds come from the radio signal's pitch, which is far more
// precise than comparing two positions.
struct Fix {
  LatLon pos;
  float errorM = 999;
  bool hasSpeed = false;
  Offset speed;            // meters per second
  uint32_t at = 0;         // milliseconds

  float pace() const { return hasSpeed ? hypotf(speed.north, speed.east) : -1; }
};

// Kalman filter for the position: moves along with the measured speed, then corrects
// a little toward each reading. GPS error changes slowly, so one reading proves little.
class PositionFilter {
 public:
  void add(const Fix &f) {
    float dt = (f.at - at_) * 0.001f, r = 3 * f.errorM * f.errorM;
    at_ = f.at;
    if (!f.hasSpeed || !ready_ || dt > 10) { start(f, r); return; }
    pos_ = moved(pos_, {f.speed.north * dt, f.speed.east * dt});
    p_ += 0.3f * dt;
    Offset off = offsetBetween(pos_, f.pos);
    float jump = hypotf(off.north, off.east);
    // Repeatedly far off means the filter is the one that is wrong.
    if (jump <= fmaxf(20, 3 * f.errorM)) far_ = 0;
    else if (++far_ >= 4) { start(f, r); return; }
    else return;
    float k = p_ / (p_ + r);
    pos_ = moved(pos_, {off.north * k, off.east * k});
    p_ *= 1 - k;
  }
  LatLon pos() const { return pos_; }

 private:
  bool ready_ = false;
  LatLon pos_;
  float p_ = 0;
  int far_ = 0;
  uint32_t at_ = 0;

  void start(const Fix &f, float r) { ready_ = true; pos_ = f.pos; p_ = r; far_ = 0; }
};

// Finds the exact place where the person tapped save. Every later reading helps too:
// it takes off how far the person has walked since, and averages what is left.
class SpotFinder {
 public:
  void start() { *this = SpotFinder(); active_ = true; }
  void stop() { active_ = false; }
  bool active() const { return active_; }
  LatLon spot() const { return moved(origin_, {n_ / w_, e_ / w_}); }
  bool any() const { return w_ > 0; }
  float bestErrorM() const { return best_; }

  void add(const Fix &f) {
    if (!active_ || f.errorM > 50) return;
    float dt = (f.at - at_) * 0.001f, age = (f.at - firstAt_) * 0.001f;
    at_ = f.at;
    if (w_ == 0) { origin_ = f.pos; firstAt_ = f.at; age = 0; }
    else if (!f.hasSpeed || dt > 3.5f || age > REFINE_S || f.pace() > 4) {  // lost track of the walk
      if (!f.hasSpeed && age < 5 && distanceM(origin_, f.pos) < 5) dt = 0;   // no speed known: standing still is fine
      else { active_ = false; return; }
    } else {
      walked_.north += f.speed.north * dt;
      walked_.east += f.speed.east * dt;
    }
    Offset o = offsetBetween(origin_, f.pos);
    float drift = 0.1f * age, w = 1 / (f.errorM * f.errorM + drift * drift);
    n_ += w * (o.north - walked_.north);
    e_ += w * (o.east - walked_.east);
    w_ += w;
    best_ = fminf(best_, f.errorM);
  }

 private:
  static constexpr float REFINE_S = 45;
  bool active_ = false;
  LatLon origin_;
  Offset walked_;
  float n_ = 0, e_ = 0, w_ = 0, best_ = 999;
  uint32_t firstAt_ = 0, at_ = 0;
};

// Next to the car right after saving, on the way, or back at the car.
enum class Near : uint8_t { Parked, Away, Arrived };

class Arrival {
 public:
  Near state() const { return state_; }
  void saved() { state_ = Near::Parked; since_ = 0; }
  void reset() { state_ = Near::Away; since_ = 0; }

  // Returns true at the moment of arriving. A change has to last, so one bad
  // reading cannot trigger it.
  bool update(uint32_t now, float meters, float errorM) {
    if (errorM > 20) { since_ = 0; return false; }
    float radius = fmaxf(ARRIVE_RADIUS_M, fminf(errorM * 1.2f, 12));
    bool change = state_ == Near::Away ? meters < radius : meters > radius + (state_ == Near::Arrived ? 8 : 6);
    if (!change) { since_ = 0; return false; }
    if (since_ == 0) since_ = now | 1;
    if (now - since_ < (state_ == Near::Away ? 3000u : 2000u) && meters < 40) return false;
    since_ = 0;
    state_ = state_ == Near::Away ? Near::Arrived : Near::Away;
    return state_ == Near::Arrived;
  }

 private:
  Near state_ = Near::Away;
  uint32_t since_ = 0;
};
