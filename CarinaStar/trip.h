// Decides when the car has been parked, from two things: can the star hear the car
// unit, and where does the GPS say it is. No hardware access here, so it can be tested
// on a computer. The Trip struct is kept in memory that survives deep sleep.
#pragma once
#include "geo.h"

enum class Phase : uint8_t {
  Away,      // car unit not heard
  Riding,    // heard, GPS on
  Resting,   // heard, but not moving for a while (some cars keep USB power on), GPS off
  Locating,  // it went quiet, still looking for a position
};

enum class Parked : uint8_t { No, Yes, Roughly, Unknown };  // Unknown: parked, but no position at all

struct Hearing { bool heard; int rssi; bool fix; LatLon pos; float errorM; float speed = -1; };  // speed in m/s, -1 unknown

constexpr uint32_t CHECK_AWAY_S = 60, CHECK_RIDING_S = 15, CHECK_LOST_S = 8;
constexpr uint32_t REST_AFTER_S = 600, LOCATE_S = 180;
constexpr int QUIET_CHECKS = 3;            // misses in a row before it counts as parked
constexpr float IN_CAR_RSSI = -70;         // a first guess, learned while driving
constexpr float WEAKER_DB = 10;            // this much weaker than in the car means walking away
constexpr float DRIVING_SPEED = 3;         // m/s, faster than walking
constexpr uint32_t FRESH_S = 45;           // an older position is not where the car stopped
constexpr uint32_t OLD_S = 90;             // too old even for a rough guess
constexpr float RIDE_MAX_ERROR_M = 30, LOCATE_MAX_ERROR_M = 50;
constexpr float DRIVING_STEP_M = 40;       // farther than anyone walks within range of the car
constexpr float REST_MOVE_M = 60, TRIP_MOVE_M = 100;

struct Trip {
  Phase phase = Phase::Away;
  bool gpsOn = false;        // should the GPS keep running while the star sleeps
  uint32_t nextAt = 0;       // time of the next check, in seconds
  LatLon spot;               // where the car is, valid when step() returns Yes or Roughly
  bool moved = false;        // the car really went somewhere since it was first heard
  bool tapped = false;       // the person saved the spot by hand during this trip

  // Call at nextAt. now is in seconds.
  Parked step(uint32_t now, const Hearing &h) {
    bool good = h.fix && h.errorM <= RIDE_MAX_ERROR_M;
    nextAt = now + CHECK_AWAY_S;
    switch (phase) {
      case Phase::Away:
        if (!h.heard) return Parked::No;
        *this = Trip();
        startRiding(now);
        if (good) track(now, h);
        lastStrong_ = strong(h);
        heardFrom_ = now;
        nextAt = now + CHECK_RIDING_S;
        break;

      case Phase::Riding:
        nextAt = now + CHECK_RIDING_S;
        if (!h.heard) return quiet(now, h, good);
        misses_ = 0;
        if (good) track(now, h);
        lastStrong_ = strong(h);
        if (now - restAt_ > REST_AFTER_S) { phase = Phase::Resting; gpsOn = false; checks_ = 0; nextAt = now + CHECK_AWAY_S; }
        break;

      case Phase::Resting:
        if (!h.heard) return quiet(now, h, false);
        misses_ = 0;
        // Every ten minutes the GPS runs briefly to see whether the car drove off.
        if (++checks_ < 10) { gpsOn = false; break; }
        gpsOn = true;
        nextAt = now + CHECK_RIDING_S;
        if (good && (!hasRide_ || distanceM(h.pos, ride_) > TRIP_MOVE_M)) { startRiding(now); track(now, h); }
        else if (good || checks_ > 12) { gpsOn = false; checks_ = 0; }
        break;

      case Phase::Locating:
        nextAt = now + CHECK_LOST_S;
        if (h.heard) { startRiding(now); nextAt = now + CHECK_RIDING_S; break; }
        if (h.fix && h.errorM <= LOCATE_MAX_ERROR_M) {
          bool same = rested_ && hasRide_ && distanceM(h.pos, ride_) < 150;  // car never left where it rested
          return finish(now, same ? ride_ : h.pos, same ? Parked::Yes : Parked::Roughly);
        }
        if (now - lostAt_ > LOCATE_S) {
          bool usable = hasRide_ && (rested_ || lostAt_ - rideAt_ < OLD_S);
          return finish(now, ride_, usable ? Parked::Roughly : Parked::Unknown);
        }
        break;
    }
    return Parked::No;
  }

  // Heard a moment ago, and now working out whether the car really switched off.
  bool saving() const { return phase == Phase::Locating || misses_ > 0; }

  // No position at all, but the car was on long enough to have gone somewhere.
  bool probablyMoved() const { return moved || lostAt_ - heardFrom_ > 180; }

  // The spot saved earlier is better when the car never moved from it,
  // or when the person tapped save at the same place.
  bool keepsOld(LatLon old) const { return (tapped || !moved) && distanceM(old, spot) < TRIP_MOVE_M; }

 private:
  bool hasRest_ = false, hasRide_ = false, hasStart_ = false, hasLost_ = false, lastStrong_ = false, lostRough_ = false, lostFresh_ = false, rested_ = false, hasMissedHere_ = false;
  // Last place next to the car, first place, last standstill, best guess, where the first miss was.
  LatLon ride_, start_, rest_, lost_, missedHere_;
  uint32_t rideAt_ = 0, restAt_ = 0, lostAt_ = 0, heardFrom_ = 0;
  float inCar_ = IN_CAR_RSSI;           // how strong the car unit sounds from inside
  int misses_ = 0, checks_ = 0;

  bool strong(const Hearing &h) const { return h.rssi >= inCar_ - WEAKER_DB; }

  void startRiding(uint32_t now) { phase = Phase::Riding; gpsOn = true; restAt_ = now; misses_ = 0; hasRest_ = false; }

  void track(uint32_t now, const Hearing &h) {
    if (!hasStart_) { hasStart_ = true; start_ = h.pos; }
    if (distanceM(h.pos, start_) > TRIP_MOVE_M) moved = true;
    if (!hasRest_ || distanceM(h.pos, rest_) > REST_MOVE_M) { hasRest_ = true; rest_ = h.pos; restAt_ = now; }
    bool driving = h.speed > DRIVING_SPEED;
    if (driving) inCar_ += (h.rssi - inCar_) * 0.3f;
    // A weak signal can mean the person is walking off while the car still has power.
    if (!driving && !strong(h) && hasRide_ && distanceM(h.pos, ride_) < DRIVING_STEP_M) { rideAt_ = now; return; }
    hasRide_ = true; ride_ = h.pos; rideAt_ = now;
  }

  // Not heard this time.
  Parked quiet(uint32_t now, const Hearing &h, bool good) {
    nextAt = now + CHECK_LOST_S;
    gpsOn = true;
    if (++misses_ == 1) {
      lostAt_ = now;
      missedHere_ = h.pos;
      hasMissedHere_ = good;
      rested_ = phase == Phase::Resting;
      lostFresh_ = good && lastStrong_;
      // The car just switched off: here is better than the last check, when it was still rolling.
      if (lostFresh_) { hasLost_ = true; lost_ = h.pos; lostRough_ = h.errorM > 15; }
      // Without a fresh position, keep looking instead of saving a place from earlier in the trip.
      else { hasLost_ = !rested_ && hasRide_ && now - rideAt_ < FRESH_S; lost_ = ride_; lostRough_ = !good; }
    } else if (good && hasLost_ && hasMissedHere_ && distanceM(h.pos, missedHere_) > 12 + 2.5f * (now - lostAt_)) {
      // Faster than walking, so the first miss was just a missed message on the road.
      lost_ = h.pos;
      lostRough_ = true;
    } else if (good && !hasLost_ && !rested_) {
      hasLost_ = lostRough_ = true;
      lost_ = h.pos;
    }
    if (misses_ < QUIET_CHECKS) return Parked::No;
    if (hasLost_) return finish(now, lost_, lostRough_ ? Parked::Roughly : Parked::Yes);
    phase = Phase::Locating;
    return Parked::No;
  }

  Parked finish(uint32_t now, LatLon where, Parked how) {
    spot = where;
    phase = Phase::Away;
    gpsOn = false;
    nextAt = now + CHECK_AWAY_S;
    return how;
  }
};
