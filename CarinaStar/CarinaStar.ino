// Carina Star v7: a compass that points back to your car.
//
// Board: ESP32S3 Dev Module, PSRAM: Disabled (OPI PSRAM would take the motor pin).
// Library: "SparkFun 9DoF IMU Breakout - ICM 20948 - Arduino Library".
//
// Tap   = save the car's spot
// Hold  = menu (battery level, compass setup, turn off)
// With the car unit plugged in, the star also saves the spot by itself after parking.
//
// Serial Monitor at 115200. Send h for a list of test commands.

#include <Preferences.h>
#include <ICM_20948.h>
#include <sys/time.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "config.h"
#include "geo.h"
#include "compass.h"
#include "gps.h"
#include "position.h"
#include "trip.h"
#include "beacon.h"
#include "gfx.h"
#include "screens.h"
#include "hardware.h"

#ifdef BOARD_HAS_PSRAM
#error "Set Tools > PSRAM to Disabled. PSRAM uses the motor pin (GPIO33)."
#endif

Canvas canvas;
Display display;
TouchPad touch;
Motor motor;
Gps gps;
ICM_20948_I2C imu;
Preferences store;

// ---------- Compass ----------
bool imuOk = false;
uint32_t imuTriedAt = 0, imuReadAt = 0;
Vec3 rawMag;
MagCal magCal;                 // field == 0 means not set up yet
Vec3 forward = {1, 0, 0};      // the star's top, as seen from the sensor
bool mounted = false;          // forward was learned with "lay me flat, stand me up"
MountFinder mount;
int frozenReads = 0;
Attitude attitude;
MagCalibrator calibrator;
float fieldNow = 0;            // smoothed field strength, spots nearby metal

// ---------- Car ----------
bool carSaved = false;
LatLon car;
bool saveWaiting = false;
uint32_t saveAskedAt = 0;
Arrival arrival;
bool aimed = false;
PositionFilter position;
SpotFinder spotFinder;         // sharpens the spot after a tap
uint32_t fixesSeen = 0;
uint32_t aimedAt = 0;

// ---------- Car unit ----------
enum class News : uint8_t { None, Found, Saved, Rough, NoSpot };
CarListener listener;
bool linked = false;           // has heard the car unit at least once
bool listening = false;
bool autoSaved = false;        // the star saved the spot by itself, so oldCar can be brought back
LatLon oldCar;
// These survive deep sleep.
RTC_DATA_ATTR constinit Trip trip;
RTC_DATA_ATTR News news = News::None;   // waiting to be shown

// ---------- Demo (serial command d) ----------
bool demo = false;
uint32_t demoAt = 0;

// ---------- Screen state ----------
View view;
uint32_t screenAt = 0, touchedAt = 0, batteryAt = 0, reportAt = 0;
int frames = 0;
float closest = -1;             // nearest to the car since the last touch, -1 = not measured yet
bool messageThenMount = false;

// Restarts the auto-off timer.
void stayAwake(uint32_t now) { touchedAt = now; closest = -1; }

int64_t clockMs() {  // keeps counting during deep sleep
  timeval t;
  gettimeofday(&t, nullptr);
  return t.tv_sec * 1000LL + t.tv_usec / 1000;
}

void go(Screen s) { view.screen = s; screenAt = view.since = millis(); }

void message(const char *top, const char *bottom, Mood mood) {
  view.top = top; view.bottom = bottom; view.mood = mood;
  go(Screen::Message);
}

// ---------- Memory that survives power off ----------
void loadSettings() {
  store.begin("carina", false);
  if (store.getBytesLength("cal") == sizeof(MagCal)) store.getBytes("cal", &magCal, sizeof(MagCal));
  // "fwd" came from setting north by hand in older versions. It will do until "top" is learned.
  mounted = store.getBytesLength("top") == sizeof(Vec3);
  const char *key = mounted ? "top" : "fwd";
  if (store.getBytesLength(key) == sizeof(Vec3)) store.getBytes(key, &forward, sizeof(Vec3));
  if (store.getBytesLength("car") == sizeof(LatLon)) {
    store.getBytes("car", &car, sizeof(LatLon));
    carSaved = true;
  }
  if (store.getBytesLength("old") == sizeof(LatLon)) {
    store.getBytes("old", &oldCar, sizeof(LatLon));
    autoSaved = true;
  }
  linked = store.getBool("unit", false);
}

// ---------- Compass ----------
void startImu(uint32_t now) {
  imuTriedAt = now;
  imu.begin(Wire, 1);
  imuOk = imu.status == ICM_20948_Stat_Ok;
  if (!imuOk) return;
  // The library leaves the chip's own noise filters off.
  ICM_20948_dlpcfg_t smooth;
  smooth.a = acc_d50bw4_n68bw8;
  smooth.g = gyr_d51bw2_n73bw3;
  ICM_20948_fss_t range;
  range.a = gpm4;
  range.g = dps500;
  constexpr int BOTH = ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr;
  imu.setDLPFcfg(BOTH, smooth);
  imu.setFullScale(BOTH, range);
  imu.enableDLPF(ICM_20948_Internal_Acc, true);
  imu.enableDLPF(ICM_20948_Internal_Gyr, true);
  frozenReads = 0;
  Serial.println("Compass found");
  attitude.reset();
  imuReadAt = micros();
}

void startMount() {
  if (!imuOk) { message("no compass", "check my wires", Mood::Sad); return; }
  mount.reset();
  go(Screen::LayFlat);
}

// Learns which way the star's top points, from gravity. It moves on by itself.
void updateMount(Vec3 acc, Vec3 gyro, float dt) {
  if (millis() - screenAt < 1500) return;   // time to read the words first
  if (!mount.add(acc, gyro, dt)) return;
  motor.buzz(1, 120);
  if (mount.stage() == 1) { go(Screen::StandUp); return; }
  forward = mount.forward();
  mounted = true;
  store.putBytes("top", &forward, sizeof(Vec3));
  Serial.printf("Mounting learned, top = %.2f %.2f %.2f\n", forward.x, forward.y, forward.z);
  message("all set", "ready to go", Mood::Joy);
}

void updateImu(uint32_t now) {
  if (!imuOk) {
    if (now - imuTriedAt > 2000) startImu(now);
    return;
  }
  imu.getAGMT();
  if (imu.status != ICM_20948_Stat_Ok) {
    Serial.println("Compass stopped answering");
    imuOk = false;
    imuTriedAt = now;
    return;
  }
  uint32_t us = micros();
  float dt = fminf((us - imuReadAt) * 1e-6f, 0.1f);
  imuReadAt = us;

  Vec3 acc = {imu.accX() / 1000, imu.accY() / 1000, imu.accZ() / 1000};
  Vec3 gyro = {imu.gyrX(), imu.gyrY(), imu.gyrZ()};
  // Real readings always flicker a little. The same numbers over and over, or zeros,
  // mean the chip lost power for a moment.
  static Vec3 lastAcc, lastGyro;
  bool same = length(acc - lastAcc) + length(gyro - lastGyro) == 0;
  lastAcc = acc; lastGyro = gyro;
  frozenReads = same ? frozenReads + 1 : 0;
  if (frozenReads > 60) {
    Serial.println("Compass readings are frozen, restarting it. Check its power and ground wires.");
    imuOk = false;
    imuTriedAt = now;
    return;
  }
  if (length(acc) < 0.05f) return;

  if (view.screen == Screen::LayFlat || view.screen == Screen::StandUp) updateMount(acc, gyro, dt);

  // Inside the chip, the magnetometer's Y and Z point opposite to the others.
  rawMag = {imu.magX(), -imu.magY(), -imu.magZ()};
  if (view.screen == Screen::Calibrate) { calibrator.add(rawMag); return; }

  Vec3 mag = magCal.apply(rawMag);
  fieldNow += (length(mag) - fieldNow) * 0.05f;
  attitude.update(acc, gyro, mag, dt, motor.quiet(now), magCal.field);
}

float trueHeading() { return wrap360(attitude.heading(forward) + DECLINATION_DEG); }

void startCalibration() {
  if (!imuOk) { message("no compass", "check my wires", Mood::Sad); return; }
  calibrator.reset();
  view.progress = 0;
  go(Screen::Calibrate);
}

void updateCalibration(uint32_t now) {
  view.progress = fmaxf(view.progress, calibrator.progress());
  bool timeUp = now - screenAt > 120000;
  if (!calibrator.enough() && !timeUp) return;
  MagCal result;
  float error = 1;
  if (calibrator.enough() && calibrator.solve(result, error)) {
    magCal = result;
    fieldNow = result.field;
    store.putBytes("cal", &magCal, sizeof(MagCal));
    attitude.reset();
    Serial.printf("Calibrated: offset %.1f %.1f %.1f, scale %.2f %.2f %.2f, field %.1f uT, misfit %.1f%%\n",
                  magCal.offset.x, magCal.offset.y, magCal.offset.z, magCal.scale.x, magCal.scale.y,
                  magCal.scale.z, magCal.field, error * 100);
    motor.buzz(2, 120);
    messageThenMount = !mounted;
    message("compass ready", mounted ? "ready to go" : "one more thing", Mood::Joy);
  } else {
    Serial.printf("Calibration failed, misfit %.1f%%\n", error * 100);
    message("try again", "away from metal", Mood::Sad);
  }
}

// ---------- Where am I, where is the car ----------

Here whereAmI(uint32_t now) {
  if (demo) {
    // Walks 200 m to a pretend car in one minute, then stays there.
    float left = fmaxf(0, 200.0f - (now - demoAt) / 300.0f);
    LatLon p = {car.lat - (int32_t)(left * 63.6f), car.lon - (int32_t)(left * 86.0f)};
    return {true, true, p, 2.5f};
  }
  const GpsData &d = gps.data();
  return {gps.hasFix(now), d.fixAt != 0, position.pos(), d.errorM};
}

void storeCar() { store.putBytes("car", &car, sizeof(LatLon)); }

void forgetCar() {
  store.remove("car");
  carSaved = false;
  spotFinder.stop();
}

// Handles each new GPS reading once.
void updatePosition(uint32_t now) {
  const GpsData &d = gps.data();
  if (d.fixes == fixesSeen) return;
  fixesSeen = d.fixes;
  Fix f = {d.pos, d.errorM, d.hasSpeed, d.speed, d.fixAt};
  position.add(f);
  bool sharpening = spotFinder.active();
  spotFinder.add(f);
  if (!sharpening || saveWaiting || !carSaved || demo) return;
  car = spotFinder.spot();
  if (spotFinder.active()) return;
  storeCar();
  Serial.printf("Car spot sharpened to %.6f, %.6f, best error %.1f m\n", car.lat * 1e-7, car.lon * 1e-7, spotFinder.bestErrorM());
}

void askToSave(uint32_t now) {
  if (demo) { message("demo is on", "send d to stop", Mood::Wink); return; }
  saveWaiting = true;
  saveAskedAt = now;
  if (spotFinder.active() && carSaved) storeCar();   // finish the one before
  spotFinder.start();
  go(Screen::Home);
}

void updateSave(uint32_t now, const Here &me) {
  if (!saveWaiting) return;
  uint32_t waited = now - saveAskedAt;
  float allowed = waited < SAVE_SETTLE_MS ? SAVE_GOOD_ERROR_M : (waited < SAVE_FALLBACK_AFTER_MS ? SAVE_MAX_ERROR_M : SAVE_FALLBACK_ERROR_M);
  if (!me.fix || me.errorM > allowed || !spotFinder.any()) {
    if (!spotFinder.active()) spotFinder.start();   // the GPS dropped out, begin again
    if (now - saveAskedAt < SAVE_GIVE_UP_MS || view.screen == Screen::Calibrate) return;
    saveWaiting = false;   // an older spot stays as it was
    spotFinder.stop();
    stayAwake(now);
    Serial.println("No GPS, gave up saving");
    motor.buzz(1, 400);
    message("no GPS here", carSaved ? "old spot kept" : "try outside", Mood::Sad);
    return;
  }
  car = spotFinder.spot();
  trip.tapped = true;
  if (autoSaved) { autoSaved = false; store.remove("old"); }
  saveWaiting = false;
  stayAwake(now);
  storeCar();
  carSaved = true;
  arrival.saved();   // no "you made it" until you have been away
  aimed = false;
  Serial.printf("Car saved at %.6f, %.6f, error %.1f m\n", car.lat * 1e-7, car.lon * 1e-7, me.errorM);
  motor.buzz(2, 120);
  message("car saved", "have fun", Mood::Love);
}

const char *phaseName() {
  static const char *names[] = {"not heard", "heard, riding", "heard, standing still", "gone, looking for GPS"};
  return names[(int)trip.phase];
}

// One check for the car unit is finished. Returns what the person should hear about it.
News carChecked(uint32_t seconds, uint32_t now) {
  const GpsData &d = gps.data();
  Phase before = trip.phase;
  Parked parked = trip.step(seconds, {listener.heard(), listener.rssi(), gps.hasFix(now), d.pos, d.errorM,
                             d.hasSpeed ? hypotf(d.speed.north, d.speed.east) : -1});
  if (before == Phase::Away && trip.phase == Phase::Riding) news = News::None;   // old news is about an earlier stop
  if (trip.phase != before) Serial.printf("Car unit: %s\n", phaseName());
  if (listener.heard() && !linked) {
    linked = true;
    store.putBool("unit", true);
    return News::Found;
  }
  if (parked == Parked::No) return News::None;
  if (parked == Parked::Unknown) {
    Serial.println("Parked, but no GPS");
    // Pointing at an earlier stop would send the person the wrong way.
    if (carSaved && trip.probablyMoved()) {
      oldCar = car;
      autoSaved = true;
      store.putBytes("old", &oldCar, sizeof(LatLon));
      forgetCar();
    }
    return News::NoSpot;
  }
  if (carSaved && trip.keepsOld(car)) { Serial.println("Parked, the saved spot is still right"); return News::None; }
  if (carSaved) {
    oldCar = car;
    autoSaved = true;
    store.putBytes("old", &oldCar, sizeof(LatLon));
  }
  car = trip.spot;
  carSaved = true;
  spotFinder.stop();
  storeCar();
  arrival.saved();
  aimed = false;
  closest = -1;
  Serial.printf("Parked, saved %.6f, %.6f by itself%s\n", car.lat * 1e-7, car.lon * 1e-7, parked == Parked::Roughly ? ", roughly" : "");
  return parked == Parked::Yes ? News::Saved : News::Rough;
}

void updateCarUnit(uint32_t now) {
  uint32_t seconds = clockMs() / 1000;
  if (!listening) {
    if (seconds < trip.nextAt) return;
    listener.listen(1200);
    listening = true;
  } else if (listener.done()) {
    listener.stop();
    listening = false;
    News n = carChecked(seconds, now);
    // No need to save power now, so check more often.
    uint32_t soon = seconds + (trip.phase == Phase::Away ? 15 : (trip.saving() ? 3 : 5));
    if (trip.phase != Phase::Resting && trip.nextAt > soon) trip.nextAt = soon;
    if (n == News::None) return;
    news = n;
    stayAwake(now);
    motor.buzz(1, n == News::NoSpot ? 400 : 120);
  }
}

void showNews() {
  switch (news) {
    case News::None: return;
    case News::Found: message("car unit found", "saves by itself", Mood::Joy); break;
    case News::Saved: message("car spot saved", "all by itself", Mood::Love); break;
    case News::Rough: message("car spot saved", "may be a bit off", Mood::Love); break;
    case News::NoSpot: message("no GPS here", "tap at the car", Mood::Sad); break;
  }
  if (news == News::Saved || news == News::Rough) arrival.saved();
  news = News::None;
}

void bringBackOldSpot() {
  LatLon other = car;
  spotFinder.stop();
  car = oldCar;
  oldCar = other;
  storeCar();
  if (carSaved) store.putBytes("old", &oldCar, sizeof(LatLon));
  else { store.remove("old"); autoSaved = false; }
  carSaved = true;
  arrival.reset();
  aimed = false;
  message("last spot", "is back", Mood::Happy);
}

// Walking back keeps the star on. Only a new closest distance counts, so GPS wobble
// or walking away from the car cannot keep it on forever.
void updateWalk(uint32_t now, const Here &me) {
  if (demo || !me.fix) return;
  if (closest < 0) closest = view.meters;
  if (view.meters > closest - fmaxf(WALK_STEP_M, me.errorM)) return;
  closest = view.meters;
  touchedAt = now;
}

void updateHome(uint32_t now, const Here &me) {
  view.heading = attitude.ready() ? trueHeading() : 0;
  view.gpsTalking = demo || gps.talking(now);
  view.gpsFix = me.fix;
  view.satellites = gps.data().satellites;
  view.interference = magCal.field > 0 && fabsf(fieldNow - magCal.field) > 0.25f * magCal.field;

  if (!imuOk) { view.home = Home::NoCompass; return; }
  if (saveWaiting) { view.home = Home::Saving; return; }
  if (carSaved || demo) distanceAndBearing(me.pos, car, view.meters, view.carBearing);
  // On the road the old spot no longer matters. Near it, keep pointing: some cars
  // leave the USB port on, so hearing the car unit can also mean walking back to it.
  bool nearSpot = carSaved && me.known && view.meters < TRIP_MOVE_M;
  if (!demo && trip.phase != Phase::Away && !nearSpot) {
    view.home = trip.saving() ? Home::Parking : Home::Riding;
    arrival.reset();
    return;
  }
  if (!carSaved && !demo) { view.home = Home::NoCar; return; }
  if (!me.known) { view.home = Home::WaitingForGps; return; }

  view.stale = !me.fix;
  updateWalk(now, me);

  Near before = arrival.state();
  if (me.fix && arrival.update(now, view.meters, me.errorM) && view.screen == Screen::Home) motor.buzz(3, 200);
  if (arrival.state() != before) view.since = now;  // restarts the party
  view.home = arrival.state() == Near::Arrived ? Home::Arrived : (arrival.state() == Near::Parked ? Home::Parked : Home::Guide);

  // One short buzz when the star swings onto the car's direction.
  if (view.home != Home::Guide || view.stale || view.screen != Screen::Home) return;
  float off = fabsf(wrap180(view.carBearing - view.heading));
  if (!aimed && off < AIMED_DEG) {
    aimed = true;
    if (now - aimedAt > 3000) { motor.buzz(1, 90); aimedAt = now; }
  } else if (aimed && off > 25) {
    aimed = false;
  }
  view.aimed = aimed;
}

// ---------- Power ----------
// These survive deep sleep.
RTC_DATA_ATTR int64_t sleptAtMs = 0;
RTC_DATA_ATTR int quickWakes = 0;

// Wakes for a touch, and for the next check if there is a car unit.
void sleepNow(bool watchForTwitch) {
  rtc_gpio_pullup_en((gpio_num_t)PIN_TOUCH_INT);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_TOUCH_INT);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_TOUCH_INT, 0);
  if (linked) {
    int64_t wait = trip.nextAt * 1000LL - clockMs();
    esp_sleep_enable_timer_wakeup((wait > 500 ? wait : 500) * 1000);
  }
  gpio_deep_sleep_hold_en();
  Serial.println("Asleep");
  Serial.flush();
  sleptAtMs = watchForTwitch ? clockMs() : INT64_MIN / 2;
  esp_deep_sleep_start();
}

void sleepUntilTouch() {
  // Restart the touch chip, so a stuck interrupt wire cannot wake the star again.
  gpio_hold_dis((gpio_num_t)PIN_TOUCH_RST);
  pinMode(PIN_TOUCH_INT, INPUT_PULLUP);
  pinMode(PIN_TOUCH_RST, OUTPUT);
  digitalWrite(PIN_TOUCH_RST, LOW);
  delay(10);
  digitalWrite(PIN_TOUCH_RST, HIGH);
  delay(60);
  // Wait for the finger to leave, or the star would wake right away.
  uint32_t quietSince = millis(), start = quietSince;
  while (millis() - quietSince < 500 && millis() - start < 10000) {
    if (digitalRead(PIN_TOUCH_INT) == LOW) quietSince = millis();
    delay(1);
  }
  if (digitalRead(PIN_TOUCH_INT) == LOW) Serial.println("The touch wire is stuck low");
  gpio_hold_en((gpio_num_t)PIN_TOUCH_RST);
  sleepNow(true);
}

// Waking within a second and a half is a twitch on the touch wire, so go back to sleep.
void ignoreFalseWake() {
  if (!(esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_EXT0))) return;
  int64_t slept = clockMs() - sleptAtMs;
  Serial.printf("Woken by touch after %lld ms\n", slept);
  if (slept > 1500 || quickWakes >= 5) return;
  quickWakes++;
  rtc_gpio_deinit((gpio_num_t)PIN_TOUCH_INT);
  sleepUntilTouch();
}

void turnOff() {
  Serial.println("Turning off. Touch the screen to wake.");
  message("good night", "touch to wake", Mood::Sleepy);
  while (millis() - view.since < 2400) {
    view.now = millis();
    drawScreen(canvas, view);
    display.show(canvas);
  }
  if (spotFinder.active() && carSaved && !demo) storeCar();
  listener.end();
  if (trip.gpsOn && linked) gps.leaveOn(); else gps.sleep();
  if (imuOk) imu.sleep(true);
  digitalWrite(PIN_MOTOR, LOW);
  display.light(0);
  display.sleep();
  // Keep the backlight and motor off during sleep.
  analogWrite(PIN_LCD_BL, 0);
  ledcDetach(PIN_LCD_BL);
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, LOW);
  gpio_hold_en((gpio_num_t)PIN_LCD_BL);
  gpio_hold_en((gpio_num_t)PIN_MOTOR);
  gpio_deep_sleep_hold_en();
  detachInterrupt(PIN_TOUCH_INT);
  quickWakes = 0;
  sleepUntilTouch();
}

void releaseSleepPins() {
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_LCD_BL);
  gpio_hold_dis((gpio_num_t)PIN_MOTOR);
  gpio_hold_dis((gpio_num_t)PIN_TOUCH_RST);
  gpio_hold_dis((gpio_num_t)PIN_GPS_TX);
  rtc_gpio_deinit((gpio_num_t)PIN_TOUCH_INT);
}

// ---------- Quick check while asleep ----------
volatile bool poked = false;
void ARDUINO_ISR_ATTR onPoke() { poked = true; }

// The timer woke the star. Listen for the car unit with the screen off, then sleep again.
// Returns only if somebody touches the screen meanwhile.
void quickCheck() {
  setCpuFrequencyMhz(80);
  rtc_gpio_deinit((gpio_num_t)PIN_TOUCH_INT);
  pinMode(PIN_TOUCH_INT, INPUT_PULLUP);
  attachInterrupt(PIN_TOUCH_INT, onPoke, FALLING);
  bool gpsWasOn = trip.gpsOn;
  if (gpsWasOn) gps.begin();
  listener.listen(trip.phase == Phase::Away ? 500 : 1200);

  uint32_t start = millis(), now = start;
  while (now - start < 2500 && !poked) {
    gps.update(now);
    if (listener.done() && (!gpsWasOn || gps.hasFix(now))) break;
    delay(2);
    now = millis();
  }
  if (!poked && digitalRead(PIN_TOUCH_INT) == HIGH) {
    listener.stop();
    News n = carChecked(clockMs() / 1000, now);
    if (n != News::None) {
      news = n;
      motor.begin();
      gpio_hold_dis((gpio_num_t)PIN_MOTOR);
      digitalWrite(PIN_MOTOR, HIGH);
      delay(n == News::NoSpot ? 400 : 120);
      digitalWrite(PIN_MOTOR, LOW);
      gpio_hold_en((gpio_num_t)PIN_MOTOR);
    }
    if (trip.gpsOn) {
      if (!gpsWasOn) gps.begin();
      gps.leaveOn();
    } else if (gpsWasOn) {
      gps.sleep();
    }
    listener.end();
    if (!poked) { detachInterrupt(PIN_TOUCH_INT); sleepNow(false); }
  }
  setCpuFrequencyMhz(240);
}

// ---------- Touch ----------
bool hit(int y) { return abs(touch.y - y) <= MENU_H / 2 + 3; }

void onTap(uint32_t now) {
  switch (view.screen) {
    case Screen::Home:
      if (saveWaiting) { saveWaiting = false; message("okay", "old spot kept", Mood::Wink); }
      else if (carSaved || autoSaved) go(Screen::ConfirmSave);
      else askToSave(now);
      break;
    case Screen::ConfirmSave:
      if (autoSaved) {
        if (hit(MENU_Y[0])) askToSave(now);
        else if (hit(MENU_Y[1])) bringBackOldSpot();
        else if (hit(MENU_Y[2])) go(Screen::Home);
      }
      else if (hit(CONFIRM_SAVE_Y)) askToSave(now);
      else if (hit(CONFIRM_KEEP_Y)) go(Screen::Home);
      break;
    case Screen::Hello:
    case Screen::Message: screenAt = now - 60000; break;  // skip ahead
    case Screen::Menu:
      if (hit(SETUP_Y)) go(Screen::Intro);
      else if (hit(OFF_Y)) turnOff();
      else go(Screen::Home);
      break;
    case Screen::Intro: startCalibration(); break;
    case Screen::Calibrate: break;  // fingers slip while turning it, so ignore taps
    case Screen::LayFlat:
    case Screen::StandUp: break;    // these go on by themselves
  }
}

void updateTimeouts(uint32_t now) {
  uint32_t open = now - screenAt;
  switch (view.screen) {
    case Screen::Hello:
      if (open < 2600) break;
      if (magCal.field == 0) go(Screen::Intro);
      else if (!mounted && imuOk) startMount();
      else go(Screen::Home);
      break;
    case Screen::Message:
      if (open < 2800) break;
      if (messageThenMount) { messageThenMount = false; startMount(); }
      else go(Screen::Home);
      break;
    case Screen::Home: if (!saveWaiting && !demo) showNews(); break;
    case Screen::ConfirmSave: if (open > 8000) go(Screen::Home); break;
    case Screen::Menu: if (open > 15000) go(Screen::Home); break;
    case Screen::Calibrate: updateCalibration(now); break;
    case Screen::LayFlat:
    case Screen::StandUp: if (open > 90000) go(Screen::Home); break;   // asks again next time
    default: break;
  }
}

// ---------- Serial Monitor ----------
void report(const Here &me) {
  Serial.printf("heading %3.0f | field %4.1f/%4.1f uT | raw %6.1f %6.1f %6.1f | GPS %s at %lu, fix %d, sats %d, err %.1f m",
                view.heading, fieldNow, magCal.field, rawMag.x, rawMag.y, rawMag.z,
                view.gpsTalking ? "talking" : "silent", (unsigned long)gps.baud(), me.fix,
                gps.data().satellites, me.errorM);
  if (view.home == Home::Guide || view.home == Home::Arrived)
    Serial.printf(" | car %.0f m at %.0f", view.meters, view.carBearing);
  if (linked) Serial.printf(" | car unit %s %d dBm", phaseName(), listener.rssi());
  Serial.printf(" | battery %.2f V | %d frames/s\n", view.batteryV, frames);
  frames = 0;
}

void onSerial(uint32_t now) {
  static LatLon realCar;
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'h':
        Serial.println("d demo walk on/off, c compass setup, n learn the star's top again, s save car, f forget car, b buzz, u forget car unit, o turn off");
        break;
      case 'd':
        demo = !demo;
        spotFinder.stop();
        if (demo) { realCar = car; car = {422808000, -837430000}; demoAt = now; saveWaiting = false; }
        else car = realCar;
        arrival.reset();
        aimed = false;
        go(Screen::Home);
        Serial.println(demo ? "Demo on: pretend car to the northeast" : "Demo off");
        break;
      case 'c': startCalibration(); break;
      case 'n': startMount(); break;
      case 's': askToSave(now); break;
      case 'f':
        if (demo) break;
        forgetCar(); store.remove("old"); autoSaved = false; go(Screen::Home);
        Serial.println("Car forgotten");
        break;
      case 'u': store.remove("unit"); linked = false; trip = Trip(); Serial.println("Car unit forgotten"); break;
      case 'b': motor.buzz(2, 120); break;
      case 'o': turnOff(); break;
    }
    stayAwake(now);
  }
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  loadSettings();
  ignoreFalseWake();
  if (esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_TIMER)) quickCheck();
  motor.begin();
  releaseSleepPins();
  motor.begin();
  Serial.println("\nCarina Star. Send h for test commands.");

  display.begin();
  view.feet = USE_FEET;
  go(Screen::Hello);
  view.now = millis();
  drawScreen(canvas, view);
  display.show(canvas);
  display.light(BACKLIGHT);

  touch.begin();
  Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL, 100000);
  Wire.setTimeOut(20);
  startImu(millis());
  if (!imuOk) Serial.println("Compass not found, will keep trying");
  gps.begin();
  if (linked) trip.nextAt = 0;   // see right away whether the car is on
  touchedAt = millis();
}

void loop() {
  uint32_t now = millis();
  gps.update(now);
  updatePosition(now);
  updateImu(now);
  onSerial(now);

  Touch t = touch.poll(now);
  if (t != Touch::None || touch.touching()) stayAwake(now);
  if (t == Touch::Tap) onTap(now);
  if (t == Touch::Hold && view.screen != Screen::Calibrate) go(Screen::Menu);

  now = millis();
  updateTimeouts(now);
  Here me = whereAmI(now);
  updateSave(now, me);
  updateHome(now, me);
  updateCarUnit(now);
  view.canUndo = autoSaved;
  motor.update(now);

  if (batteryAt == 0 || now - batteryAt > 5000) {
    batteryAt = now;
    float volts = readBatteryVolts();
    // Smoothed, so the percentage does not jump around.
    view.batteryV = view.batteryV == 0 ? volts : view.batteryV + (volts - view.batteryV) * 0.3f;
  }
  if (now - reportAt > 1000) { reportAt = now; report(me); }

  // The compass is read three times per picture: more readings, less noise.
  updateImu(millis());
  view.now = millis();
  drawScreen(canvas, view);
  updateImu(millis());
  display.show(canvas);
  frames++;

  bool busy = view.screen == Screen::Calibrate || saveWaiting || demo;
  if (!busy && millis() - touchedAt > AUTO_OFF_MS) turnOff();
}
