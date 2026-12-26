// Carina Star: a compass that points back to your car.
//
// Board: ESP32S3 Dev Module, PSRAM: Disabled (OPI PSRAM would take the motor pin).
// Library: "SparkFun 9DoF IMU Breakout - ICM 20948 - Arduino Library".
//
// Tap   = save the car's spot
// Hold  = menu (compass setup, set north, turn off)
//
// Serial Monitor at 115200. Send h for a list of test commands.

#include <Preferences.h>
#include <ICM_20948.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "config.h"
#include "geo.h"
#include "compass.h"
#include "gps.h"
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
bool northSet = false;
Attitude attitude;
MagCalibrator calibrator;
float fieldNow = 0;            // smoothed field strength, spots nearby metal

// ---------- Car ----------
bool carSaved = false;
LatLon car;
bool saveWaiting = false;
uint32_t saveAskedAt = 0;
bool arrived = false, aimed = false;
uint32_t aimedAt = 0;

// ---------- Demo (serial command d) ----------
bool demo = false;
uint32_t demoAt = 0;

// ---------- Screen state ----------
View view;
uint32_t screenAt = 0, touchedAt = 0, batteryAt = 0, reportAt = 0;
int frames = 0;
bool messageThenNorth = false;

void go(Screen s) { view.screen = s; screenAt = view.since = millis(); }

void message(const char *top, const char *bottom, Mood mood) {
  view.top = top; view.bottom = bottom; view.mood = mood;
  go(Screen::Message);
}

// ---------- Memory that survives power off ----------
void loadSettings() {
  store.begin("carina", false);
  if (store.getBytesLength("cal") == sizeof(MagCal)) store.getBytes("cal", &magCal, sizeof(MagCal));
  if (store.getBytesLength("fwd") == sizeof(Vec3)) {
    store.getBytes("fwd", &forward, sizeof(Vec3));
    northSet = true;
  }
  if (store.getBytesLength("car") == sizeof(LatLon)) {
    store.getBytes("car", &car, sizeof(LatLon));
    carSaved = true;
  }
}

// ---------- Compass ----------
void startImu(uint32_t now) {
  imuTriedAt = now;
  imu.begin(Wire, 1);
  imuOk = imu.status == ICM_20948_Stat_Ok;
  if (!imuOk) return;
  Serial.println("Compass found");
  attitude.reset();
  imuReadAt = micros();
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
  // Inside the chip, the magnetometer's Y and Z point opposite to the others.
  rawMag = {imu.magX(), -imu.magY(), -imu.magZ()};
  if (view.screen == Screen::Calibrate) { calibrator.add(rawMag); return; }

  Vec3 mag = magCal.apply(rawMag);
  fieldNow += (length(mag) - fieldNow) * 0.05f;
  attitude.update(acc, gyro, mag, dt, motor.quiet(now));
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
    messageThenNorth = true;
    message("compass ready", "next: set north", Mood::Joy);
  } else {
    Serial.printf("Calibration failed, misfit %.1f%%\n", error * 100);
    message("try again", "away from metal", Mood::Sad);
  }
}

void setNorth() {
  if (!imuOk || !attitude.ready()) { message("no compass", "check my wires", Mood::Sad); return; }
  if (magCal.field == 0) { go(Screen::Intro); return; }
  forward = attitude.north();
  northSet = true;
  store.putBytes("fwd", &forward, sizeof(Vec3));
  Serial.printf("North set, forward = %.2f %.2f %.2f\n", forward.x, forward.y, forward.z);
  motor.buzz(2, 120);
  message("north is set", "ready to go", Mood::Joy);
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
  return {gps.hasFix(now), d.fixAt != 0, d.pos, d.errorM};
}

void askToSave(uint32_t now) {
  if (demo) { message("demo is on", "send d to stop", Mood::Wink); return; }
  saveWaiting = true;
  saveAskedAt = now;
  go(Screen::Home);
}

void updateSave(uint32_t now, const Here &me) {
  if (!saveWaiting || !me.fix) return;
  bool goodFix = me.errorM <= SAVE_MAX_ERROR_M;
  bool goodEnough = now - saveAskedAt > SAVE_FALLBACK_AFTER_MS && me.errorM <= SAVE_FALLBACK_ERROR_M;
  if (!goodFix && !goodEnough) return;
  car = me.pos;
  saveWaiting = false;
  store.putBytes("car", &car, sizeof(LatLon));
  carSaved = true;
  arrived = true;   // you are standing at it, so no arrival buzz
  aimed = false;
  Serial.printf("Car saved at %.6f, %.6f, error %.1f m\n", car.lat * 1e-7, car.lon * 1e-7, me.errorM);
  motor.buzz(2, 120);
  message("car saved", "have fun", Mood::Love);
}

void updateHome(uint32_t now, const Here &me) {
  view.heading = attitude.ready() ? trueHeading() : 0;
  view.gpsTalking = demo || gps.talking(now);
  view.gpsFix = me.fix;
  view.satellites = gps.data().satellites;
  view.interference = magCal.field > 0 && fabsf(fieldNow - magCal.field) > 0.25f * magCal.field;

  if (!imuOk) { view.home = Home::NoCompass; return; }
  if (saveWaiting) { view.home = Home::Saving; return; }
  if (!carSaved && !demo) { view.home = Home::NoCar; return; }
  if (!me.known) { view.home = Home::WaitingForGps; return; }

  distanceAndBearing(me.pos, car, view.meters, view.carBearing);
  view.stale = !me.fix;

  // Leaving needs a few more meters than arriving, so GPS wobble cannot flip it.
  bool here = me.fix && view.meters < (arrived ? ARRIVE_RADIUS_M + 7 : ARRIVE_RADIUS_M);
  if (me.fix && here != arrived) {
    arrived = here;
    view.since = now;  // restarts the party
    if (arrived && view.screen == Screen::Home) motor.buzz(3, 200);
  }
  view.home = arrived ? Home::Arrived : Home::Guide;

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
void turnOff() {
  Serial.println("Turning off. Touch the screen to wake.");
  message("good night", "touch to wake", Mood::Sleepy);
  while (millis() - view.since < 2400) {
    view.now = millis();
    drawScreen(canvas, view);
    display.show(canvas);
  }
  gps.sleep();
  if (imuOk) imu.sleep(true);
  digitalWrite(PIN_MOTOR, LOW);
  display.light(0);
  display.sleep();
  // Wait for the finger to leave, or the star would wake right away.
  uint32_t quietSince = millis(), start = quietSince;
  while (millis() - quietSince < 500 && millis() - start < 10000) {
    if (digitalRead(PIN_TOUCH_INT) == LOW) quietSince = millis();
    delay(1);
  }
  // Keep the backlight and motor off, and the touch chip powered up, during sleep.
  analogWrite(PIN_LCD_BL, 0);
  ledcDetach(PIN_LCD_BL);
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, LOW);
  gpio_hold_en((gpio_num_t)PIN_LCD_BL);
  gpio_hold_en((gpio_num_t)PIN_MOTOR);
  gpio_hold_en((gpio_num_t)PIN_TOUCH_RST);
  gpio_deep_sleep_hold_en();
  detachInterrupt(PIN_TOUCH_INT);
  rtc_gpio_pullup_en((gpio_num_t)PIN_TOUCH_INT);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_TOUCH_INT);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_TOUCH_INT, 0);
  Serial.flush();
  esp_deep_sleep_start();
}

void releaseSleepPins() {
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_LCD_BL);
  gpio_hold_dis((gpio_num_t)PIN_MOTOR);
  gpio_hold_dis((gpio_num_t)PIN_TOUCH_RST);
  rtc_gpio_deinit((gpio_num_t)PIN_TOUCH_INT);
}

// ---------- Touch ----------
bool hit(int y) { return abs(touch.y - y) <= MENU_H / 2 + 3; }

void onTap(uint32_t now) {
  switch (view.screen) {
    case Screen::Home:
      if (saveWaiting) { saveWaiting = false; message("okay", "old spot kept", Mood::Wink); }
      else if (carSaved) go(Screen::ConfirmSave);
      else askToSave(now);
      break;
    case Screen::ConfirmSave:
      if (hit(CONFIRM_SAVE_Y)) askToSave(now);
      else if (hit(CONFIRM_KEEP_Y)) go(Screen::Home);
      break;
    case Screen::Hello:
    case Screen::Message: screenAt = now - 60000; break;  // skip ahead
    case Screen::Menu:
      if (hit(MENU_Y[0])) go(Screen::Intro);
      else if (hit(MENU_Y[1])) go(magCal.field > 0 ? Screen::North : Screen::Intro);
      else if (hit(MENU_Y[2])) turnOff();
      else go(Screen::Home);
      break;
    case Screen::Intro: startCalibration(); break;
    case Screen::Calibrate: break;  // fingers slip while turning it, so ignore taps
    case Screen::North: setNorth(); break;
  }
}

void updateTimeouts(uint32_t now) {
  uint32_t open = now - screenAt;
  switch (view.screen) {
    case Screen::Hello:
      if (open > 2600) go(magCal.field == 0 ? Screen::Intro : Screen::Home);
      break;
    case Screen::Message:
      if (open < 2800) break;
      if (messageThenNorth) { messageThenNorth = false; go(Screen::North); }
      else go(Screen::Home);
      break;
    case Screen::ConfirmSave: if (open > 8000) go(Screen::Home); break;
    case Screen::Menu: if (open > 15000) go(Screen::Home); break;
    case Screen::Calibrate: updateCalibration(now); break;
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
  Serial.printf(" | battery %.2f V | %d frames/s\n", view.batteryV, frames);
  frames = 0;
}

void onSerial(uint32_t now) {
  static LatLon realCar;
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'h':
        Serial.println("d demo walk on/off, c compass setup, n set north, s save car, f forget car, b buzz, o turn off");
        break;
      case 'd':
        demo = !demo;
        if (demo) { realCar = car; car = {422808000, -837430000}; demoAt = now; saveWaiting = false; }
        else car = realCar;
        arrived = aimed = false;
        go(Screen::Home);
        Serial.println(demo ? "Demo on: pretend car to the northeast" : "Demo off");
        break;
      case 'c': startCalibration(); break;
      case 'n': go(Screen::North); break;
      case 's': askToSave(now); break;
      case 'f':
        if (demo) break;
        store.remove("car"); carSaved = false; go(Screen::Home);
        Serial.println("Car forgotten");
        break;
      case 'b': motor.buzz(2, 120); break;
      case 'o': turnOff(); break;
    }
    touchedAt = now;
  }
}

// ---------- Arduino ----------
void setup() {
  motor.begin();
  releaseSleepPins();
  motor.begin();
  Serial.begin(115200);
  Serial.println("\nCarina Star. Send h for test commands.");
  loadSettings();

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
  touchedAt = millis();
}

void loop() {
  uint32_t now = millis();
  gps.update(now);
  updateImu(now);
  onSerial(now);

  Touch t = touch.poll(now);
  if (t != Touch::None || touch.touching()) touchedAt = now;
  if (t == Touch::Tap) onTap(now);
  if (t == Touch::Hold && view.screen != Screen::Calibrate) go(Screen::Menu);

  now = millis();
  updateTimeouts(now);
  Here me = whereAmI(now);
  updateSave(now, me);
  updateHome(now, me);
  motor.update(now);

  if (batteryAt == 0 || now - batteryAt > 5000) { batteryAt = now; view.batteryV = readBatteryVolts(); }
  if (now - reportAt > 1000) { reportAt = now; report(me); }

  view.now = millis();
  drawScreen(canvas, view);
  display.show(canvas);
  frames++;

  bool busy = view.screen == Screen::Calibrate || saveWaiting || demo;
  if (!busy && millis() - touchedAt > AUTO_OFF_MS) turnOff();
}
