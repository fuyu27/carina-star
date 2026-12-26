// Carina Star, car unit: tells the star "the car is on".
//
// Board: Nologo ESP32C3 Super Mini. No wiring, just USB-C power in the car.
//
// It repeats a short Bluetooth message five times a second. When the car (and its
// USB port) switches off, the message stops and the star saves the parking spot.
// Nobody connects to it, and it sends nothing except the few bytes below.
//
// The blue light blinks every 3 seconds while it is working.

#include <BLE.h>

// These must match beacon.h in the star's sketch.
constexpr uint16_t COMPANY = 0xFFFF;                          // the number set aside for homemade things
constexpr uint8_t MESSAGE[] = {'C', 'S', 'T', 'A', 'R', 1};   // the 1 is this car's number

constexpr int LED = 8;  // lights up when LOW

bool startBeacon() {
  if (!BLE.begin("")) return false;
  BLEAdvertisementData data;
  data.setFlags(BLEAdvFlag::BrEdrNotSupported);
  data.setManufacturerData(COMPANY, MESSAGE, sizeof(MESSAGE));
  BLEAdvertising beacon = BLE.getAdvertising();
  beacon.setType(BLEAdvType::NonConnectable);
  beacon.setScanResponse(false);
  beacon.setInterval(180, 220);  // milliseconds
  beacon.setAdvertisementData(data);
  return (bool)beacon.start();
}

void setup() {
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);
  Serial.begin(115200);
  delay(300);
  if (!startBeacon()) {
    Serial.println("Bluetooth did not start, trying again");
    delay(2000);
    ESP.restart();
  }
}

void loop() {
  if (!BLE.getAdvertising().isAdvertising()) ESP.restart();
  Serial.printf("Carina Star car unit is on, %lu s\n", millis() / 1000);
  digitalWrite(LED, LOW);
  delay(30);
  digitalWrite(LED, HIGH);
  delay(2970);
}
