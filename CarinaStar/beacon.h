// Listens for the car unit over Bluetooth. It only listens, nothing connects.
#pragma once
#include <BLE.h>
#include <atomic>

class CarListener {
 public:
  bool begin() {
    if (ready_) return true;
    if (!BLE.begin("")) { Serial.println("Bluetooth did not start"); return false; }
    BLEScan scan = BLE.getScan();
    scan.setActiveScan(false);
    scan.setFilterDuplicates(false);
    scan.setInterval(100);  // milliseconds, listening the whole time
    scan.setWindow(100);
    scan.onResult(onResult);
    return ready_ = true;
  }

  // Listens in the background for up to this long.
  void listen(uint32_t ms) {
    heard_ = false;
    if (begin() && !BLE.getScan().start(ms)) Serial.println("Bluetooth is busy");
  }

  bool done() const { return heard_ || !ready_ || !BLE.getScan().isScanning(); }
  bool heard() const { return heard_; }
  int rssi() const { return rssi_; }
  void stop() { if (ready_ && BLE.getScan().isScanning()) BLE.getScan().stop(); }
  void end() { if (ready_) { stop(); BLE.end(); ready_ = false; } }

 private:
  // Must match the car unit: company number FFFF, then CSTAR and the car's number.
  static constexpr uint8_t MESSAGE[] = {0xFF, 0xFF, 'C', 'S', 'T', 'A', 'R', 1};
  static inline std::atomic<bool> heard_{false};
  static inline std::atomic<int> rssi_{-127};
  bool ready_ = false;

  static void onResult(const BLEAdvertisedDevice &d) {
    size_t n = 0;
    const uint8_t *data = d.getManufacturerData(&n);
    if (!data || n != sizeof(MESSAGE) || memcmp(data, MESSAGE, n) != 0) return;
    rssi_ = d.getRSSI();
    heard_ = true;
  }
};
