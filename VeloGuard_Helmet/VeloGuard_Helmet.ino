// =============================================================================
// VeloGuard_Helmet.ino - helmet unit of the VeloGuard rear bicycle radar
//
// Purpose : start-up order and the supervisor loop. All real work is in the
//           module tabs.
// Owns    : nothing after setup().
// Depends : every module's public header (only to call begin()).
// Failure : a module that cannot start reports it in the health table; setup()
//           carries on so the others still run.
//
// Toolchain: Arduino IDE 2.x, board "Arduino Nano ESP32", Tools > Pin
// Numbering > "By GPIO number (legacy)". Builds on the esp32 board package
// 3.3.x (as specified) and on 2.0.x. Wi-Fi is never started.
//
// Tasks after setup():
//   haptics   core 1, priority 5, queue wait <= 20 ms, hardware watchdog
//   power     core 1, priority 4, every 100 ms,     hardware watchdog
//   link      core 0, priority 3, every 20 ms,      supervisor heartbeat
//   loop()    core 1, priority 1, every 250 ms:     supervisor + console
//
// PRIORITY 1: a DRV2605L EN pin may be high only while the fuel gauge reports
// a fresh, healthy cell voltage. So the very first thing setup() does is drive
// both EN pins low, before logging, before anything that could fail.
// =============================================================================
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "i2c_bus.h"
#include "supervisor.h"
#include "console.h"
#include "power.h"
#include "haptics.h"
#include "link.h"

static const char *TAG = "main";

// Pins that need a defined level before any module runs. The owning modules
// reconfigure their own pins later; this only guarantees nothing floats and
// no LED is lit by accident.
static void configure_static_pins() {
  const uint8_t leds[] = {pins::BATT_LED_1, pins::BATT_LED_2, pins::STATUS_LED};
  for (uint8_t pin : leds) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);  // active high: off
  }
  pins::release_wake_pins();                 // may still be in their sleep (RTC) function
  pinMode(pins::BATT_BUTTON, INPUT_PULLUP);  // no external pull-up on the board
  pinMode(pins::VBUS_DET, INPUT);            // external 100 kOhm pull-up
  pinMode(pins::GAUGE_INT, INPUT);           // external 10 kOhm pull-up
  for (uint8_t pin : pins::SPARE_PINS) {
    pinMode(pin, INPUT_PULLDOWN);  // never floating; GPIO 48 low keeps the Nano LED off
  }
}

// With both EN pins low, only the gauge (0x36, right bus) must answer.
// DRV2605L datasheet section 8.4.1.3: with EN low a driver "can still
// acknowledge", so 0x5A may or may not show up. Neither case is a fault.
static void boot_scan() {
  uint8_t found[8];
  const size_t n = i2c_bus::log_scan(i2c_bus::BUS_RIGHT, found, sizeof(found));
  bool gauge_seen = false;
  for (size_t i = 0; i < n && i < sizeof(found); i++) {
    gauge_seen = gauge_seen || (found[i] == pins::ADDR_MAX17048);
  }
  if (!gauge_seen) {
    LOGW(TAG, "gauge 0x36 not found on i2cR: is a cell connected? Drivers will stay off.");
  }
  i2c_bus::log_scan(i2c_bus::BUS_LEFT, nullptr, 0);
}

void setup() {
  // 1. Driver protection first. Nothing above this line, nothing that can fail.
  //    Also releases the deep-sleep hold on the EN pins after a wake.
  pins::en_pins_drive_low();
  configure_static_pins();

  // 2. Infrastructure every module needs: logging, health table, shared state.
  const bool log_ok = vglog::begin();
  health::begin();
  const bool state_ok = app_state::begin();
  LOGI(TAG, "VeloGuard helmet %s (built %s %s, ESP-IDF %s)", cfg::FW_VERSION, __DATE__, __TIME__, esp_get_idf_version());
  LOGI(TAG, "EN pins driven low: right GPIO %u reads %d, left GPIO %u reads %d", pins::RIGHT_MOTOR_EN,
       digitalRead(pins::RIGHT_MOTOR_EN), pins::LEFT_MOTOR_EN, digitalRead(pins::LEFT_MOTOR_EN));
  if (!log_ok || !state_ok) {
    health::error(health::MOD_SUPERVISOR, "out of memory creating queues (log %d, state %d)", log_ok, state_ok);
  }

  // 3. Why did we boot? Also latches the drivers off after repeated watchdog
  //    resets, so it runs before any module that could raise EN.
  supervisor::begin();

  // 4. Buses. Then, after a deep-sleep wake, decide whether to run at all
  //    (cutoff not recovered or still charging: straight back to sleep).
  i2c_bus::begin();
  power::boot_gate();
  boot_scan();

  // 5. Modules. power first: it owns the driver permission that haptics obeys.
  power::begin();
  haptics::begin();
  vglink::begin();
  console::begin();

  health::log_table();
  LOGI(TAG, "setup done in %lu ms", (unsigned long)millis());
}

void loop() {
  supervisor::loop_once();  // blocks (yielding) for one supervisor period
}
