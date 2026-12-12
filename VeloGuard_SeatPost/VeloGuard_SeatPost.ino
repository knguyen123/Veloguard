// =============================================================================
// VeloGuard_SeatPost.ino - seat-post unit of the VeloGuard rear bicycle radar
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
// 3.3.x and on 2.0.x. Wi-Fi is never started.
//
// What it does: runs the K-MD7 radar, sends 'B' / 'L' / 'R' alerts and a
// heartbeat to the helmet (Bluetooth and wire), drives the rear lights from
// the handlebar (tail, brake, turn signals, hazards), flashes hazards after a
// crash, and shares the helmet's battery, charging, button, status-LED and
// sleep design.
//
// Tasks after setup():
//   radar     core 1, priority 5, every 10 ms,  hardware watchdog
//   power     core 1, priority 4, every 100 ms, hardware watchdog
//   lights    core 1, priority 3, every 10 ms,  hardware watchdog (+ handlebar)
//   link      core 0, priority 3, every 20 ms,  supervisor heartbeat
//   ble       core 0, priority 2, 50 ms / blocking connects, heartbeat (30 s)
//   loop()    core 1, priority 1, every 250 ms: supervisor + console
//
// LOAD RULE: the radar switch (RADAR_EN) and the LED driver (LED_EN) may be on
// only while the fuel gauge reports a fresh cell voltage above the cutoff. So
// the first thing setup() does is drive both low, before anything can fail.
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
#include "radar.h"
#include "lights.h"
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
  // Handlebar lines (read by the lights task): pull-ups on the board, so a
  // plain input is defined whether or not the handlebar cable is plugged in.
  for (uint8_t pin : pins::HANDLEBAR_PINS) {
    pinMode(pin, INPUT);
  }
  for (uint8_t pin : pins::SPARE_PINS) {
    pinMode(pin, INPUT_PULLDOWN);  // never floating; GPIO 48 low keeps the Nano LED off
  }
}

// With LED_EN low only the gauge (0x36) must answer. The LP5569 (0x42) shows
// up only once the lights task has raised LED_EN ("scan" in the console).
static void boot_scan() {
  uint8_t found[8];
  const size_t n = i2c_bus::log_scan(i2c_bus::BUS_MAIN, found, sizeof(found));
  bool gauge_seen = false;
  for (size_t i = 0; i < n && i < sizeof(found); i++) {
    gauge_seen = gauge_seen || (found[i] == pins::ADDR_MAX17048);
  }
  if (!gauge_seen) {
    LOGW(TAG, "gauge 0x36 not found: is a cell connected? Radar and lights will stay off.");
  }
}

void setup() {
  // 1. Loads off first. Nothing above this line, nothing that can fail. Also
  //    releases the deep-sleep hold on the enable pins after a wake.
  pins::loads_drive_low();
  configure_static_pins();

  // 2. Infrastructure every module needs: logging, health table, shared state.
  const bool log_ok = vglog::begin();
  health::begin();
  const bool state_ok = app_state::begin();
  LOGI(TAG, "VeloGuard seat post %s (built %s %s, ESP-IDF %s)", cfg::FW_VERSION, __DATE__, __TIME__,
       esp_get_idf_version());
  LOGI(TAG, "RADAR_EN GPIO %u reads %d, LED_EN GPIO %u reads %d (both should be 0)", pins::RADAR_EN,
       digitalRead(pins::RADAR_EN), pins::LED_EN, digitalRead(pins::LED_EN));
  if (!log_ok || !state_ok) {
    health::error(health::MOD_SUPERVISOR, "out of memory creating queues (log %d, state %d)", log_ok, state_ok);
  }

  // 3. Why did we boot? Latches hazards after a watchdog reset or crash, so
  //    the lights task sees it from its first pass.
  supervisor::begin();

  // 4. Bus. Then, after a deep-sleep wake, decide whether to run at all
  //    (cutoff not recovered or still charging: straight back to sleep).
  i2c_bus::begin();
  power::boot_gate();
  boot_scan();

  // 5. Modules. power first: it owns the load permission the others obey.
  power::begin();
  radar::begin();
  lights::begin();
  vglink::begin();
  console::begin();

  health::log_table();
  LOGI(TAG, "setup done in %lu ms", (unsigned long)millis());
}

void loop() {
  supervisor::loop_once();  // blocks (yielding) for one supervisor period
}
