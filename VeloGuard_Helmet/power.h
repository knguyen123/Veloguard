// =============================================================================
// power.h - power task: gauge, driver permission, cutoff, charging, button,
//           status LEDs, sleep and wake
//
// Purpose : decide whether the drivers may be on, and run the battery, button,
//           LED and sleep policy.
// Owns    : the MAX17048 (max17048.*), the driver permission, the status LEDs
//           (status_leds.*), the battery button, deep sleep and wake
//           (power_sleep.cpp).
// Depends : config.h, pins.h, log.h, health.h, app_state.h, i2c_bus.h
//           (no other task module's header).
// Failure : no fresh, healthy gauge reading => no driver permission (EN low).
//           If this task dies, its permission goes stale within 1 s and the
//           haptics task drops EN by itself.
//
// Task    : "power", core 1, priority 4, every 100 ms, hardware task watchdog.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace power {

// Call in setup() right after i2c_bus::begin(), before any other module starts.
// After a deep-sleep wake it decides whether to run or go straight back to
// sleep (cutoff not recovered, still charging, off-mode re-arm). Returns only
// if the helmet should run.
void boot_gate();

bool begin();  // LEDs, gauge state, power task; false if the task could not start

}  // namespace power
