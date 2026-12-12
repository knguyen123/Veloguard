// =============================================================================
// power_internal.h - shared between the power module's own files only
//                    (power.cpp, power_battery.cpp, power_sleep.cpp)
//
// Purpose : the state and functions the power task's files share.
// Owns    : nothing (declarations).
// Depends : app_state.h.
// Failure : see the .cpp files.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "app_state.h"

namespace power {

enum Phase : uint8_t { PH_RUN = 0, PH_WAIT_ACKS, PH_SHOW, PH_WAIT_RELEASE, PH_SLEEP };

struct Gauge {
  bool configured;
  uint32_t last_try_ms, last_read_ms, last_ok_ms, settle_until_ms;
  uint8_t fails, below_count;
  uint16_t mv;
  uint8_t soc;
};

// Written only by the power task.
extern Gauge g_gauge;    // power_battery.cpp
extern Phase g_phase;    // power.cpp
extern bool g_charging;  // power.cpp: VBUS_DET low, debounced
extern bool g_lowbatt;   // set in power_battery.cpp: below LOW_BATT_PCT (drives the LED pattern)
extern bool g_link_up;   // power.cpp: Bluetooth connected to the helmet (LEDs, inactivity)

// power.cpp
void begin_shutdown(app_state::ShutdownReason r, uint32_t now);

// power_battery.cpp
void gauge_service(uint32_t now);                         // read, alert, cutoff
bool permission_service(uint32_t now);                    // publish; true if the reading is fresh
void low_battery_service(uint32_t now, bool reading_ok);  // LED warning below 15 %

namespace sleep {
// Hold RADAR_EN / LED_EN low, LEDs off, gauge ready for sleep, arm the wake sources for this
// reason, record the reason in RTC memory, deep sleep. Does not return.
void enter(app_state::ShutdownReason reason);
}  // namespace sleep

}  // namespace power
