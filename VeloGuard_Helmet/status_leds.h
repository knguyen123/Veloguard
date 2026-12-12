// =============================================================================
// status_leds.h - the two green battery LEDs and the red status LED
//
// Purpose : turn the system state into the light patterns in the design brief
//           (green = fine, red = needs attention, nothing lit = off/asleep).
// Owns    : GPIO 21 (BATT_LED_1), 38 (BATT_LED_2), 47 (STATUS_LED).
// Depends : config.h, pins.h, app_state.h (for the LinkState type only).
// Failure : none; it only drives three outputs. Used only by the power task,
//           which calls update() every 100 ms, so patterns have 100 ms steps.
//
// What is shown, highest priority first:
//   1. one-shot shows: power-on sequence + level, battery level (button), cutoff flash
//   2. fault code: red blinks 1/2/3 every 3 s (drivers / gauge / link)
//   3. link searching or lost: red blink 1 Hz
//   4. low battery (< 15 %): red double blink every 5 s
//   5. running, link up: one short green blip every 5 s
// =============================================================================
#pragma once
#include <Arduino.h>
#include "app_state.h"

namespace status_leds {

enum Show : uint8_t { SHOW_NONE = 0, SHOW_BOOT, SHOW_LEVEL, SHOW_CUTOFF };

struct Inputs {
  bool battery_valid;
  uint8_t soc_pct;
  uint8_t fault_code;  // 0 = none, else 1..3 (lowest number wins, chosen by power)
  bool link_enabled;   // false = no link module built in: skip link patterns
  app_state::LinkState link;
  bool low_battery;
  bool dark;           // charging / off / shutting down: everything off
};

void begin();
void start_show(Show show, uint32_t now_ms);
bool show_active(uint32_t now_ms);
void update(uint32_t now_ms, const Inputs &in);
void all_off();

}  // namespace status_leds
