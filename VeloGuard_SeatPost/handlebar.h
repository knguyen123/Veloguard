// =============================================================================
// handlebar.h - the five handlebar lines: two brakes, left / hazard / right
//
// Purpose : debounce the lines and turn them into "braking" plus one event
//           per button press.
// Owns    : GPIO 7, 8, 9, 10, 17 (inputs only) and their debounce state.
// Depends : config.h, pins.h, log.h, health.h, app_state.h.
// Failure : a button held longer than BUTTON_STUCK_MS (shorted cable, stuck
//           cap) is ignored until it reads released again; health DEGRADED.
//           Buttons: an unplugged cable reads as "nothing pressed" (pull-ups).
//           Brakes, with cfg::BRAKE_ON_MAGNET_FAR = true (the default now):
//           magnet near = dim tail, magnet far = braking. An unplugged or
//           broken brake line (pulled high) therefore reads as braking, and a
//           brake line shorted to ground reads as NOT braking.
//           A brake input with no sensor connected must be set to not fitted
//           (BRAKE_L_FITTED / BRAKE_R_FITTED in config.h): it is then ignored,
//           otherwise it would hold the brake on.
//           With BRAKE_ON_MAGNET_FAR = false it is the other way round
//           (brake-sensors.md 3: a short reads as braking).
//
// Called only by the lights task, every LIGHTS_PERIOD_MS (10 ms), so a brake
// reaches the LEDs within about 20 ms + one I2C write. The lines are read
// even while the lights are off, so the state is right when they come on.
//
// Lines (seatpost-board.md 7): all electrically active LOW (brakes are
// logically inverted by BRAKE_ON_MAGNET_FAR). Buttons debounced
// BUTTON_DEBOUNCE_MS, brakes BRAKE_DEBOUNCE_MS (the DRV5032FC itself samples
// at 20 Hz, so it adds up to 50 ms before the line changes).
// =============================================================================
#pragma once
#include <Arduino.h>

namespace handlebar {

struct Events {
  bool braking;       // either brake engaged (debounced)
  bool press_left;    // a new press this pass
  bool press_right;
  bool press_hazard;
};

void begin();                // in setup(): pins as inputs, health state
Events poll(uint32_t now);   // lights task only

}  // namespace handlebar
