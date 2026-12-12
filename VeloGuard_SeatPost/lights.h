// =============================================================================
// lights.h - lights task: tail, brake, turn signals and hazards on the LP5569
//
// Purpose : keep the nine rear LEDs showing what the rider asks for (brakes
//           and handlebar buttons) plus crash hazards after a watchdog reset.
// Owns    : LED_EN (GPIO 5), the LP5569 (through lp5569.*), the handlebar
//           inputs (through handlebar.*) and the signal state (rear_signals.*).
// Depends : config.h, pins.h, log.h, health.h, app_state.h, lp5569.h,
//           handlebar.h, rear_signals.h.
// Failure : a failed start or three failed writes in a row drop LED_EN (which
//           resets the chip), report FAILED (status LED fault code 3) and
//           retry after LIGHTS_RETRY_MS. Without load permission LED_EN is low;
//           the handlebar is still read so the state is right when it returns.
//
// The radar never drives the lights. Which LP5569 output is which LED:
// RED_CH / LEFT_CH / RIGHT_CH in config.h (console "lights ch <n>" to find out).
//
// Task    : "lights", core 1, priority 3, every 10 ms, hardware task watchdog.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace lights {

bool begin();  // creates the task; false (and FAILED) if it could not

}  // namespace lights
