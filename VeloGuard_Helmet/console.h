// =============================================================================
// console.h - USB debug console for bring-up
//
// Purpose : type a command in the serial monitor, get an answer in the log.
//           Covers the bring-up list in the design brief: health, bus scan,
//           gauge read, calibration per motor, any pattern on demand, fake
//           commands, and stopping heartbeats to test link loss ("help").
// Owns    : the receive side of the USB serial port and one line buffer.
// Depends : config.h, pins.h, log.h, health.h, app_state.h, i2c_bus.h,
//           link_protocol.h (constants only).
// Failure : unknown input prints a hint; a full queue says so. With
//           FEATURE_CONSOLE 0 the module reports DISABLED and does nothing.
//
// Runs inside the supervisor (Arduino loop task). It never calls another task
// module: it reads snapshots and posts requests through app_state, so a
// command can never block a task or bypass the driver permission.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace console {

void begin();
void poll();  // supervisor only: read pending characters, run a finished line

}  // namespace console
