// =============================================================================
// haptics.h - haptics task: both DRV2605L drivers, EN lines, pattern player
//
// Purpose : play alert patterns on the two vibration motors, and run the
//           calibration routine on request.
// Owns    : both drivers (drv2605l.*), both EN pins (app_state's forced-off
//           path is the one exception), the pattern player
//           (haptics_player.cpp), calibration (haptics_cal.cpp). The patterns
//           themselves are in haptic_patterns.h.
// Depends : config.h, pins.h, log.h, health.h, app_state.h, i2c_bus.h
//           (no other task module's header).
// Failure : drivers not allowed => EN low, patterns dropped and counted.
//           A driver that fails to configure or stops answering has its EN
//           dropped and is retried every DRV_RETRY_MS; the other side keeps
//           working. Health: DEGRADED (one side or a latched fault flag),
//           FAILED (both sides).
//
// The EN rule is checked here on every pass (at most 20 ms apart), on top of
// the power task's own check, so a dead power task still turns the drivers off.
//
// Task    : "haptics", core 1, priority 5, wakes on a command or every 20 ms,
//           hardware task watchdog.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace haptics {

bool begin();  // call once from setup(); false if the task could not start

}  // namespace haptics
