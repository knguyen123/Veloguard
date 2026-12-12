// =============================================================================
// supervisor.h - health monitoring, run from the Arduino loop task
//
// Purpose : watch the other tasks' heartbeats, record why the chip last reset,
//           count watchdog resets, latch hazards after a crash, print the
//           periodic health line, and service the log queue and the console.
// Owns    : the reset counters in RTC memory and the task watchdog settings.
// Depends : config.h, log.h, health.h, app_state.h, console.h.
// Failure : nobody watches the supervisor. If it stops, logging and the
//           console stop, but radar, lights, power and link keep running and
//           the low-voltage protection does not depend on it.
//
// Task: Arduino loop(), core 1, priority 1, one pass every SUPERVISOR_PERIOD_MS.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace supervisor {

// Log the reset reason, update the watchdog-reset count, latch hazards on after
// a watchdog reset or crash, and set the task watchdog timeout.
void begin();

// One supervisor period. Call from loop() and nowhere else. Blocks (yielding)
// until the period is over.
void loop_once();

uint32_t watchdog_resets_in_row();

}  // namespace supervisor
