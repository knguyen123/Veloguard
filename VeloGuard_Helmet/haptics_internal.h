// =============================================================================
// haptics_internal.h - shared between the haptics module's own files only
//                      (haptics.cpp, haptics_player.cpp, haptics_cal.cpp)
//
// Purpose : the driver table, per-driver state, the pattern player and the
//           calibration state machine, as seen by the haptics task's files.
// Owns    : nothing (declarations). All of it is touched by the haptics task only.
// Depends : config.h, app_state.h, drv2605l.h.
// Failure : see the .cpp files.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"
#include "app_state.h"
#include "drv2605l.h"

namespace haptics {

// Index 0 = right (bus Wire), 1 = left (bus Wire1), as app_state::MOTOR_*.
extern const drv2605l::Drv g_drv[2];
extern const uint8_t g_en_pin[2];
extern const cfg::DrvCal *const g_cal[2];

struct Unit {
  bool en;             // EN driven high
  bool ready;          // configured and answering
  uint32_t en_since_ms;
  uint32_t retry_at_ms;
  uint32_t failures;
};
extern Unit g_unit[2];

struct Playing {
  uint8_t id;          // PatternId, PAT_NONE = idle
  uint8_t mask;        // drivers playing it (bit 0 right, bit 1 left)
  uint8_t plays_left;
  uint32_t started_ms;
};
extern Playing g_play;
extern app_state::Haptics g_stats;

// haptics.cpp
uint8_t ready_mask();
void update_health();
void unit_fail(uint8_t i, uint32_t now, const char *what);  // EN low, retry later

// haptics_player.cpp
void stop_pattern();
void start_pattern(uint8_t id, uint32_t now);
void poll_pattern(uint32_t now);

namespace cal {
enum Result : uint8_t { CAL_IDLE = 0, CAL_RUNNING, CAL_PASSED, CAL_FAILED };
// haptics_cal.cpp: auto-calibration on a configured, enabled driver (8.5.6).
bool start(const drv2605l::Drv &d, uint8_t motor, uint32_t now_ms);
Result poll(uint32_t now_ms);  // call every pass; CAL_RUNNING until done
bool active();
void abort();  // permission lost: stop where it is (EN is about to go low)
}  // namespace cal

}  // namespace haptics
