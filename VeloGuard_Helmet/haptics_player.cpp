// =============================================================================
// haptics_player.cpp - the pattern player
//
// Purpose : start, poll, repeat and stop the patterns in haptic_patterns.h on
//           one or both drivers.
// Owns    : g_play (the pattern playing now).
// Depends : config.h, log.h, health.h, app_state.h, drv2605l.h,
//           drv2605l_regs.h, haptic_patterns.h, haptics_internal.h.
// Failure : a driver that fails an I2C step is handed to unit_fail() (EN low,
//           retried later) and the pattern carries on on the other side. A
//           pattern whose GO bit never clears is stopped after PATTERN_TIMEOUT_MS.
// Runs in : the haptics task only. Priorities are decided by the caller
//           (haptics.cpp); this file only plays what it is given.
// =============================================================================
#include "haptics_internal.h"
#include "haptic_patterns.h"
#include "drv2605l_regs.h"
#include "log.h"
#include "health.h"

#if FEATURE_HAPTICS  // whole file: nothing to build without the haptics module

namespace haptics {

using namespace app_state;
namespace P = haptic_patterns;
static const char *TAG = "haptics";

Playing g_play = {};

void stop_pattern() {
  for (uint8_t i = 0; i < 2; i++) {
    if (g_play.mask & (1u << i)) {
      (void)drv2605l::cancel(g_drv[i]);   // 8.6.6: clearing GO cancels the sequence
      (void)drv2605l::standby(g_drv[i]);  // 8.4.1.4: standby stops output immediately
    }
  }
  g_play = {};
}

void start_pattern(uint8_t id, uint32_t now) {
  const P::Pattern &p = P::PATTERNS[id];
  uint8_t mask = p.motors & ready_mask();
  for (uint8_t i = 0; i < 2; i++) {
    if (!(mask & (1u << i))) {
      continue;
    }
    // A brownout resets the driver to defaults (8.3.12.4): check, re-configure.
    if (!drv2605l::config_intact(g_drv[i])) {
      LOGW(TAG, "%s driver lost its settings (brownout?): re-configuring", g_drv[i].name);
      if (!drv2605l::configure(g_drv[i], *g_cal[i])) {
        unit_fail(i, now, "re-configure failed");
        mask &= (uint8_t)~(1u << i);
        continue;
      }
    }
    if (!drv2605l::ready(g_drv[i]) || !drv2605l::load_sequence(g_drv[i], p.seq)) {
      unit_fail(i, now, "loading pattern failed");
      mask &= (uint8_t)~(1u << i);
    }
  }
  // Design brief: "both sides" = a GO write on Wire, then on Wire1, back to back.
  for (uint8_t i = 0; i < 2; i++) {
    if ((mask & (1u << i)) && !drv2605l::go(g_drv[i])) {
      unit_fail(i, now, "GO write failed");
      mask &= (uint8_t)~(1u << i);
    }
  }
  if (mask == 0) {
    g_stats.dropped_not_allowed++;
    return;
  }
  g_play = {id, mask, (uint8_t)(p.plays - 1), now};
  g_stats.played++;
  LOGI(TAG, "playing '%s' (%s)", pattern_name(id), mask == 3 ? "both motors" : (mask == 1 ? "right motor" : "left motor"));
}

void poll_pattern(uint32_t now) {
  if (g_play.id == PAT_NONE) {
    return;
  }
  bool any_busy = false;
  for (uint8_t i = 0; i < 2; i++) {
    bool busy = false;
    if ((g_play.mask & (1u << i)) && !drv2605l::is_busy(g_drv[i], &busy)) {
      unit_fail(i, now, "GO read failed");
    }
    any_busy = any_busy || busy;
  }
  if (any_busy) {
    if ((now - g_play.started_ms) > cfg::PATTERN_TIMEOUT_MS) {
      health::error(health::MOD_HAPTICS, "%s still playing after %lu ms: stopped", pattern_name(g_play.id),
                    (unsigned long)cfg::PATTERN_TIMEOUT_MS);
      stop_pattern();
    }
    return;
  }
  if (g_play.plays_left > 0 && g_play.mask != 0) {  // sequence registers keep their contents: GO again
    g_play.plays_left--;
    g_play.started_ms = now;
    for (uint8_t i = 0; i < 2; i++) {
      if ((g_play.mask & (1u << i)) && !drv2605l::go(g_drv[i])) {
        unit_fail(i, now, "GO write failed");
      }
    }
    return;
  }
  // Finished: back to standby (design brief), and check the latched fault flags.
  bool clean = true;
  for (uint8_t i = 0; i < 2; i++) {
    if (!(g_play.mask & (1u << i))) {
      continue;
    }
    uint8_t status = 0;
    if (!drv2605l::standby(g_drv[i]) || !drv2605l::read_reg(g_drv[i], drv2605l_regs::STATUS, &status)) {
      unit_fail(i, now, "standby failed");
      continue;
    }
    if (status & (drv2605l_regs::STATUS_OC_DETECT | drv2605l_regs::STATUS_OVER_TEMP)) {
      clean = false;
      health::error(health::MOD_HAPTICS, "%s driver STATUS 0x%02X:%s%s", g_drv[i].name, status,
                    (status & drv2605l_regs::STATUS_OC_DETECT) ? " overcurrent" : "",
                    (status & drv2605l_regs::STATUS_OVER_TEMP) ? " over-temperature" : "");
      health::set_state(health::MOD_HAPTICS, health::ST_DEGRADED);
    }
  }
  if (clean && ready_mask() == 3) {
    health::set_state(health::MOD_HAPTICS, health::ST_OK);
  }
  g_play = {};
}

}  // namespace haptics

#endif  // FEATURE_HAPTICS
