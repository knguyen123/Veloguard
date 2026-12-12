// =============================================================================
// power_battery.cpp - battery side of the power task: gauge reads, cutoff,
//                     low-battery warning, and the driver permission
//
// Purpose : turn MAX17048 readings into the one decision that matters most:
//           may the DRV2605L EN pins be high?
// Owns    : the gauge state (g_gauge) and the low-battery warning timer.
// Depends : config.h, pins.h, log.h, health.h, app_state.h, max17048.h,
//           power_internal.h.
// Failure : a missing gauge, a failed read or a reading older than
//           GAUGE_MAX_AGE_MS all mean "not allowed" (EN low). A gauge that
//           fails GAUGE_FAILS_TO_FAILED reads in a row is re-identified and
//           re-configured every GAUGE_RETRY_MS.
// Runs in : the power task only (called from power.cpp every 100 ms).
// =============================================================================
#include "power_internal.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "max17048.h"

namespace power {

using namespace app_state;
static const char *TAG = "power";

Gauge g_gauge = {};
#if FEATURE_GAUGE
static bool s_low_latched = false;  // denied for low voltage; needs the hysteresis to clear
#endif
static DenyReason s_last_why = DENY_BOOT;
static uint32_t s_lowbatt_next_ms = 0;
#if !FEATURE_GAUGE
static uint32_t s_bench_warn_ms = 0;
#endif

// ---- Gauge, cutoff ----------------------------------------------------------
void gauge_service(uint32_t now) {
#if FEATURE_GAUGE
  if (!g_gauge.configured) {
    if (g_gauge.last_try_ms != 0 && (now - g_gauge.last_try_ms) < cfg::GAUGE_RETRY_MS) {
      return;
    }
    g_gauge.last_try_ms = now | 1;
    uint16_t version = 0;
    if (max17048::identify(&version) && max17048::configure_running(cfg::CUTOFF_MV)) {
      g_gauge.configured = true;
      g_gauge.fails = 0;
      g_gauge.last_read_ms = now - cfg::GAUGE_POLL_MS;  // read straight away
      g_gauge.settle_until_ms = now + cfg::GAUGE_WAKE_SETTLE_MS;
      health::set_state(health::MOD_GAUGE, health::ST_OK);
      LOGI(TAG, "gauge ready (VERSION 0x%04X), alert at %u mV", version, cfg::CUTOFF_MV);
      // fall through: take the first reading in this same pass
    } else {
      if (health::effective_state(health::MOD_GAUGE) != health::ST_FAILED) {
        health::set_state(health::MOD_GAUGE, health::ST_FAILED);
        health::error(health::MOD_GAUGE, "MAX17048 not answering (cell unplugged?)");
      }
      return;
    }
  }
  // ALRT pin low: find out why, clear it, and confirm with a fresh reading.
  bool confirm_now = false;
  if (g_phase == PH_RUN && digitalRead(pins::GAUGE_INT) == LOW) {  // during shutdown it is cleared before sleep
    uint16_t status = 0;
    if (max17048::read_status(&status)) {
      LOGW(TAG, "gauge alert, STATUS 0x%04X", status);
      confirm_now = (status & max17048::STATUS_VL) != 0;
      max17048::clear_alerts();
    }
  }
  if (!confirm_now && (now - g_gauge.last_read_ms) < cfg::GAUGE_POLL_MS) {
    return;
  }
  g_gauge.last_read_ms = now;
  uint16_t mv;
  uint8_t soc;
  if (!max17048::read_vcell_mv(&mv) || !max17048::read_soc_pct(&soc)) {
    if (++g_gauge.fails >= cfg::GAUGE_FAILS_TO_FAILED) {
      g_gauge.configured = false;  // re-identify and re-configure from scratch
      health::set_state(health::MOD_GAUGE, health::ST_FAILED);
      health::error(health::MOD_GAUGE, "%u reads failed in a row", g_gauge.fails);
    } else {
      health::set_state(health::MOD_GAUGE, health::ST_DEGRADED);
    }
    return;
  }
  g_gauge.fails = 0;
  g_gauge.mv = mv;
  g_gauge.soc = soc;
  g_gauge.last_ok_ms = now;
  health::set_state(health::MOD_GAUGE, health::ST_OK);
  const Battery b = {true, mv, soc, g_charging, now};
  set_battery(b);

  if (mv >= cfg::CUTOFF_MV || g_phase != PH_RUN) {
    g_gauge.below_count = 0;
    return;
  }
  g_gauge.below_count++;
  if (confirm_now || g_gauge.below_count >= cfg::CUTOFF_CONSECUTIVE_READINGS) {
    LOGE(TAG, "CUTOFF: %u mV < %u mV (%s)", mv, cfg::CUTOFF_MV,
         confirm_now ? "alert confirmed by a reading" : "3 readings in a row");
    begin_shutdown(SHUT_CUTOFF, now);
  }
#else
  (void)now;
#endif
}

void low_battery_service(uint32_t now, bool reading_ok) {
  if (!reading_ok || g_charging) {
    return;
  }
  if (!g_lowbatt && g_gauge.soc < cfg::LOW_BATT_PCT) {
    g_lowbatt = true;
    s_lowbatt_next_ms = now + cfg::LOW_BATT_REPEAT_MS;
    LOGW(TAG, "battery low: %u %%", g_gauge.soc);
    request_pattern(PAT_LOW_BATTERY);
  } else if (g_lowbatt && g_gauge.soc >= cfg::LOW_BATT_REARM_PCT) {
    g_lowbatt = false;
  } else if (g_lowbatt && (int32_t)(now - s_lowbatt_next_ms) >= 0) {
    s_lowbatt_next_ms = now + cfg::LOW_BATT_REPEAT_MS;
    request_pattern(PAT_LOW_BATTERY);
  }
}

// ---- Driver permission (priority 1) ------------------------------------------
bool permission_service(uint32_t now) {
  DenyReason why = DENY_NONE;
  bool reading_ok = false;
#if FEATURE_GAUGE
  reading_ok = g_gauge.configured && g_gauge.last_ok_ms != 0 && (now - g_gauge.last_ok_ms) <= cfg::GAUGE_MAX_AGE_MS;
  if (!reading_ok) {
    why = DENY_NO_GAUGE;
  } else if ((int32_t)(g_gauge.settle_until_ms - now) > 0) {
    why = DENY_GAUGE_SETTLING;
  } else {
    const uint16_t threshold = s_low_latched ? cfg::CUTOFF_MV + cfg::DRIVER_REENABLE_HYST_MV : cfg::CUTOFF_MV;
    s_low_latched = g_gauge.mv < threshold;
    if (s_low_latched) {
      why = DENY_LOW_VOLTAGE;
    }
  }
#else
  why = BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE ? DENY_NONE : DENY_NO_GAUGE;
  if (BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE && (now - s_bench_warn_ms) >= cfg::BENCH_WARNING_PERIOD_MS) {
    s_bench_warn_ms = now;
    LOGW(TAG, "BENCH MODE: drivers allowed with no gauge. Use a bench supply above 3.1 V only.");
  }
#endif
  if (g_charging) {
    why = DENY_CHARGING;
  }
  if (g_phase != PH_RUN) {
    why = DENY_SHUTDOWN;
  }
  if (drivers_forced_off()) {
    why = DENY_FORCED_OFF;  // latched elsewhere; report it truthfully
  }
  publish_permission(why == DENY_NONE, why);
  if (why != s_last_why) {
    if (why == DENY_NONE) {
      LOGI(TAG, "drivers ALLOWED, cell %u mV", g_gauge.mv);
    } else {
      LOGI(TAG, "drivers off: %s, cell %u mV", deny_name(why), g_gauge.mv);
    }
    s_last_why = why;
  }
  return reading_ok;
}

}  // namespace power
