// =============================================================================
// haptics.cpp - haptics task. See haptics.h for the module header.
//
// Each pass: wait for a command (at most 20 ms), check the EN rule and bring
// drivers up or down, handle commands (priorities decided here), advance the
// pattern (haptics_player.cpp) or calibration (haptics_cal.cpp), publish a
// status snapshot.
// =============================================================================
#include "haptics.h"
#include "haptics_internal.h"
#include "haptic_patterns.h"
#include "drv2605l.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "esp_task_wdt.h"

namespace haptics {

using namespace app_state;
namespace P = haptic_patterns;
static const char *TAG = "haptics";

#if FEATURE_HAPTICS

const drv2605l::Drv g_drv[2] = {{i2c_bus::BUS_RIGHT, "right"}, {i2c_bus::BUS_LEFT, "left"}};
const uint8_t g_en_pin[2] = {pins::RIGHT_MOTOR_EN, pins::LEFT_MOTOR_EN};
const cfg::DrvCal *const g_cal[2] = {&cfg::CAL_RIGHT, &cfg::CAL_LEFT};
Unit g_unit[2] = {};
Haptics g_stats = {};
static uint8_t s_cal_unit = 0;  // driver being calibrated

uint8_t ready_mask() {
  return (uint8_t)((g_unit[0].ready ? 1 : 0) | (g_unit[1].ready ? 2 : 0));
}

void update_health() {
  const uint8_t failing = (uint8_t)((g_unit[0].failures > 0 && !g_unit[0].ready) + (g_unit[1].failures > 0 && !g_unit[1].ready));
  if (failing == 2) {
    health::set_state(health::MOD_HAPTICS, health::ST_FAILED);
  } else if (failing == 1) {
    health::set_state(health::MOD_HAPTICS, health::ST_DEGRADED);
  }
}

// A driver stopped answering or failed to configure: EN low, retry later.
void unit_fail(uint8_t i, uint32_t now, const char *what) {
  digitalWrite(g_en_pin[i], LOW);
  g_unit[i].en = false;
  g_unit[i].ready = false;
  g_unit[i].failures++;
  g_unit[i].retry_at_ms = now + cfg::DRV_RETRY_MS;
  g_play.mask &= (uint8_t)~(1u << i);
  health::error(health::MOD_HAPTICS, "%s driver: %s (EN low, retry in %lu ms)", g_drv[i].name, what,
                (unsigned long)cfg::DRV_RETRY_MS);
  update_health();
}

// ---- EN control (priority 1) -------------------------------------------------
static void all_off(bool shutting_down) {
  if (cal::active()) {
    cal::abort();
  }
  if (g_play.id != PAT_NONE) {
    g_stats.interrupted++;
    stop_pattern();
  }
  for (uint8_t i = 0; i < 2; i++) {
    if (g_unit[i].en && g_unit[i].ready) {
      (void)drv2605l::standby(g_drv[i]);  // best effort; EN goes low regardless
    }
    digitalWrite(g_en_pin[i], LOW);
    g_unit[i].en = false;
    g_unit[i].ready = false;
  }
  if (shutting_down) {
    ack_shutdown(ACK_HAPTICS);  // only after both EN pins are low
  }
}

static void en_service(bool allowed, uint32_t now) {
  if (!allowed) {
    if (g_unit[0].en || g_unit[1].en || shutdown_requested() != SHUT_NONE) {
      all_off(shutdown_requested() != SHUT_NONE);
    }
    return;
  }
  for (uint8_t i = 0; i < 2; i++) {
    Unit &u = g_unit[i];
    if (!u.en) {
      if ((int32_t)(now - u.retry_at_ms) >= 0) {
        digitalWrite(g_en_pin[i], HIGH);
        u.en = true;
        u.en_since_ms = now;
      }
    } else if (!u.ready && (now - u.en_since_ms) >= cfg::DRV_EN_SETTLE_MS) {
      uint8_t status = 0;
      if (!drv2605l::identify(g_drv[i], &status)) {
        unit_fail(i, now, "not a DRV2605L or not answering");
      } else if (!drv2605l::configure(g_drv[i], *g_cal[i])) {
        unit_fail(i, now, "configuration failed");
      } else {
        u.ready = true;
        LOGI(TAG, "%s driver ready (STATUS 0x%02X)%s", g_drv[i].name, status,
             g_cal[i]->calibrated ? "" : " - NOT CALIBRATED: run 'cal' and paste the result into config.h");
        if (ready_mask() == 3) {
          health::set_state(health::MOD_HAPTICS, health::ST_OK);
        } else {
          update_health();
        }
      }
    }
  }
}

// ---- Commands ----------------------------------------------------------------
static void handle(const HapticCmd &cmd, bool allowed, uint32_t now) {
  switch (cmd.type) {
    case HCMD_PLAY: {
      if (cmd.arg == PAT_NONE || cmd.arg >= PAT_COUNT) {
        return;
      }
      if (!allowed || cal::active() || (P::PATTERNS[cmd.arg].motors & ready_mask()) == 0) {
        g_stats.dropped_not_allowed++;  // dropped, never queued for later (design brief)
        LOGI(TAG, "'%s' dropped: %s", pattern_name(cmd.arg), cal::active() ? "calibrating" : "drivers off");
        return;
      }
      if (g_play.id != PAT_NONE) {
        const uint8_t now_prio = P::PATTERNS[g_play.id].priority;
        const uint8_t new_prio = P::PATTERNS[cmd.arg].priority;
        if (new_prio < now_prio) {
          g_stats.dropped_priority++;
          LOGI(TAG, "'%s' dropped: '%s' (higher priority) is playing", pattern_name(cmd.arg), pattern_name(g_play.id));
          return;
        }
        g_stats.interrupted++;  // higher interrupts, equal replaces
        stop_pattern();
      }
      start_pattern(cmd.arg, now);
      return;
    }
    case HCMD_STOP:
      stop_pattern();
      return;
    case HCMD_CALIBRATE: {
      const uint8_t i = cmd.arg & 1;
      if (!allowed || !g_unit[i].ready || cal::active()) {
        LOGW(TAG, "calibration refused: %s", cal::active() ? "already running" : "driver off or not ready");
        return;
      }
      stop_pattern();
      s_cal_unit = i;
      if (!cal::start(g_drv[i], i, now)) {
        unit_fail(i, now, "calibration start failed");
      }
      return;
    }
    case HCMD_DUMP: {
      const uint8_t i = cmd.arg & 1;
      if (!g_unit[i].en) {
        LOGW(TAG, "%s driver EN is low: registers cannot be read (datasheet 8.4.1.3)", g_drv[i].name);
      } else {
        drv2605l::log_dump(g_drv[i]);
      }
      return;
    }
  }
}

// ---- Task ---------------------------------------------------------------------
static void task(void *) {
#if FEATURE_WATCHDOG
  if (esp_task_wdt_add(nullptr) != ESP_OK) {
    health::error(health::MOD_HAPTICS, "could not join the task watchdog");
  }
#endif
  health::set_state(health::MOD_HAPTICS, health::ST_OK);
  for (;;) {
    // Short wait while a driver is waiting out its 1 ms EN settle time.
    const bool settling = (g_unit[0].en && !g_unit[0].ready) || (g_unit[1].en && !g_unit[1].ready);
    const uint32_t wait_ms = settling ? cfg::DRV_EN_SETTLE_MS + 1 : cfg::HAPTICS_QUEUE_WAIT_MS;
    HapticCmd cmd;
    bool have_cmd = take_haptic_cmd(&cmd, pdMS_TO_TICKS(wait_ms));
    const uint32_t now = millis();
#if FEATURE_WATCHDOG
    esp_task_wdt_reset();
#endif
    health::beat(health::MOD_HAPTICS);

    const bool allowed = drivers_allowed_now();  // checked on every pass
    en_service(allowed, now);
    for (uint8_t n = 0; have_cmd && n < cfg::HAPTIC_CMD_QUEUE_DEPTH; n++) {
      handle(cmd, allowed, now);
      have_cmd = take_haptic_cmd(&cmd, 0);
    }
    if (cal::active()) {
      const cal::Result r = cal::poll(now);
      if (r == cal::CAL_FAILED) {
        // Registers may hold half-written results: re-configure from config.h.
        // EN stays high; en_service() does it on the next pass.
        g_unit[s_cal_unit].ready = false;
      }
    } else {
      poll_pattern(now);
    }
    g_stats.en_high = g_unit[0].en || g_unit[1].en;
    g_stats.ready_mask = ready_mask();
    g_stats.playing = g_play.id;
    set_haptics(g_stats);
  }
}

bool begin() {
  health::set_state(health::MOD_HAPTICS, health::ST_STARTING);
  expect_shutdown_ack(ACK_HAPTICS);
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "haptics", cfg::HAPTICS_STACK_BYTES, nullptr, cfg::HAPTICS_PRIORITY, &handle,
                              cfg::HAPTICS_CORE) != pdPASS) {
    health::set_state(health::MOD_HAPTICS, health::ST_FAILED);
    health::error(health::MOD_HAPTICS, "task create failed");
    return false;  // EN pins stay low (driven low in setup)
  }
  register_task("haptics", handle);
  health::expect_heartbeat(health::MOD_HAPTICS, cfg::HAPTICS_STALE_MS);
  return true;
}

#else  // FEATURE_HAPTICS == 0: no task, EN pins stay low from setup()

bool begin() {
  health::set_state(health::MOD_HAPTICS, health::ST_DISABLED);
  LOGI(TAG, "FEATURE_HAPTICS is 0");
  return true;
}

#endif

}  // namespace haptics