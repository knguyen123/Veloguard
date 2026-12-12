// =============================================================================
// supervisor.cpp - see supervisor.h for the module header
// =============================================================================
#include "supervisor.h"
#include "config.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "console.h"
#include "esp_attr.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_task_wdt.h"

// Builds on both esp32 board packages (VG_IDF5 in config.h): the watchdog setup
// call and one reset reason differ between ESP-IDF 5 and 4.4.

namespace supervisor {

static const char *TAG = "superv";

// Counters that must survive a watchdog reset. RTC_NOINIT (not RTC_DATA):
// RTC_DATA variables are reloaded with their initial values on every reset
// that is not a deep-sleep wake, which would zero the count we want to keep.
// NOINIT memory is random after power-on, hence the magic number.
struct ResetLog {
  uint32_t magic;
  uint32_t wdt_in_row;
  uint32_t panics;
  uint32_t boots;
  uint32_t hazard;  // 1 = hazards latched, survives later automatic resets and sleeps
};
static RTC_NOINIT_ATTR ResetLog s_rtc;
static const uint32_t RTC_MAGIC = 0x56475032;  // "VGP2"

static const char *reset_name(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "reset pin";
    case ESP_RST_SW:        return "software restart";
    case ESP_RST_PANIC:     return "crash (panic)";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "deep-sleep wake";
    case ESP_RST_BROWNOUT:  return "brownout";
#if VG_IDF5
    case ESP_RST_USB:       return "USB";  // not defined in ESP-IDF 4.4
#endif
    default:                return "other";
  }
}

static const char *wake_name(esp_sleep_wakeup_cause_t w) {
  switch (w) {
    case ESP_SLEEP_WAKEUP_EXT0:  return "battery button";
    case ESP_SLEEP_WAKEUP_EXT1:  return "charger unplugged";
    case ESP_SLEEP_WAKEUP_TIMER: return "timer";
    default:                     return "none";
  }
}

void begin() {
  const esp_reset_reason_t reason = esp_reset_reason();
  const esp_sleep_wakeup_cause_t wake = esp_sleep_get_wakeup_cause();

  if (s_rtc.magic != RTC_MAGIC || reason == ESP_RST_POWERON) {
    s_rtc = {RTC_MAGIC, 0, 0, 0, 0};
  }
  s_rtc.boots++;
  const bool was_watchdog = reason == ESP_RST_TASK_WDT || reason == ESP_RST_INT_WDT || reason == ESP_RST_WDT;
  const bool keep_count = reason == ESP_RST_PANIC || reason == ESP_RST_BROWNOUT
                          || (reason == ESP_RST_DEEPSLEEP && wake != ESP_SLEEP_WAKEUP_EXT0);
  if (was_watchdog) {
    s_rtc.wdt_in_row++;
  } else if (!keep_count) {
    // Reset pin, restart, upload, or off/on with the battery button: a person
    // intervened, so the row of watchdog resets is over and hazards may stop.
    s_rtc.wdt_in_row = 0;
    s_rtc.hazard = 0;
  }
  if (reason == ESP_RST_PANIC) {
    s_rtc.panics++;
  }
  // seatpost-board.md 9: "after a watchdog reset, boot into hazards + tail
  // light". A crash counts too. The hazards stay on (through later automatic
  // resets and charging sleeps) until the rider turns the seat post off and
  // on with the button, which shows they know something went wrong.
  if (was_watchdog || reason == ESP_RST_PANIC) {
    s_rtc.hazard = 1;
  }
  app_state::set_hazard_latched(s_rtc.hazard == 1);

  LOGI(TAG, "reset: %s (%d), wake: %s (%d), boot #%lu since power-on", reset_name(reason), (int)reason,
       wake_name(wake), (int)wake, (unsigned long)s_rtc.boots);
  LOGI(TAG, "watchdog resets in a row: %lu, crashes: %lu", (unsigned long)s_rtc.wdt_in_row,
       (unsigned long)s_rtc.panics);
  if (s_rtc.hazard == 1) {
    LOGW(TAG, "HAZARDS LATCHED after a watchdog reset or crash: turn off and on with the button to clear");
  }
  // Unlike the helmet, repeated watchdog resets do NOT switch the loads off:
  // the rear lights are the fallback the rider gets when the firmware fails.

#if FEATURE_WATCHDOG
  // The Arduino core has already started the task watchdog (5 s, watching the
  // idle task on core 0). It has one timeout for all subscribers, so set the
  // tighter value here; radar, lights and power subscribe themselves when they
  // start. Idle-task watching is dropped: at 1 s it could trip during long,
  // harmless start-up work on core 0 (Bluetooth stack). Panic on timeout =>
  // reset; RADAR_EN and LED_EN float during reset and their pull-downs (R504,
  // R601) hold the loads off until the new boot decides.
#if VG_IDF5
  const esp_task_wdt_config_t wdt = {
    .timeout_ms = cfg::TASK_WDT_TIMEOUT_MS,
    .idle_core_mask = 0,
    .trigger_panic = true,
  };
  esp_err_t err = esp_task_wdt_reconfigure(&wdt);
  if (err == ESP_ERR_INVALID_STATE) {  // not started yet on this core version
    err = esp_task_wdt_init(&wdt);
  }
#else
  // ESP-IDF 4.4: the timeout is in whole seconds (TASK_WDT_TIMEOUT_MS = 1000
  // gives 1 s), and calling init on a running watchdog updates its timeout.
  static_assert(cfg::TASK_WDT_TIMEOUT_MS % 1000 == 0, "ESP-IDF 4.4 watchdog takes whole seconds");
  esp_err_t err = esp_task_wdt_init(cfg::TASK_WDT_TIMEOUT_MS / 1000, true);
  disableCore0WDT();  // stop watching the core 0 idle task (on by default in 2.0.x)
#endif
  if (err != ESP_OK) {
    health::error(health::MOD_SUPERVISOR, "task watchdog setup: %s", esp_err_to_name(err));
  } else {
    LOGI(TAG, "task watchdog timeout %lu ms", (unsigned long)cfg::TASK_WDT_TIMEOUT_MS);
  }
#else
  LOGW(TAG, "FEATURE_WATCHDOG is 0: a hung task will NOT reset the chip");
#endif
  health::set_state(health::MOD_SUPERVISOR, health::ST_OK);
}

static void periodic(uint32_t now_ms) {
  static uint32_t s_last_summary_ms = 0;
  static bool s_count_cleared = false;

  health::beat(health::MOD_SUPERVISOR);
  health::check_heartbeats(now_ms);

  if ((now_ms - s_last_summary_ms) >= cfg::HEALTH_LOG_PERIOD_MS) {
    s_last_summary_ms = now_ms;
    char line[cfg::LOG_LINE_MAX];
    health::summary(line, sizeof(line));
    LOGI("health", "%s", line);
    app_state::DenyReason why;
    const bool allowed = app_state::loads_allowed_now(&why);
    LOGI(TAG, "loads %s%s, log lines lost %lu, alerts lost %lu", allowed ? "ALLOWED" : app_state::deny_name(why),
         app_state::hazard_latched() ? ", HAZARDS latched" : "", (unsigned long)vglog::dropped(),
         (unsigned long)app_state::alerts_dropped());
  }

  // A healthy run ends a row of watchdog resets (the hazard latch stays).
  if (!s_count_cleared && now_ms >= cfg::WDT_COUNT_CLEAR_AFTER_MS) {
    s_count_cleared = true;
    if (s_rtc.wdt_in_row > 0) {
      LOGI(TAG, "healthy for %lu s: watchdog reset count cleared", (unsigned long)(now_ms / 1000));
      s_rtc.wdt_in_row = 0;
    }
  }
}

void loop_once() {
  static TickType_t s_deadline = 0;
  const TickType_t period = pdMS_TO_TICKS(cfg::SUPERVISOR_PERIOD_MS);
  const TickType_t slice = pdMS_TO_TICKS(cfg::SUPERVISOR_SLICE_MS);
  if (s_deadline == 0) {
    s_deadline = xTaskGetTickCount();
  }
  s_deadline += period;

  // Until the period ends, sleep on the log queue in short slices. Each slice
  // either prints one line or blocks, so this loop always yields, and typed
  // console characters are echoed within one slice.
  for (;;) {
    const int32_t left = (int32_t)(s_deadline - xTaskGetTickCount());
    if (left <= 0) {
      break;
    }
    vglog::drain_one(min((TickType_t)left, slice));
    console::poll();
  }
  if ((int32_t)(xTaskGetTickCount() - s_deadline) > (int32_t)period) {
    s_deadline = xTaskGetTickCount();  // fell behind (long print burst): do not try to catch up
  }
  periodic(millis());
}

uint32_t watchdog_resets_in_row() {
  return s_rtc.wdt_in_row;
}

}  // namespace supervisor
