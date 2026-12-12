// =============================================================================
// power.cpp - power task. See power.h for the module header.
//
// One pass every 100 ms, in this order: commands, gauge and cutoff, charger,
// button, driver permission, low-battery warning, inactivity, EN backstop,
// LEDs, shutdown sequence. The battery half lives in power_battery.cpp.
// =============================================================================
#include "power.h"
#include "power_internal.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "max17048.h"
#include "status_leds.h"
#include "esp_system.h"
#include "esp_task_wdt.h"

namespace power {

using namespace app_state;
static const char *TAG = "power";

Phase g_phase = PH_RUN;
bool g_charging = false;
bool g_lowbatt = false;
static ShutdownReason s_reason = SHUT_NONE;
static uint32_t s_phase_ms = 0;
static uint8_t s_vbus_low_samples = 0;
static bool s_btn_seen_released = false, s_btn_down = false, s_btn_long = false;
static uint32_t s_btn_down_ms = 0;
static uint32_t s_link_up_ms = 0;
static uint32_t s_en_bad_since_ms = 0;

static bool at_least(uint32_t since_ms, uint32_t now_ms, uint32_t limit_ms) {
  return (now_ms - since_ms) >= limit_ms;  // a parameter, so a limit of 0 does not warn
}

void begin_shutdown(ShutdownReason r, uint32_t now) {
  if (g_phase != PH_RUN) {
    return;
  }
  request_shutdown(r);  // from here nobody may raise EN
  publish_permission(false, DENY_SHUTDOWN);
  s_reason = r;
  g_phase = PH_WAIT_ACKS;
  s_phase_ms = now;
  LOGW(TAG, "shutdown requested: %s", shutdown_name(r));
}

// ---- Charger, button ----------------------------------------------------------
static void charger_service(uint32_t now) {
  if (digitalRead(pins::VBUS_DET) == LOW) {
    if (s_vbus_low_samples < 255) {
      s_vbus_low_samples++;
    }
  } else {
    s_vbus_low_samples = 0;
  }
  const bool charging = s_vbus_low_samples >= cfg::VBUS_DEBOUNCE_SAMPLES;
  if (charging && !g_charging) {
    LOGI(TAG, "charger plugged in");
    begin_shutdown(SHUT_CHARGING, now);
  }
  g_charging = charging;
}

static void button_service(uint32_t now) {
  const bool down = digitalRead(pins::BATT_BUTTON) == LOW;
  if (!s_btn_seen_released) {  // the press that woke us must not count
    s_btn_seen_released = !down;
    return;
  }
  if (down && !s_btn_down) {
    s_btn_down = true;
    s_btn_long = false;
    s_btn_down_ms = now;
  } else if (down && !s_btn_long && (now - s_btn_down_ms) >= cfg::BUTTON_LONG_PRESS_MS) {
    s_btn_long = true;
    LOGI(TAG, "long press: turning off");
    begin_shutdown(SHUT_OFF, now);
  } else if (!down && s_btn_down) {
    s_btn_down = false;
    if (!s_btn_long && g_phase == PH_RUN) {
      LOGI(TAG, "short press: battery %u %%, %u mV", g_gauge.soc, g_gauge.mv);
      status_leds::start_show(status_leds::SHOW_LEVEL, now);
    }
  }
}

// Optional auto-sleep after a long time with no link (0 = disabled).
static void inactivity_service(uint32_t now) {
  const uint32_t limit = cfg::INACTIVITY_SLEEP_MS;
  if (limit == 0 || g_phase != PH_RUN) {
    return;
  }
  if (get_link().state == LINK_UP || s_link_up_ms == 0) {
    s_link_up_ms = now | 1;
  } else if (at_least(s_link_up_ms, now, limit)) {
    begin_shutdown(SHUT_INACTIVITY, now);
  }
}

// Backstop: if an EN pin is high without permission for longer than haptics
// is given to react, this task forces both low itself.
static bool en_pins_high() {
  return digitalRead(pins::RIGHT_MOTOR_EN) == HIGH || digitalRead(pins::LEFT_MOTOR_EN) == HIGH;
}

static void en_backstop(uint32_t now) {
  if (!en_pins_high() || drivers_allowed_now()) {
    s_en_bad_since_ms = 0;
  } else if (s_en_bad_since_ms == 0) {
    s_en_bad_since_ms = now | 1;
  } else if ((now - s_en_bad_since_ms) >= cfg::SHUTDOWN_ACK_TIMEOUT_MS) {
    force_drivers_off("power backstop: EN high without permission");
  }
}

// ---- LEDs ---------------------------------------------------------------------
static void leds_service(uint32_t now) {
  using health::effective_state;
  const auto failed_or_degraded = [](health::Module m) {
    const health::State s = effective_state(m);
    return s == health::ST_FAILED || s == health::ST_DEGRADED;
  };
  status_leds::Inputs in = {};
  in.battery_valid = g_gauge.last_ok_ms != 0;
  in.soc_pct = g_gauge.soc;
  if (drivers_forced_off() || failed_or_degraded(health::MOD_HAPTICS)) {
    in.fault_code = 1;
  } else if (FEATURE_GAUGE && effective_state(health::MOD_GAUGE) == health::ST_FAILED) {
    in.fault_code = 2;
  } else if (effective_state(health::MOD_LINK) == health::ST_FAILED || effective_state(health::MOD_LINK_BLE) == health::ST_FAILED
             || effective_state(health::MOD_LINK_WIRED) == health::ST_FAILED) {
    in.fault_code = 3;
  }
  in.link_enabled = health::effective_state(health::MOD_LINK) != health::ST_DISABLED;
  in.link = get_link().state;
  in.low_battery = g_lowbatt;
  in.dark = g_charging || (g_phase != PH_RUN && g_phase != PH_SHOW);
  status_leds::update(now, in);
}

// ---- Shutdown sequence ---------------------------------------------------------
static void wake_or_dormant(uint32_t now) {
#if FEATURE_SLEEP
  (void)now;
  sleep::enter(s_reason);  // does not return
#else
  // FEATURE_SLEEP 0: stay awake with everything off and restart when the
  // condition that would have woken the chip happens.
  bool wake = false;
  if (s_reason == SHUT_CHARGING) {
    wake = !g_charging;
  } else if (s_reason == SHUT_CUTOFF) {
    wake = g_gauge.last_ok_ms != 0 && (now - g_gauge.last_ok_ms) <= cfg::GAUGE_MAX_AGE_MS && g_gauge.mv >= cfg::RESTART_MV;
  } else {
    wake = digitalRead(pins::BATT_BUTTON) == LOW;
  }
  if (wake) {
    LOGI(TAG, "FEATURE_SLEEP 0: wake condition met, restarting");
    vglog::wait_drained(cfg::LOG_DRAIN_BEFORE_SLEEP_MS);
    esp_restart();
  }
#endif
}

static void shutdown_service(uint32_t now) {
  const uint32_t elapsed = now - s_phase_ms;
  switch (g_phase) {
    case PH_RUN:
      return;
    case PH_WAIT_ACKS: {
      const uint8_t expected = expected_acks();
      bool haptics_done = !(expected & ACK_HAPTICS) || shutdown_acked(ACK_HAPTICS);
      if (!haptics_done && elapsed >= cfg::SHUTDOWN_ACK_TIMEOUT_MS) {
        force_drivers_off("haptics did not confirm shutdown within 100 ms");
        haptics_done = true;
      }
      if (haptics_done && en_pins_high()) {
        force_drivers_off("EN still high after haptics confirmed");
      }
      const bool link_done = !(expected & ACK_LINK) || shutdown_acked(ACK_LINK);
      if (haptics_done && (link_done || elapsed >= cfg::LINK_SHUTDOWN_ACK_TIMEOUT_MS)) {
        if (!link_done) {
          LOGW(TAG, "link did not confirm Bluetooth off; sleeping anyway");
        }
        if (s_reason == SHUT_CUTOFF) {
          status_leds::start_show(status_leds::SHOW_CUTOFF, now);
        }
        g_phase = PH_SHOW;
        s_phase_ms = now;
      }
      return;
    }
    case PH_SHOW:
      if (!status_leds::show_active(now) || s_reason != SHUT_CUTOFF) {
        g_phase = (s_reason == SHUT_OFF || s_reason == SHUT_INACTIVITY) ? PH_WAIT_RELEASE : PH_SLEEP;
        s_phase_ms = now;
      }
      return;
    case PH_WAIT_RELEASE:  // sleeping with the button still held would mean no button wake
      if (digitalRead(pins::BATT_BUTTON) == HIGH || elapsed >= cfg::BUTTON_RELEASE_WAIT_MS) {
        g_phase = PH_SLEEP;
        s_phase_ms = now;
      }
      return;
    case PH_SLEEP:
      if (elapsed >= cfg::POWER_PERIOD_MS) {  // after one pass the button is free again
        wake_or_dormant(now);
      }
      return;
  }
}

// ---- Task -------------------------------------------------------------------
static void task(void *) {
#if FEATURE_WATCHDOG
  if (esp_task_wdt_add(nullptr) != ESP_OK) {
    health::error(health::MOD_POWER, "could not join the task watchdog");
  }
#endif
  health::set_state(health::MOD_POWER, health::ST_OK);
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::POWER_PERIOD_MS));
    const uint32_t now = millis();
#if FEATURE_WATCHDOG
    esp_task_wdt_reset();
#endif
    health::beat(health::MOD_POWER);

    PowerCmd cmd;
    while (take_power_cmd(&cmd)) {
      if (cmd == PCMD_GAUGE_DUMP) {
#if FEATURE_GAUGE
        max17048::log_dump();
#else
        LOGW(TAG, "FEATURE_GAUGE is 0");
#endif
      } else if (cmd == PCMD_OFF) {
        begin_shutdown(SHUT_OFF, now);
      }
    }
    gauge_service(now);
    charger_service(now);
    button_service(now);
    const bool reading_ok = permission_service(now);
    low_battery_service(now, reading_ok && (int32_t)(g_gauge.settle_until_ms - now) <= 0);
    inactivity_service(now);
    en_backstop(now);
    leds_service(now);
    shutdown_service(now);
  }
}

bool begin() {
  status_leds::begin();
  status_leds::start_show(status_leds::SHOW_BOOT, millis());
  health::set_state(health::MOD_GAUGE, FEATURE_GAUGE ? health::ST_STARTING : health::ST_DISABLED);
#if !FEATURE_GAUGE
  LOGW(TAG, "FEATURE_GAUGE is 0: drivers stay off%s",
       BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE ? " UNLESS bench mode (it is ON)" : "");
#endif
  health::set_state(health::MOD_POWER, health::ST_STARTING);
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "power", cfg::POWER_STACK_BYTES, nullptr, cfg::POWER_PRIORITY, &handle,
                              cfg::POWER_CORE) != pdPASS) {
    health::set_state(health::MOD_POWER, health::ST_FAILED);
    health::error(health::MOD_POWER, "task create failed");
    return false;  // no permission is ever published: drivers stay off
  }
  register_task("power", handle);
  health::expect_heartbeat(health::MOD_POWER, cfg::POWER_STALE_MS);
  return true;
}

}  // namespace power