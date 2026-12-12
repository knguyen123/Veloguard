// =============================================================================
// power_sleep.cpp - deep sleep entry and the boot gate after a wake
//
// Purpose : put the seat post to sleep safely for each reason, and after a wake
//           decide whether to run or sleep again.
// Owns    : the sleep-reason record in RTC memory, the wake configuration.
// Depends : config.h, pins.h, log.h, app_state.h, max17048.h, status_leds.h.
// Failure : a wake pin that is already in its wake state is left out of the
//           wake set and logged, and a short timer wake is added instead, so
//           the chip can never sleep without a way back.
//
// Wake sources (ESP32-S3; checked against ESP-IDF 4.4 and 5.5 esp_sleep.h):
//   off / inactivity : BATT_BUTTON low   -> single-pin wake (ext0). ext0 keeps
//                      the low-power pad domain on, so the GPIO 18 pull-up
//                      stays on in sleep (there is no external pull-up).
//   charging         : VBUS_DET high     -> multi-pin wake (ext1, "any high").
//                      ext1 takes one level for its whole mask, which is why
//                      the button (low) cannot share it.
//   cutoff           : timer CUTOFF_RETRY_MS, plus the button so a press shows
//                      the cutoff flash instead of nothing.
// =============================================================================
#include "power.h"
#include "power_internal.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "max17048.h"
#include "status_leds.h"
#include "esp_attr.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "driver/rtc_io.h"

namespace power {

static const char *TAG = "sleep";

// RTC_DATA survives deep sleep (it is re-initialised on any other reset, which
// is what we want: the record only means something after a deep-sleep wake).
struct SleepRecord {
  uint32_t magic;
  uint8_t reason;  // app_state::ShutdownReason
};
static RTC_DATA_ATTR SleepRecord s_rec = {0, 0};
static const uint32_t REC_MAGIC = 0x56475331;  // "VGS1"

namespace sleep {

void enter(app_state::ShutdownReason reason) {
  using namespace app_state;
  pins::loads_hold_low_for_sleep();  // radar and LED driver latched off through sleep
  status_leds::all_off();

#if FEATURE_GAUGE
  // The gauge stays active (250 ms updates) except in the low-power off mode.
  const bool hibernate = (reason == SHUT_OFF || reason == SHUT_INACTIVITY);
  if (!max17048::prepare_sleep(hibernate)) {
    LOGW(TAG, "gauge sleep setup failed (no cell?)");
  }
  if (digitalRead(pins::GAUGE_INT) == LOW) {
    LOGW(TAG, "GAUGE_INT still low: about 0.33 mA extra through its pull-up while asleep");
  }
#endif

  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  bool pin_armed = false;
  uint64_t timer_ms = (reason == SHUT_CUTOFF) ? cfg::CUTOFF_RETRY_MS : 0;

  if (reason != SHUT_CHARGING) {  // button wake for off, inactivity and cutoff
    if (digitalRead(pins::BATT_BUTTON) == LOW) {
      LOGW(TAG, "button still pressed: left out of the wake set");
    } else {
      rtc_gpio_pullup_en((gpio_num_t)pins::BATT_BUTTON);
      rtc_gpio_pulldown_dis((gpio_num_t)pins::BATT_BUTTON);
      pin_armed = esp_sleep_enable_ext0_wakeup((gpio_num_t)pins::BATT_BUTTON, 0) == ESP_OK;
    }
  } else {
    if (digitalRead(pins::VBUS_DET) == HIGH) {
      LOGW(TAG, "charger already unplugged: VBUS_DET left out of the wake set");
    } else {
      rtc_gpio_pullup_dis((gpio_num_t)pins::VBUS_DET);  // external 100 kOhm pull-up
      rtc_gpio_pulldown_dis((gpio_num_t)pins::VBUS_DET);
      pin_armed = esp_sleep_enable_ext1_wakeup(1ULL << pins::VBUS_DET, ESP_EXT1_WAKEUP_ANY_HIGH) == ESP_OK;
    }
  }
  if (!pin_armed && timer_ms == 0) {
    timer_ms = cfg::SLEEP_FALLBACK_TIMER_MS;  // never sleep without a way back
  }
  if (timer_ms > 0) {
    esp_sleep_enable_timer_wakeup(timer_ms * 1000ULL);
  }
  // Keep the low-power pad domain on so the button pull-up holds in sleep.
  // VERIFY: off-mode current at J201 (testing.md 8.4, expected 0.3-1 mA) and
  // that a short press wakes it; GAUGE_INT must read high while asleep.
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);

  s_rec.magic = REC_MAGIC;
  s_rec.reason = reason;
  LOGI(TAG, "deep sleep (%s): wake on %s%s, timer %lu s", shutdown_name(reason),
       reason == SHUT_CHARGING ? "charger unplugged" : "button", pin_armed ? "" : " (NOT armed)",
       (unsigned long)(timer_ms / 1000));
  vglog::wait_drained(cfg::LOG_DRAIN_BEFORE_SLEEP_MS);
  esp_deep_sleep_start();
}

}  // namespace sleep

#if FEATURE_SLEEP
// Cutoff flash for a button press on a flat battery. Runs inside setup(),
// where delay() is allowed.
static void flash_cutoff() {
  status_leds::begin();
  const uint32_t start = millis();
  status_leds::start_show(status_leds::SHOW_CUTOFF, start);
  const status_leds::Inputs in = {};
  while (status_leds::show_active(millis())) {
    status_leds::update(millis(), in);
    delay(50);
  }
  status_leds::all_off();
}
#endif

void boot_gate() {
#if FEATURE_SLEEP
  using namespace app_state;
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP || s_rec.magic != REC_MAGIC) {
    s_rec.magic = 0;
    return;  // not a wake from our own sleep: normal start
  }
  const ShutdownReason reason = (ShutdownReason)s_rec.reason;
  s_rec.magic = 0;
  const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  const bool by_button = cause == ESP_SLEEP_WAKEUP_EXT0;
  LOGI(TAG, "woke from %s sleep (cause %d)", shutdown_name(reason), (int)cause);

  switch (reason) {
    case SHUT_CUTOFF: {
      uint16_t mv = 0;
      bool ok = false;
#if FEATURE_GAUGE
      ok = max17048::read_vcell_mv(&mv);  // the bus is up: boot_gate runs after i2c_bus::begin()
#endif
      if (ok && mv >= cfg::RESTART_MV) {
        LOGI(TAG, "cell recovered: %u mV >= %u mV, starting", mv, cfg::RESTART_MV);
        return;
      }
      LOGW(TAG, "cell still low (%s%u mV < %u mV): back to sleep", ok ? "" : "no reading, ", mv, cfg::RESTART_MV);
      if (by_button) {
        flash_cutoff();
      }
      sleep::enter(SHUT_CUTOFF);
      break;
    }
    case SHUT_CHARGING:
      if (digitalRead(pins::VBUS_DET) == LOW) {  // fallback-timer wake while still charging
        sleep::enter(SHUT_CHARGING);
      }
      return;  // charger unplugged: run
    case SHUT_OFF:
    case SHUT_INACTIVITY:
      if (by_button) {
        return;  // the rider turned the seat post on
      }
      // Fallback-timer wake: the button was still held when we went to sleep.
      // Re-arm properly (or wait again if it is still held).
      sleep::enter(reason);
      break;
    default:
      return;
  }
#endif
}

}  // namespace power
