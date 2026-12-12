// =============================================================================
// lights.cpp - see lights.h for the module header
//
// One pass every 10 ms: read the handlebar, apply its presses, shutdown and
// permission checks, start the chip if needed, work out the wanted PWM frame,
// write it only when it changed, and once a second confirm the chip is still
// enabled.
// =============================================================================
#include "lights.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "lp5569.h"
#include "handlebar.h"
#include "rear_signals.h"
#include "esp_task_wdt.h"

namespace lights {

#if FEATURE_LIGHTS

using namespace app_state;
static const char *TAG = "lights";
static const uint8_t WRITE_FAILS_TO_RESTART = 3;
static const uint32_t CHECK_PERIOD_MS = 1000;

static Lights s_snap = {LIGHTS_OFF, false, 0, false, 0};
static uint8_t s_current[lp5569::CH_COUNT];
static uint8_t s_frame[lp5569::CH_COUNT];
static bool s_frame_valid = false;  // false = chip state unknown, write the next frame
static uint8_t s_write_fails = 0;
static uint32_t s_off_since_ms = 0;
static uint32_t s_last_check_ms = 0;

static void set_state(LightsState st) {
  if (s_snap.state != st) {
    s_snap.state = st;
    set_lights(s_snap);
  }
}

static void power_off(uint32_t now) {
  if (digitalRead(pins::LED_EN) == HIGH) {
    LOGI(TAG, "LED_EN low");
  }
  pins::drive_low(pins::LED_EN);  // EN low = chip in shutdown, registers reset
  s_frame_valid = false;
  s_write_fails = 0;
  s_off_since_ms = now | 1;
}

static void fault(uint32_t now, const char *what) {
  power_off(now);
  s_snap.init_failures++;
  s_snap.state = LIGHTS_FAILED;
  set_lights(s_snap);
  health::set_state(health::MOD_LIGHTS, health::ST_FAILED);
  health::error(health::MOD_LIGHTS, "%s", what);
}

// Best effort, before LED_EN goes low: write all-zero PWM so the LEDs are dark
// even if the chip somehow keeps its power or enable (it would otherwise hold
// the last frame, e.g. the brake light, through sleep or charging).
static void blank_leds() {
  const uint8_t zero[lp5569::CH_COUNT] = {};
  if (lp5569::set_pwm(zero)) {
    memset(s_frame, 0, sizeof(s_frame));
    LOGI(TAG, "LEDs blanked before power-off");
  } else {
    LOGW(TAG, "could not blank the LEDs over I2C before power-off");
  }
}

static bool power_on(uint32_t now) {
  digitalWrite(pins::LED_EN, HIGH);
  vTaskDelay(pdMS_TO_TICKS(cfg::LP5569_EN_TO_I2C_MS) + 1);  // bounded; yields
  const char *step = "?";
  if (!lp5569::start(s_current, &step)) {
    fault(now, step);
    return false;
  }
  s_frame_valid = false;
  s_last_check_ms = now;
  set_state(LIGHTS_ON);
  health::set_state(health::MOD_LIGHTS, health::ST_OK);
  LOGI(TAG, "LP5569 at 0x%02X running%s", cfg::LP5569_I2C_ADDR, hazard_latched() ? " (crash HAZARDS)" : "");
  return true;
}

// Button presses -> signal state. Runs every pass, lights on or off.
static void apply_inputs(const handlebar::Events &ev, uint32_t now) {
  const bool crash = hazard_latched();
  if (ev.press_hazard && rear_signals::press_hazard(now, crash)) {
    set_hazard_latched(false);
    LOGI(TAG, "crash hazards cleared with the hazard button");
  }
  if (ev.press_left) {
    (void)rear_signals::press_left(now, crash);
  }
  if (ev.press_right) {
    (void)rear_signals::press_right(now, crash);
  }
}

// The frame the lights should show right now (console overrides first).
static void wanted_frame(uint32_t now, bool braking, uint8_t out[lp5569::CH_COUNT]) {
  const LightsOverride ovr = lights_override();
  const rear_signals::Status st = rear_signals::frame(now, braking, hazard_latched(), out);
  if (st.hazard != s_snap.hazard || st.turn != s_snap.turn || st.brake != s_snap.brake) {
    if (st.turn != s_snap.turn || st.hazard != s_snap.hazard) {
      LOGI(TAG, "%s", st.hazard ? "hazards ON" : st.turn == 'L' ? "turn LEFT" : st.turn == 'R' ? "turn RIGHT" : "turn / hazards off");
    }
    s_snap.hazard = st.hazard;
    s_snap.turn = st.turn;
    s_snap.brake = st.brake;
    set_lights(s_snap);
  }
  if (ovr == OVR_NONE) {
    return;
  }
  memset(out, 0, lp5569::CH_COUNT);
  if (ovr == OVR_FULL) {
    memset(out, cfg::HAZARD_PWM, lp5569::CH_COUNT);
  } else if (ovr == OVR_CHANNEL) {
    out[lights_test_channel() % lp5569::CH_COUNT] = cfg::HAZARD_PWM;
  } else if (ovr == OVR_TAIL) {
    for (uint8_t ch : cfg::RED_CH) {
      out[ch] = cfg::TAIL_PWM;
    }
  } else if (ovr == OVR_HAZARD && ((now / cfg::HAZARD_HALF_PERIOD_MS) & 1u) == 0) {
    for (uint8_t i = 0; i < 3; i++) {
      out[cfg::LEFT_CH[i]] = cfg::HAZARD_PWM;
      out[cfg::RIGHT_CH[i]] = cfg::HAZARD_PWM;
    }
  }
}

static void pass(uint32_t now) {
  const handlebar::Events ev = handlebar::poll(now);
  apply_inputs(ev, now);
  if (shutdown_requested() != SHUT_NONE) {
    if (s_snap.state == LIGHTS_ON || digitalRead(pins::LED_EN) == HIGH) {
      if (s_snap.state == LIGHTS_ON) {
        blank_leds();
      }
      power_off(now);
      set_state(LIGHTS_OFF);
    }
    ack_shutdown(ACK_LIGHTS);
    return;
  }
  if (!loads_allowed_now()) {
    if (s_snap.state == LIGHTS_ON) {
      blank_leds();
      power_off(now);
      set_state(LIGHTS_OFF);
    }
    return;
  }
  if (s_snap.state != LIGHTS_ON) {
    // Retry a failed chip only after it has been off for a while.
    if (s_snap.state == LIGHTS_FAILED && (now - s_off_since_ms) < cfg::LIGHTS_RETRY_MS) {
      return;
    }
    if (!power_on(now)) {
      return;
    }
  }
  uint8_t frame[lp5569::CH_COUNT];
  wanted_frame(now, ev.braking, frame);
  if (!s_frame_valid || memcmp(frame, s_frame, sizeof(frame)) != 0) {
    if (lp5569::set_pwm(frame)) {
      memcpy(s_frame, frame, sizeof(frame));
      s_frame_valid = true;
      s_write_fails = 0;
    } else if (++s_write_fails >= WRITE_FAILS_TO_RESTART) {
      fault(now, "PWM writes failing");
      return;
    }
  }
  // A brown-out or ESD event can reset the chip with LED_EN still high; it
  // would then sit dark while every write still succeeds.
  if ((now - s_last_check_ms) >= CHECK_PERIOD_MS) {
    s_last_check_ms = now;
    if (!lp5569::still_enabled()) {
      fault(now, "chip no longer enabled (reset?)");
    }
  }
}

static void task(void *) {
#if FEATURE_WATCHDOG
  if (esp_task_wdt_add(nullptr) != ESP_OK) {
    health::error(health::MOD_LIGHTS, "could not join the task watchdog");
  }
#endif
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::LIGHTS_PERIOD_MS));
#if FEATURE_WATCHDOG
    esp_task_wdt_reset();
#endif
    health::beat(health::MOD_LIGHTS);
    pass(millis());
  }
}

bool begin() {
  pins::drive_low(pins::LED_EN);
  handlebar::begin();
  rear_signals::reset();
  for (uint8_t i = 0; i < 3; i++) {  // red and amber LEDs may need different currents
    s_current[cfg::RED_CH[i]] = cfg::RED_CURRENT;
    s_current[cfg::LEFT_CH[i]] = cfg::AMBER_CURRENT;
    s_current[cfg::RIGHT_CH[i]] = cfg::AMBER_CURRENT;
  }
  set_lights(s_snap);
  health::set_state(health::MOD_LIGHTS, health::ST_STARTING);
  expect_shutdown_ack(ACK_LIGHTS);
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "lights", cfg::LIGHTS_STACK_BYTES, nullptr, cfg::LIGHTS_PRIORITY, &handle,
                              cfg::LIGHTS_CORE) != pdPASS) {
    health::set_state(health::MOD_LIGHTS, health::ST_FAILED);
    health::error(health::MOD_LIGHTS, "task create failed");
    return false;  // power's shutdown sequence forces LED_EN low after the ack timeout
  }
  register_task("lights", handle);
  health::expect_heartbeat(health::MOD_LIGHTS, cfg::LIGHTS_STALE_MS);
  LOGI(TAG, "LED map: red %u %u %u, left %u %u %u, right %u %u %u%s", cfg::RED_CH[0],
       cfg::RED_CH[1], cfg::RED_CH[2], cfg::LEFT_CH[0], cfg::LEFT_CH[1], cfg::LEFT_CH[2], cfg::RIGHT_CH[0],
       cfg::RIGHT_CH[1], cfg::RIGHT_CH[2], hazard_latched() ? "; crash hazards LATCHED" : "");
  return true;
}

#else  // FEATURE_LIGHTS == 0

bool begin() {
  pins::drive_low(pins::LED_EN);
  handlebar::begin();  // pins defined; nothing reads them
  health::set_state(health::MOD_HANDLEBAR, health::ST_DISABLED);
  health::set_state(health::MOD_LIGHTS, health::ST_DISABLED);
  return false;
}

#endif

}  // namespace lights
