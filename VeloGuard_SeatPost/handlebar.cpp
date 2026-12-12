// =============================================================================
// handlebar.cpp - see handlebar.h for the module header
// =============================================================================
#include "handlebar.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"

namespace handlebar {

using namespace app_state;

#if FEATURE_HANDLEBAR

static const char *TAG = "hbar";

struct Line {
  uint8_t gpio;
  const char *name;
  uint32_t debounce_ms;
  bool is_button;
  bool pressed;       // debounced
  bool candidate;     // level waiting to be accepted
  uint32_t since_ms;  // when the candidate first appeared / when pressed began
  bool stuck;
};

// Same order as app_state::HbInput.
static Line s_lines[HB_COUNT] = {
  {pins::BRAKE_L, "left brake", cfg::BRAKE_DEBOUNCE_MS, false, false, false, 0, false},
  {pins::BUTTON_LEFT, "left button", cfg::BUTTON_DEBOUNCE_MS, true, false, false, 0, false},
  {pins::BUTTON_HZRD, "hazard button", cfg::BUTTON_DEBOUNCE_MS, true, false, false, 0, false},
  {pins::BUTTON_RIGHT, "right button", cfg::BUTTON_DEBOUNCE_MS, true, false, false, 0, false},
  {pins::BRAKE_R, "right brake", cfg::BRAKE_DEBOUNCE_MS, false, false, false, 0, false},
};
static Handlebar s_snap = {};
static bool s_was_braking = false;
static uint8_t s_prev_raw = 0;  // raw low mask on the previous pass, for edge counting

// Is a sensor connected to this brake line? (config.h BRAKE_L_FITTED / BRAKE_R_FITTED)
static bool brake_fitted(const Line &l) {
  return l.gpio == pins::BRAKE_L ? cfg::BRAKE_L_FITTED : cfg::BRAKE_R_FITTED;
}

void begin() {
  for (const Line &l : s_lines) {
    pinMode(l.gpio, INPUT);  // external pull-ups (10 kOhm buttons, 4.7 kOhm brakes)
  }
  for (const Line &l : s_lines) {
    if (!l.is_button && !brake_fitted(l)) {
      LOGW(TAG, "%s sensor marked NOT FITTED in config.h: this brake is ignored", l.name);
    }
  }
  set_handlebar(s_snap);
  health::set_state(health::MOD_HANDLEBAR, health::ST_OK);
}

// Is this line "active" (button pressed / brake engaged)? Buttons and, by
// default, brakes are active LOW. With cfg::BRAKE_ON_MAGNET_FAR the brake lines
// are inverted: the line reading HIGH (magnet away from the sensor) is braking.
static bool line_active(const Line &l) {
  if (!l.is_button && !brake_fitted(l)) {
    return false;  // no sensor connected: never counts as braking
  }
  const bool low = digitalRead(l.gpio) == LOW;
  return (!l.is_button && cfg::BRAKE_ON_MAGNET_FAR) ? !low : low;
}

// Debounce one line. Returns true on a new debounced press (or brake becoming active).
static bool update(Line &l, uint32_t now) {
  const bool active = line_active(l);
  if (active == l.pressed) {
    l.candidate = l.pressed;
  } else if (active != l.candidate) {
    l.candidate = active;  // first read of a new level
    l.since_ms = now;
  } else if ((now - l.since_ms) >= l.debounce_ms) {
    l.pressed = active;  // stable long enough
    l.since_ms = now;
    if (!active && l.stuck) {
      l.stuck = false;
      LOGI(TAG, "%s released again: back in use", l.name);
    }
    return active && !l.stuck;
  }
  if (l.is_button && l.pressed && !l.stuck && (now - l.since_ms) >= cfg::BUTTON_STUCK_MS) {
    l.stuck = true;
    health::error(health::MOD_HANDLEBAR, "%s held %lu s: ignored until released", l.name,
                  (unsigned long)(cfg::BUTTON_STUCK_MS / 1000));
  }
  return false;
}

Events poll(uint32_t now) {
  Events ev = {false, false, false, false};
  bool presses[HB_COUNT] = {};
  uint8_t raw = 0, pressed = 0, stuck = 0;
  for (uint8_t i = 0; i < HB_COUNT; i++) {
    presses[i] = update(s_lines[i], now);
    raw |= (digitalRead(s_lines[i].gpio) == LOW) ? (1u << i) : 0;
    pressed |= s_lines[i].pressed ? (1u << i) : 0;
    stuck |= s_lines[i].stuck ? (1u << i) : 0;
  }
  // Raw edge counter: shows whether a pin ever sees a low, even if debounce rejects it.
  const uint8_t fell = raw & (uint8_t)~s_prev_raw;
  s_prev_raw = raw;
  bool lows_changed = false;
  for (uint8_t i = 0; i < HB_COUNT; i++) {
    if (fell & (1u << i)) {
      s_snap.lows[i]++;
      lows_changed = true;
    }
  }
  // Console bench inputs.
  const uint8_t fake = take_fake_presses();
  for (uint8_t i = 0; i < HB_COUNT; i++) {
    presses[i] = presses[i] || (fake & (1u << i)) != 0;
    if (presses[i]) {
      s_snap.presses[i]++;
    }
  }
  const int8_t fb = fake_brake();
  ev.braking = (fb < 0) ? (s_lines[HB_BRAKE_L].pressed || s_lines[HB_BRAKE_R].pressed) : (fb == 1);
  ev.press_left = presses[HB_LEFT];
  ev.press_right = presses[HB_RIGHT];
  ev.press_hazard = presses[HB_HAZARD];

  if (ev.braking != s_was_braking) {
    LOGD(TAG, "brake %s", ev.braking ? "ON" : "off");
    s_was_braking = ev.braking;
  }
  health::set_state(health::MOD_HANDLEBAR, stuck ? health::ST_DEGRADED : health::ST_OK);
  if (raw != s_snap.raw_low_mask || pressed != s_snap.pressed_mask || stuck != s_snap.stuck_mask
      || lows_changed || ev.press_left || ev.press_right || ev.press_hazard) {
    s_snap.raw_low_mask = raw;
    s_snap.pressed_mask = pressed;
    s_snap.stuck_mask = stuck;
    set_handlebar(s_snap);
  }
  return ev;
}

#else  // FEATURE_HANDLEBAR == 0: lines ignored, nothing pressed

void begin() {
  for (uint8_t pin : pins::HANDLEBAR_PINS) {
    pinMode(pin, INPUT);
  }
  health::set_state(health::MOD_HANDLEBAR, health::ST_DISABLED);
}

Events poll(uint32_t) {
  (void)take_fake_presses();
  Events ev = {fake_brake() == 1, false, false, false};
  return ev;
}

#endif

}  // namespace handlebar
