// =============================================================================
// rear_signals.cpp - see rear_signals.h for the module header
// =============================================================================
#include "rear_signals.h"
#include "config.h"
#include <string.h>

namespace rear_signals {

static char s_turn = 0;              // 0, 'L', 'R'
static uint32_t s_turn_start_ms = 0;  // blink phase starts here (first blink is on)
static uint32_t s_last_press_ms = 0;  // timeout counts from here
static bool s_hazard_button = false;
static bool s_hazard_was_on = false;
static uint32_t s_hazard_start_ms = 0;

void reset() {
  s_turn = 0;
  s_hazard_button = false;
  s_hazard_was_on = false;
}

static bool press_turn(char side, uint32_t now, bool crash_hazard) {
  if (s_hazard_button || crash_hazard) {
    return false;  // ignored during hazards
  }
  if (s_turn == side) {
    s_turn = 0;  // same side again: cancel
  } else {
    s_turn = side;  // start, or switch sides
    s_turn_start_ms = now;
  }
  s_last_press_ms = now;
  return false;
}

bool press_left(uint32_t now, bool crash_hazard) { return press_turn('L', now, crash_hazard); }
bool press_right(uint32_t now, bool crash_hazard) { return press_turn('R', now, crash_hazard); }

bool press_hazard(uint32_t now, bool crash_hazard) {
  (void)now;
  s_turn = 0;  // hazards override a turn signal, and none resumes afterwards
  if (s_hazard_button || crash_hazard) {
    s_hazard_button = false;
    return crash_hazard;  // the caller clears the crash latch
  }
  s_hazard_button = true;
  return false;
}

static void set_group(uint8_t out[CHANNELS], const uint8_t ch[3], uint8_t pwm) {
  for (uint8_t i = 0; i < 3; i++) {
    out[ch[i]] = pwm;
  }
}

Status frame(uint32_t now, bool braking, bool crash_hazard, uint8_t out[CHANNELS]) {
  memset(out, 0, CHANNELS);
  set_group(out, cfg::RED_CH, braking ? cfg::BRAKE_PWM : cfg::TAIL_PWM);

  if (s_turn != 0 && (now - s_last_press_ms) >= cfg::TURN_TIMEOUT_MS) {
    s_turn = 0;  // auto-cancel
  }
  const bool hazard = s_hazard_button || crash_hazard;
  if (hazard && !s_hazard_was_on) {
    s_hazard_start_ms = now;  // every flash sequence starts with the LEDs on
  }
  s_hazard_was_on = hazard;

  if (hazard) {
    if ((((now - s_hazard_start_ms) / cfg::HAZARD_HALF_PERIOD_MS) & 1u) == 0) {
      set_group(out, cfg::LEFT_CH, cfg::HAZARD_PWM);
      set_group(out, cfg::RIGHT_CH, cfg::HAZARD_PWM);
    }
  } else if (s_turn != 0) {
    // All three of that side together: on for TURN_ON_MS, then dark.
    if (((now - s_turn_start_ms) % cfg::TURN_PERIOD_MS) < cfg::TURN_ON_MS) {
      set_group(out, (s_turn == 'L') ? cfg::LEFT_CH : cfg::RIGHT_CH, cfg::TURN_PWM);
    }
  }
  const Status st = {hazard ? (char)0 : s_turn, hazard, braking};
  return st;
}

}  // namespace rear_signals
