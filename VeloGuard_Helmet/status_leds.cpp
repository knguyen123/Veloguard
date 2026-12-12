// =============================================================================
// status_leds.cpp - see status_leds.h for the module header
// =============================================================================
#include "status_leds.h"
#include "config.h"
#include "pins.h"

namespace status_leds {

static Show s_show = SHOW_NONE;
static uint32_t s_show_start_ms = 0;

static void set(bool green1, bool green2, bool red) {
  digitalWrite(pins::BATT_LED_1, green1 ? HIGH : LOW);
  digitalWrite(pins::BATT_LED_2, green2 ? HIGH : LOW);
  digitalWrite(pins::STATUS_LED, red ? HIGH : LOW);
}

void begin() {
  pinMode(pins::BATT_LED_1, OUTPUT);
  pinMode(pins::BATT_LED_2, OUTPUT);
  pinMode(pins::STATUS_LED, OUTPUT);
  set(false, false, false);
}

void all_off() {
  s_show = SHOW_NONE;
  set(false, false, false);
}

static uint32_t show_length_ms(Show s) {
  switch (s) {
    case SHOW_BOOT:   return 3 * cfg::LED_BOOT_STEP_MS + cfg::LED_LEVEL_SHOW_MS;
    case SHOW_LEVEL:  return cfg::LED_LEVEL_SHOW_MS;
    case SHOW_CUTOFF: return cfg::LED_CUTOFF_SHOW_MS;
    default:          return 0;
  }
}

void start_show(Show show, uint32_t now_ms) {
  s_show = show;
  s_show_start_ms = now_ms;
}

bool show_active(uint32_t now_ms) {
  return s_show != SHOW_NONE && (now_ms - s_show_start_ms) < show_length_ms(s_show);
}

// Battery level (design brief): above 50 % both green, 15-50 % one green,
// below 15 % red steady. No reading yet = red steady (cannot vouch for it).
static void show_level(const Inputs &in) {
  if (!in.battery_valid || in.soc_pct < cfg::LOW_BATT_PCT) {
    set(false, false, true);
  } else if (in.soc_pct > cfg::HALF_BATT_PCT) {
    set(true, true, false);
  } else {
    set(true, false, false);
  }
}

void update(uint32_t now_ms, const Inputs &in) {
  if (in.dark) {
    set(false, false, false);
    return;
  }
  if (show_active(now_ms)) {
    const uint32_t t = now_ms - s_show_start_ms;
    switch (s_show) {
      case SHOW_BOOT:  // greens light in sequence, a short gap, then the level
        if (t < cfg::LED_BOOT_STEP_MS) {
          set(true, false, false);
        } else if (t < 2 * cfg::LED_BOOT_STEP_MS) {
          set(true, true, false);
        } else if (t < 3 * cfg::LED_BOOT_STEP_MS) {
          set(false, false, false);
        } else {
          show_level(in);
        }
        return;
      case SHOW_LEVEL:
        show_level(in);
        return;
      case SHOW_CUTOFF:  // red fast flash
        set(false, false, ((t / cfg::LED_FAST_FLASH_HALF_MS) & 1u) == 0);
        return;
      default:
        break;
    }
  }
  s_show = SHOW_NONE;

  if (in.fault_code > 0) {  // N red blinks, then a pause, every 3 s
    const uint32_t t = now_ms % cfg::LED_FAULT_PERIOD_MS;
    const uint32_t blink = t / cfg::LED_FAULT_BLINK_STEP_MS;
    const bool on = blink < in.fault_code && (t % cfg::LED_FAULT_BLINK_STEP_MS) < cfg::LED_FAULT_BLINK_ON_MS;
    set(false, false, on);
    return;
  }
  if (in.link_enabled && in.link != app_state::LINK_UP) {  // searching or lost: red 1 Hz
    set(false, false, ((now_ms / cfg::LED_LINK_BLINK_HALF_MS) & 1u) == 0);
    return;
  }
  const uint32_t slow = now_ms % cfg::LED_SLOW_PERIOD_MS;
  if (in.low_battery) {  // red double blink every 5 s
    const bool on = slow < cfg::LED_SHORT_ON_MS
                    || (slow >= 2 * cfg::LED_SHORT_ON_MS && slow < 3 * cfg::LED_SHORT_ON_MS);
    set(false, false, on);
    return;
  }
  set(slow < cfg::LED_SHORT_ON_MS, false, false);  // all fine: one short green blip every 5 s
}

}  // namespace status_leds
