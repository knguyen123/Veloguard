// =============================================================================
// health.cpp - see health.h for the module header
// =============================================================================
#include "health.h"
#include "config.h"
#include "log.h"
#include <stdarg.h>

namespace health {

struct Slot {
  volatile State state;
  volatile uint32_t last_beat_ms;
  uint32_t stale_after_ms;  // 0 = no heartbeat expected (module has no task)
  bool stale;               // written by the supervisor only
  uint32_t error_count;
  uint32_t last_error_ms;
  char last_error[cfg::HEALTH_ERROR_TEXT_MAX];
};

static Slot s_slot[MOD_COUNT];
// Spinlock, not a mutex: the protected sections are a few instructions or one
// short string copy, so no task can ever wait here.
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static const char *TAG = "health";

static const char *const MODULE_NAMES[MOD_COUNT] = {
  "radar", "lights", "hbar", "power", "gauge", "link", "ble", "wired", "i2c", "superv", "console"
};
static const char *const STATE_NAMES[] = {"DISABLED", "STARTING", "OK", "DEGRADED", "FAILED"};

const char *module_name(Module m) {
  return (m < MOD_COUNT) ? MODULE_NAMES[m] : "?";
}

const char *state_name(State s) {
  return (s <= ST_FAILED) ? STATE_NAMES[s] : "?";
}

void begin() {
  portENTER_CRITICAL(&s_mux);
  memset(s_slot, 0, sizeof(s_slot));  // state 0 = ST_DISABLED
  portEXIT_CRITICAL(&s_mux);
}

void set_state(Module m, State s) {
  if (m >= MOD_COUNT) {
    return;
  }
  const State old = s_slot[m].state;
  s_slot[m].state = s;  // single byte write: atomic
  if (old != s) {
    LOGI(TAG, "%s: %s -> %s", module_name(m), state_name(old), state_name(s));
  }
}

void beat(Module m) {
  if (m < MOD_COUNT) {
    s_slot[m].last_beat_ms = millis();  // single 32-bit write: atomic
  }
}

void error(Module m, const char *fmt, ...) {
  if (m >= MOD_COUNT) {
    return;
  }
  char text[cfg::HEALTH_ERROR_TEXT_MAX];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(text, sizeof(text), fmt, ap);  // format outside the lock
  va_end(ap);
  const uint32_t now = millis();
  portENTER_CRITICAL(&s_mux);
  s_slot[m].error_count++;
  s_slot[m].last_error_ms = now;
  memcpy(s_slot[m].last_error, text, sizeof(text));
  portEXIT_CRITICAL(&s_mux);
  LOGE(module_name(m), "%s", text);
}

void expect_heartbeat(Module m, uint32_t stale_after_ms) {
  if (m < MOD_COUNT) {
    s_slot[m].last_beat_ms = millis();  // start the clock now, not at boot
    s_slot[m].stale_after_ms = stale_after_ms;
  }
}

State effective_state(Module m) {
  if (m >= MOD_COUNT) {
    return ST_FAILED;
  }
  return s_slot[m].stale ? ST_FAILED : s_slot[m].state;
}

uint32_t error_count(Module m) {
  return (m < MOD_COUNT) ? s_slot[m].error_count : 0;
}

void check_heartbeats(uint32_t now_ms) {
  for (uint8_t i = 0; i < MOD_COUNT; i++) {
    Slot &s = s_slot[i];
    if (s.stale_after_ms == 0 || s.state == ST_DISABLED) {
      continue;
    }
    const uint32_t age = now_ms - s.last_beat_ms;
    const bool stale = age > s.stale_after_ms;
    if (stale && !s.stale) {
      s.stale = true;
      error((Module)i, "heartbeat stale (%lu ms)", (unsigned long)age);
    } else if (!stale && s.stale) {
      s.stale = false;
      LOGI(TAG, "%s: heartbeat back", module_name((Module)i));
    }
  }
}

void log_table() {
  const uint32_t now = millis();
  for (uint8_t i = 0; i < MOD_COUNT; i++) {
    char text[cfg::HEALTH_ERROR_TEXT_MAX];
    portENTER_CRITICAL(&s_mux);
    const uint32_t errors = s_slot[i].error_count;
    memcpy(text, s_slot[i].last_error, sizeof(text));
    portEXIT_CRITICAL(&s_mux);
    const Slot &s = s_slot[i];
    char beat[16] = "-";  // "-" = this module has no task to beat
    if (s.stale_after_ms != 0) {
      snprintf(beat, sizeof(beat), "%lums", (unsigned long)(now - s.last_beat_ms));
    }
    LOGI(TAG, "%-7s %-8s beat=%-7s errors=%lu last=\"%s\"", module_name((Module)i),
         state_name(effective_state((Module)i)), beat, (unsigned long)errors, text);
  }
}

void summary(char *buf, size_t buf_len) {
  size_t used = 0;
  buf[0] = '\0';
  for (uint8_t i = 0; i < MOD_COUNT && used < buf_len; i++) {
    // Three letters per state keep all ten modules on one log line.
    const int n = snprintf(buf + used, buf_len - used, "%s=%.3s ", module_name((Module)i),
                           state_name(effective_state((Module)i)));
    if (n <= 0) {
      break;
    }
    used += (size_t)n;
  }
}

}  // namespace health
