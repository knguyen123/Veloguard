// =============================================================================
// app_state.cpp - see app_state.h for the module header
// =============================================================================
#include "app_state.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include <atomic>

namespace app_state {

static const char *TAG = "state";

// Spinlock for the snapshots: held only for a struct copy, so nobody waits.
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

struct Permission {
  bool allowed;
  DenyReason why;
  uint32_t stamp_ms;
};
static Permission s_perm = {false, DENY_BOOT, 0};
static Battery s_battery = {};
static Link s_link = {};
static Haptics s_haptics = {};

static std::atomic<bool> s_forced_off{false};
static std::atomic<bool> s_link_muted{false};
static std::atomic<uint8_t> s_shutdown{SHUT_NONE};
static std::atomic<uint8_t> s_acks{0};
static std::atomic<uint8_t> s_expected_acks{0};
static std::atomic<uint32_t> s_haptic_dropped{0};
static std::atomic<uint32_t> s_link_dropped{0};

static QueueHandle_t s_haptic_q = nullptr;
static QueueHandle_t s_power_q = nullptr;
static QueueHandle_t s_link_q = nullptr;

static const uint8_t MAX_TASKS = 4;
static const char *s_task_name[MAX_TASKS];
static TaskHandle_t s_task_handle[MAX_TASKS];
static uint8_t s_task_count = 0;

bool begin() {
  s_haptic_q = xQueueCreate(cfg::HAPTIC_CMD_QUEUE_DEPTH, sizeof(HapticCmd));
  s_power_q = xQueueCreate(cfg::POWER_CMD_QUEUE_DEPTH, sizeof(PowerCmd));
  s_link_q = xQueueCreate(cfg::LINK_BYTE_QUEUE_DEPTH, sizeof(LinkByte));
  return s_haptic_q != nullptr && s_power_q != nullptr && s_link_q != nullptr;
}

// ---- Names ------------------------------------------------------------------
const char *deny_name(DenyReason r) {
  static const char *const NAMES[] = {"ALLOWED", "BOOT", "NO_GAUGE", "GAUGE_SETTLING", "LOW_VOLTAGE",
                                      "CHARGING", "SHUTDOWN", "STALE", "FORCED_OFF"};
  return (r <= DENY_FORCED_OFF) ? NAMES[r] : "?";
}

const char *link_state_name(LinkState s) {
  static const char *const NAMES[] = {"SEARCHING", "UP", "LOST"};
  return (s <= LINK_LOST) ? NAMES[s] : "?";
}

const char *shutdown_name(ShutdownReason r) {
  static const char *const NAMES[] = {"none", "cutoff", "charging", "off", "inactivity"};
  return (r <= SHUT_INACTIVITY) ? NAMES[r] : "?";
}

static const char *const PATTERN_NAMES[PAT_COUNT] = {"none", "left", "right", "both", "lost", "lowbatt"};

const char *pattern_name(uint8_t id) {
  return (id < PAT_COUNT) ? PATTERN_NAMES[id] : "?";
}

uint8_t pattern_from_name(const char *name) {
  for (uint8_t i = 1; i < PAT_COUNT; i++) {
    if (strcmp(name, PATTERN_NAMES[i]) == 0) {
      return i;
    }
  }
  return PAT_NONE;
}

// ---- Driver permission ------------------------------------------------------
void publish_permission(bool allowed, DenyReason why) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&s_mux);
  s_perm.allowed = allowed;
  s_perm.why = allowed ? DENY_NONE : why;
  s_perm.stamp_ms = now;
  portEXIT_CRITICAL(&s_mux);
}

bool drivers_allowed_now(DenyReason *why) {
  DenyReason reason = DENY_NONE;
  if (s_forced_off.load()) {
    reason = DENY_FORCED_OFF;
  } else if (s_shutdown.load() != SHUT_NONE) {
    reason = DENY_SHUTDOWN;
  } else {
    portENTER_CRITICAL(&s_mux);
    const Permission p = s_perm;
    portEXIT_CRITICAL(&s_mux);
    if (!p.allowed) {
      reason = p.why;
    } else if ((millis() - p.stamp_ms) > cfg::PERMISSION_MAX_AGE_MS) {
      reason = DENY_STALE;  // the power task stopped vouching for the cell
    }
  }
  if (why != nullptr) {
    *why = reason;
  }
  return reason == DENY_NONE;
}

void force_drivers_off(const char *who) {
  const bool first = !s_forced_off.exchange(true);  // latch before touching the pins
  pins::en_pins_drive_low();
  if (first) {
    LOGE(TAG, "drivers FORCED OFF until reset (by %s)", who);
  }
}

bool drivers_forced_off() {
  return s_forced_off.load();
}

// ---- Snapshots --------------------------------------------------------------
// One template keeps the three copy-under-lock pairs identical.
template <typename T>
static void put(T &dst, const T &src) {
  portENTER_CRITICAL(&s_mux);
  dst = src;
  portEXIT_CRITICAL(&s_mux);
}
template <typename T>
static T get(const T &src) {
  portENTER_CRITICAL(&s_mux);
  const T copy = src;
  portEXIT_CRITICAL(&s_mux);
  return copy;
}

void set_battery(const Battery &b) { put(s_battery, b); }
Battery get_battery() { return get(s_battery); }
void set_link(const Link &l) { put(s_link, l); }
Link get_link() { return get(s_link); }
void set_haptics(const Haptics &h) { put(s_haptics, h); }
Haptics get_haptics() { return get(s_haptics); }

void set_link_muted(bool muted) { s_link_muted.store(muted); }
bool link_muted() { return s_link_muted.load(); }

// ---- Queues -----------------------------------------------------------------
bool send_haptic_cmd(HapticCmdType type, uint8_t arg) {
  const HapticCmd cmd = {type, arg};
  if (s_haptic_q == nullptr || xQueueSend(s_haptic_q, &cmd, 0) != pdTRUE) {
    s_haptic_dropped.fetch_add(1);  // an alert that cannot be queued is dropped, never delayed
    return false;
  }
  return true;
}

bool take_haptic_cmd(HapticCmd *out, TickType_t wait) {
  return s_haptic_q != nullptr && xQueueReceive(s_haptic_q, out, wait) == pdTRUE;
}

uint32_t haptic_cmds_dropped() {
  return s_haptic_dropped.load();
}

bool send_power_cmd(PowerCmd cmd) {
  return s_power_q != nullptr && xQueueSend(s_power_q, &cmd, 0) == pdTRUE;
}

bool take_power_cmd(PowerCmd *out) {
  return s_power_q != nullptr && xQueueReceive(s_power_q, out, 0) == pdTRUE;
}

bool push_link_byte(uint8_t value, LinkSource source) {
  const LinkByte b = {value, source};
  BaseType_t ok = pdFALSE;
  if (s_link_q != nullptr) {
    if (xPortInIsrContext()) {
      BaseType_t woken = pdFALSE;
      ok = xQueueSendFromISR(s_link_q, &b, &woken);
      portYIELD_FROM_ISR(woken);
    } else {
      ok = xQueueSend(s_link_q, &b, 0);
    }
  }
  if (ok != pdTRUE) {
    s_link_dropped.fetch_add(1);
    return false;
  }
  return true;
}

bool take_link_byte(LinkByte *out, TickType_t wait) {
  return s_link_q != nullptr && xQueueReceive(s_link_q, out, wait) == pdTRUE;
}

uint32_t link_bytes_dropped() {
  return s_link_dropped.load();
}

// ---- Shutdown handshake -----------------------------------------------------
void expect_shutdown_ack(uint8_t ack_bit) { s_expected_acks.fetch_or(ack_bit); }
uint8_t expected_acks() { return s_expected_acks.load(); }

void request_shutdown(ShutdownReason r) {
  s_acks.store(0);
  s_shutdown.store(r);  // from here drivers_allowed_now() is false for everyone
}

ShutdownReason shutdown_requested() { return (ShutdownReason)s_shutdown.load(); }
void ack_shutdown(uint8_t ack_bit) { s_acks.fetch_or(ack_bit); }
bool shutdown_acked(uint8_t ack_bits) { return (s_acks.load() & ack_bits) == ack_bits; }

// ---- Task list (written in setup() only, read by the console) ---------------
void register_task(const char *name, TaskHandle_t handle) {
  if (s_task_count < MAX_TASKS) {
    s_task_name[s_task_count] = name;
    s_task_handle[s_task_count] = handle;
    s_task_count++;
  }
}

uint8_t task_count() { return s_task_count; }

bool task_at(uint8_t i, const char **name, TaskHandle_t *handle) {
  if (i >= s_task_count) {
    return false;
  }
  *name = s_task_name[i];
  *handle = s_task_handle[i];
  return true;
}

}  // namespace app_state
