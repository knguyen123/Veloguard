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
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;  // held only for a struct copy

struct Permission {
  bool allowed;
  DenyReason why;
  uint32_t stamp_ms;
};
static Permission s_perm = {false, DENY_BOOT, 0};
static Battery s_battery = {};
static Radar s_radar = {};
static Lights s_lights = {};
static Link s_link = {};
static Handlebar s_handlebar = {};
static std::atomic<uint8_t> s_test_channel{0};
static std::atomic<uint8_t> s_fake_presses{0};
static std::atomic<int8_t> s_fake_brake{-1};

static std::atomic<bool> s_forced_off{false};
static std::atomic<bool> s_hazard{false};
static std::atomic<bool> s_radar_verbose{false};
static std::atomic<bool> s_hb_paused{false};
static std::atomic<uint8_t> s_override{OVR_NONE};
static std::atomic<uint8_t> s_shutdown{SHUT_NONE};
static std::atomic<uint8_t> s_acks{0};
static std::atomic<uint8_t> s_expected_acks{0};
static std::atomic<uint32_t> s_alerts_dropped{0};

static QueueHandle_t s_alert_q = nullptr;
static QueueHandle_t s_power_q = nullptr;

static const uint8_t MAX_TASKS = 6;
static const char *s_task_name[MAX_TASKS];
static TaskHandle_t s_task_handle[MAX_TASKS];
static uint8_t s_task_count = 0;

bool begin() {
  s_alert_q = xQueueCreate(cfg::ALERT_QUEUE_DEPTH, sizeof(char));
  s_power_q = xQueueCreate(cfg::POWER_CMD_QUEUE_DEPTH, sizeof(PowerCmd));
  return s_alert_q != nullptr && s_power_q != nullptr;
}

// ---- Names ------------------------------------------------------------------
const char *deny_name(DenyReason r) {
  static const char *const N[] = {"ALLOWED", "BOOT", "NO_GAUGE", "GAUGE_SETTLING", "LOW_VOLTAGE",
                                  "CHARGING", "SHUTDOWN", "STALE", "FORCED_OFF"};
  return (r <= DENY_FORCED_OFF) ? N[r] : "?";
}
const char *radar_state_name(RadarState s) {
  static const char *const N[] = {"OFF", "STARTING", "RUNNING", "FAILED"};
  return (s <= RADAR_FAILED) ? N[s] : "?";
}
const char *ble_state_name(BleState s) {
  static const char *const N[] = {"OFF", "SCANNING", "CONNECTING", "CONNECTED"};
  return (s <= BLE_CONNECTED) ? N[s] : "?";
}
const char *shutdown_name(ShutdownReason r) {
  static const char *const N[] = {"none", "cutoff", "charging", "off", "inactivity"};
  return (r <= SHUT_INACTIVITY) ? N[r] : "?";
}

// ---- Load permission ----------------------------------------------------------
void publish_permission(bool allowed, DenyReason why) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&s_mux);
  s_perm.allowed = allowed;
  s_perm.why = allowed ? DENY_NONE : why;
  s_perm.stamp_ms = now;
  portEXIT_CRITICAL(&s_mux);
}

bool loads_allowed_now(DenyReason *why) {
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

void force_loads_off(const char *who) {
  const bool first = !s_forced_off.exchange(true);
  pins::loads_drive_low();
  if (first) {
    LOGE(TAG, "radar and lights FORCED OFF until reset (by %s)", who);
  }
}

bool loads_forced_off() { return s_forced_off.load(); }
void set_hazard_latched(bool on) { s_hazard.store(on); }
bool hazard_latched() { return s_hazard.load(); }

// ---- Snapshots ------------------------------------------------------------------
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
void set_radar(const Radar &r) { put(s_radar, r); }
Radar get_radar() { return get(s_radar); }
void set_lights(const Lights &l) { put(s_lights, l); }
Lights get_lights() { return get(s_lights); }
void set_link(const Link &l) { put(s_link, l); }
Link get_link() { return get(s_link); }

void set_radar_verbose(bool on) { s_radar_verbose.store(on); }
bool radar_verbose() { return s_radar_verbose.load(); }
void set_lights_override(LightsOverride o) { s_override.store(o); }
LightsOverride lights_override() { return (LightsOverride)s_override.load(); }
void set_lights_test_channel(uint8_t ch) { s_test_channel.store(ch); }
uint8_t lights_test_channel() { return s_test_channel.load(); }
void set_handlebar(const Handlebar &h) { put(s_handlebar, h); }
Handlebar get_handlebar() { return get(s_handlebar); }
void fake_press(HbInput button) { s_fake_presses.fetch_or((uint8_t)(1u << button)); }
uint8_t take_fake_presses() { return s_fake_presses.exchange(0); }
void set_fake_brake(int8_t mode) { s_fake_brake.store(mode); }
int8_t fake_brake() { return s_fake_brake.load(); }
void set_heartbeats_paused(bool paused) { s_hb_paused.store(paused); }
bool heartbeats_paused() { return s_hb_paused.load(); }

// ---- Queues ---------------------------------------------------------------------
bool send_alert(char command) {
  if (s_alert_q == nullptr || xQueueSend(s_alert_q, &command, 0) != pdTRUE) {
    s_alerts_dropped.fetch_add(1);
    return false;
  }
  return true;
}
bool take_alert(char *command) {
  return s_alert_q != nullptr && xQueueReceive(s_alert_q, command, 0) == pdTRUE;
}
uint32_t alerts_dropped() { return s_alerts_dropped.load(); }

bool send_power_cmd(PowerCmd cmd) {
  return s_power_q != nullptr && xQueueSend(s_power_q, &cmd, 0) == pdTRUE;
}
bool take_power_cmd(PowerCmd *out) {
  return s_power_q != nullptr && xQueueReceive(s_power_q, out, 0) == pdTRUE;
}

// ---- Shutdown handshake ---------------------------------------------------------
void expect_shutdown_ack(uint8_t ack_bit) { s_expected_acks.fetch_or(ack_bit); }
uint8_t expected_acks() { return s_expected_acks.load(); }
void request_shutdown(ShutdownReason r) {
  s_acks.store(0);
  s_shutdown.store(r);  // from here loads_allowed_now() is false for everyone
}
ShutdownReason shutdown_requested() { return (ShutdownReason)s_shutdown.load(); }
void ack_shutdown(uint8_t ack_bit) { s_acks.fetch_or(ack_bit); }
bool shutdown_acked(uint8_t ack_bits) { return (s_acks.load() & ack_bits) == ack_bits; }

// ---- Task list (written in setup() only) ----------------------------------------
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
