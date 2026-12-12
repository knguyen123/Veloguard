// =============================================================================
// app_state.h - the only way modules talk to each other
//
// Purpose : shared facts (latest-value snapshots) and events (queues), so no
//           module needs another module's header.
// Owns    : the snapshots, the event queues, the driver permission, the
//           forced-off latch, the shutdown handshake and the task list.
// Depends : config.h, pins.h, log.h.
// Failure : a full queue drops the newest event, counts it and returns false.
//           Nothing here can block: snapshots use a spinlock held for a short
//           copy, queues are used with zero wait on the sending side.
//
// DRIVER PERMISSION (priority 1). A DRV2605L EN pin may be high only while
// drivers_allowed_now() is true. That needs all of:
//   - the power task published "allowed" less than PERMISSION_MAX_AGE_MS ago
//     (so a dead power task turns the drivers off by itself),
//   - no shutdown request is pending, and
//   - nobody has called force_drivers_off() since boot.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace app_state {

bool begin();  // creates the queues; false if memory ran out

// ---- Driver permission ------------------------------------------------------
enum DenyReason : uint8_t {
  DENY_NONE = 0,        // allowed
  DENY_BOOT,            // nothing published yet
  DENY_NO_GAUGE,        // gauge missing or read failed (no cell, USB-only power)
  DENY_GAUGE_SETTLING,  // just booted; the gauge reading may be old
  DENY_LOW_VOLTAGE,     // VCELL below the cutoff
  DENY_CHARGING,        // VBUS_DET low
  DENY_SHUTDOWN,        // a shutdown request is pending
  DENY_STALE,           // permission older than PERMISSION_MAX_AGE_MS
  DENY_FORCED_OFF       // force_drivers_off() latch is set
};
const char *deny_name(DenyReason r);

void publish_permission(bool allowed, DenyReason why);  // power task only
bool drivers_allowed_now(DenyReason *why = nullptr);    // anyone; haptics calls it every pass

// Latch the drivers off until the next reset and drive both EN pins low right
// now, from whatever task calls it. Used when haptics did not confirm a
// shutdown in time, and for repeated watchdog resets.
void force_drivers_off(const char *who);
bool drivers_forced_off();

// ---- Battery snapshot (written by power) ------------------------------------
struct Battery {
  bool valid;         // false until the gauge has answered
  uint16_t vcell_mv;
  uint8_t soc_pct;
  bool charging;      // VBUS_DET low
  uint32_t stamp_ms;  // millis() of the reading
};
void set_battery(const Battery &b);
Battery get_battery();

// ---- Link snapshot (written by link) ----------------------------------------
enum LinkState : uint8_t { LINK_SEARCHING = 0, LINK_UP, LINK_LOST };
const char *link_state_name(LinkState s);
struct Link {
  LinkState state;
  bool ble_connected;
  uint32_t last_valid_rx_ms;
  uint32_t valid_commands;
  uint32_t ignored_bytes;
  uint32_t duplicates_dropped;
};
void set_link(const Link &l);
Link get_link();

// Bench test: when muted, the link task ignores Bluetooth and wired bytes
// (console-injected bytes still count), so "stop heartbeats" can be tested.
void set_link_muted(bool muted);
bool link_muted();

// ---- Haptics snapshot (written by haptics) ----------------------------------
struct Haptics {
  bool en_high;           // EN pins currently driven high
  uint8_t ready_mask;     // bit 0 right driver configured, bit 1 left
  uint8_t playing;        // PatternId, PAT_NONE when idle
  uint32_t played;
  uint32_t dropped_not_allowed;  // drivers off: dropped, never queued for later
  uint32_t dropped_priority;     // lower priority than the pattern playing
  uint32_t interrupted;          // replaced or cut short by another pattern
};
void set_haptics(const Haptics &h);
Haptics get_haptics();

// ---- Haptic commands (events to the haptics task) ---------------------------
// Pattern identifiers live here so link, power and console can ask for a
// pattern without including haptics headers. The pattern contents are in
// haptic_patterns.h and can change without touching this file.
enum PatternId : uint8_t {
  PAT_NONE = 0,
  PAT_ALERT_LEFT,
  PAT_ALERT_RIGHT,
  PAT_ALERT_BOTH,
  PAT_LINK_LOST,
  PAT_LOW_BATTERY,
  // PAT_ADVISORY,  // placeholder: pattern and command not designed yet
  // PAT_OVERHEAT,  // placeholder: pattern and command not designed yet
  PAT_COUNT
};
const char *pattern_name(uint8_t id);           // short console name, e.g. "left"
uint8_t pattern_from_name(const char *name);    // PAT_NONE if unknown

constexpr uint8_t MOTOR_RIGHT = 0;
constexpr uint8_t MOTOR_LEFT  = 1;
enum HapticCmdType : uint8_t { HCMD_PLAY = 0, HCMD_STOP, HCMD_CALIBRATE, HCMD_DUMP };
struct HapticCmd {
  HapticCmdType type;
  uint8_t arg;  // PatternId for PLAY; MOTOR_RIGHT / MOTOR_LEFT for CALIBRATE and DUMP
};
bool send_haptic_cmd(HapticCmdType type, uint8_t arg);  // zero wait
bool take_haptic_cmd(HapticCmd *out, TickType_t wait);  // haptics task only
inline bool request_pattern(PatternId id) { return send_haptic_cmd(HCMD_PLAY, id); }
uint32_t haptic_cmds_dropped();

// ---- Power commands (events to the power task, from the console) ------------
enum PowerCmd : uint8_t { PCMD_GAUGE_DUMP = 0, PCMD_OFF };
bool send_power_cmd(PowerCmd cmd);
bool take_power_cmd(PowerCmd *out);  // power task only, never waits

// ---- Received link bytes (events to the link task) --------------------------
enum LinkSource : uint8_t { SRC_BLE = 0, SRC_WIRED, SRC_CONSOLE };
struct LinkByte {
  uint8_t value;
  LinkSource source;
};
bool push_link_byte(uint8_t value, LinkSource source);  // zero wait; safe in callbacks
bool take_link_byte(LinkByte *out, TickType_t wait);    // link task only
uint32_t link_bytes_dropped();

// ---- Shutdown handshake -----------------------------------------------------
// power posts the request; haptics stops, sets standby, drops EN and
// acknowledges; link turns Bluetooth off and acknowledges. Each module that
// must acknowledge registers itself from its begin().
enum ShutdownReason : uint8_t { SHUT_NONE = 0, SHUT_CUTOFF, SHUT_CHARGING, SHUT_OFF, SHUT_INACTIVITY };
const char *shutdown_name(ShutdownReason r);
constexpr uint8_t ACK_HAPTICS = 0x01;
constexpr uint8_t ACK_LINK    = 0x02;
void expect_shutdown_ack(uint8_t ack_bit);  // called once by haptics::begin / vglink::begin
uint8_t expected_acks();
void request_shutdown(ShutdownReason r);    // power task only
ShutdownReason shutdown_requested();        // SHUT_NONE if no request
void ack_shutdown(uint8_t ack_bit);
bool shutdown_acked(uint8_t ack_bits);

// ---- Task list (for the console "tasks" command) ----------------------------
void register_task(const char *name, TaskHandle_t handle);
uint8_t task_count();
bool task_at(uint8_t i, const char **name, TaskHandle_t *handle);

}  // namespace app_state
