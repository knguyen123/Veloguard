// =============================================================================
// app_state.h - the only way modules talk to each other
//
// Purpose : shared facts (latest-value snapshots) and events (queues), so no
//           module needs another module's header.
// Owns    : the snapshots, the alert and power-command queues, the load
//           permission, the forced-off latch, the hazard latch, the shutdown
//           handshake and the task list.
// Depends : config.h, pins.h, log.h.
// Failure : a full queue drops the newest event, counts it and returns false.
//           Nothing here can block.
//
// LOAD PERMISSION. The radar (RADAR_EN) and the LED driver (LED_EN) may be on
// only while loads_allowed_now() is true: the power task published "allowed"
// less than PERMISSION_MAX_AGE_MS ago (fresh gauge reading at or above the
// cutoff, no charger), no shutdown is pending, and nobody forced them off.
// Why: below about 3.2 V the radar stops working (K-MD7 ds) and the LP5569's
// logic pins should stay at or below VIN (brake-lights.md 3).
// =============================================================================
#pragma once
#include <Arduino.h>

namespace app_state {

bool begin();

// ---- Load permission ----------------------------------------------------------
enum DenyReason : uint8_t {
  DENY_NONE = 0, DENY_BOOT, DENY_NO_GAUGE, DENY_GAUGE_SETTLING, DENY_LOW_VOLTAGE,
  DENY_CHARGING, DENY_SHUTDOWN, DENY_STALE, DENY_FORCED_OFF
};
const char *deny_name(DenyReason r);
void publish_permission(bool allowed, DenyReason why);  // power task only
bool loads_allowed_now(DenyReason *why = nullptr);      // radar and lights check it every pass
void force_loads_off(const char *who);                  // latch until reset; drives the enables low now
bool loads_forced_off();

// ---- Hazard latch: set at boot after a watchdog reset or crash --------------
// seatpost-board.md 9: "after a watchdog reset, boot into hazards + tail light".
void set_hazard_latched(bool on);
bool hazard_latched();

// ---- Battery snapshot (power) -------------------------------------------------
struct Battery {
  bool valid;
  uint16_t vcell_mv;
  uint8_t soc_pct;
  bool charging;
  uint32_t stamp_ms;
};
void set_battery(const Battery &b);
Battery get_battery();

// ---- Radar snapshot (radar) ---------------------------------------------------
enum RadarState : uint8_t { RADAR_OFF = 0, RADAR_STARTING, RADAR_RUNNING, RADAR_FAILED };
const char *radar_state_name(RadarState s);
struct Radar {
  RadarState state;
  char version[20];        // VERS string, e.g. "K-MD7_APP-RFB-0002"
  uint32_t frames;         // DONE messages received
  uint8_t targets;         // radar targets in the last frame
  uint8_t vehicles;        // vehicles the tracker follows (targets merged)
  uint16_t threat_dist_m;  // nearest current threat, 0 = none
  char urgent;             // urgent alert running now ('L' 'R' 'B'), 0 = none
  char last_alert;         // last command sent, 0 = none
  uint32_t alerts_sent;
  uint32_t parse_errors;
  uint32_t restarts;
  bool detection_pin;
};
void set_radar(const Radar &r);
Radar get_radar();
void set_radar_verbose(bool on);  // console: log every tracked target
bool radar_verbose();

// ---- Lights snapshot (lights) -------------------------------------------------
enum LightsState : uint8_t { LIGHTS_OFF = 0, LIGHTS_ON, LIGHTS_FAILED };
enum LightsOverride : uint8_t { OVR_NONE = 0, OVR_OFF, OVR_TAIL, OVR_HAZARD, OVR_FULL, OVR_CHANNEL };
struct Lights {
  LightsState state;
  bool hazard;       // ambers flashing as hazards (button or crash latch)
  char turn;         // 0, 'L' or 'R': turn signal running
  bool brake;        // reds at brake brightness
  uint32_t init_failures;
};
void set_lights(const Lights &l);
Lights get_lights();
void set_lights_override(LightsOverride o);  // console bench test
LightsOverride lights_override();
void set_lights_test_channel(uint8_t ch);    // OVR_CHANNEL: the one LP5569 output lit
uint8_t lights_test_channel();

// ---- Handlebar snapshot (lights task, via handlebar.cpp) -----------------------
enum HbInput : uint8_t { HB_BRAKE_L = 0, HB_LEFT, HB_HAZARD, HB_RIGHT, HB_BRAKE_R, HB_COUNT };
struct Handlebar {
  uint8_t raw_low_mask;     // bit per HbInput: line reads low right now
  uint8_t pressed_mask;     // bit per HbInput: debounced "pressed / braking"
  uint8_t stuck_mask;       // buttons held longer than BUTTON_STUCK_MS (ignored)
  uint32_t presses[HB_COUNT];
  uint32_t lows[HB_COUNT];  // raw high->low edges seen per line (10 ms sampling, no debounce)
};
void set_handlebar(const Handlebar &h);
Handlebar get_handlebar();
// Console bench inputs, as if from the handlebar (consumed by handlebar.cpp).
void fake_press(HbInput button);   // one press of HB_LEFT, HB_RIGHT or HB_HAZARD
uint8_t take_fake_presses();       // bit mask, cleared on read
void set_fake_brake(int8_t mode);  // -1 = real inputs, 0 = released, 1 = braking
int8_t fake_brake();

// ---- Link snapshot (link) -----------------------------------------------------
enum BleState : uint8_t { BLE_OFF = 0, BLE_SCANNING, BLE_CONNECTING, BLE_CONNECTED };
const char *ble_state_name(BleState s);
struct Link {
  BleState ble;
  uint32_t connections;
  uint32_t heartbeats_sent;
  uint32_t alerts_sent;
  uint32_t ble_tx_dropped;
  char last_sent;
};
void set_link(const Link &l);
Link get_link();
void set_heartbeats_paused(bool paused);  // console: test the helmet's link-loss alarm
bool heartbeats_paused();

// ---- Alerts: radar (or console) -> link ---------------------------------------
bool send_alert(char command);    // 'L', 'R' or 'B' (link_protocol.h); zero wait
bool take_alert(char *command);   // link task only, never waits
uint32_t alerts_dropped();

// ---- Power commands (console -> power) ----------------------------------------
enum PowerCmd : uint8_t { PCMD_GAUGE_DUMP = 0, PCMD_OFF };
bool send_power_cmd(PowerCmd cmd);
bool take_power_cmd(PowerCmd *out);

// ---- Shutdown handshake ---------------------------------------------------------
enum ShutdownReason : uint8_t { SHUT_NONE = 0, SHUT_CUTOFF, SHUT_CHARGING, SHUT_OFF, SHUT_INACTIVITY };
const char *shutdown_name(ShutdownReason r);
constexpr uint8_t ACK_RADAR  = 0x01;  // radar powered off
constexpr uint8_t ACK_LIGHTS = 0x02;  // LED_EN low
constexpr uint8_t ACK_LINK   = 0x04;  // Bluetooth off
// The "load" acks power waits SHUTDOWN_ACK_TIMEOUT_MS for (then forces off).
constexpr uint8_t ACK_LOADS  = ACK_RADAR | ACK_LIGHTS;
void expect_shutdown_ack(uint8_t ack_bit);
uint8_t expected_acks();
void request_shutdown(ShutdownReason r);
ShutdownReason shutdown_requested();
void ack_shutdown(uint8_t ack_bit);
bool shutdown_acked(uint8_t ack_bits);

// ---- Task list (console "tasks") ----------------------------------------------
void register_task(const char *name, TaskHandle_t handle);
uint8_t task_count();
bool task_at(uint8_t i, const char **name, TaskHandle_t *handle);

}  // namespace app_state
