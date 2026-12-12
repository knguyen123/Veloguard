// =============================================================================
// config.h - feature flags and every tunable number in the seat-post firmware
//
// Purpose : one place to switch modules off and to change timings/thresholds.
// Owns    : nothing at run time (compile-time constants only).
// Depends : nothing.
// Failure : none. A wrong value here changes behaviour everywhere that uses it.
//
// Rules   : units are part of every name (_MS, _MV, _PCT, _KMH, _M, _CM).
//           "VERIFY:" marks a value that is not in a datasheet or the design
//           docs and must be confirmed on the bench or on the road.
// Sources : K-MD7 data sheet, RFbeam, Revision B 03/2023 ("K-MD7 ds").
//           LP5569 data sheet, TI SNVSAP8A ("LP5569 ds"), plus the Linux kernel
//           driver drivers/leds/leds-lp5569.c for bit positions the data
//           sheet pages available here did not show ("kernel driver").
//           MAX17048 data sheet 19-6171 Rev 7. Design docs: seatpost-board.md.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "esp_idf_version.h"

// Builds on both esp32 board packages: 3.x (ESP-IDF 5) and 2.0.x (ESP-IDF 4.4).
#define VG_IDF5 (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))

// ---- Feature flags: 1 = built in, 0 = module reports DISABLED, creates no task
#define FEATURE_GAUGE       1   // MAX17048 fuel gauge
#define FEATURE_RADAR       1   // K-MD7 radar and alert logic
#define FEATURE_LIGHTS      1   // LP5569 rear lights
#define FEATURE_HANDLEBAR   1   // brake inputs and turn / hazard buttons (0 = tail + crash hazards only)
#define FEATURE_LINK_BLE    1   // Bluetooth central (connects to "VG-Helmet")
#define FEATURE_LINK_WIRED  1   // wired fallback transmit on GPIO 43
#define FEATURE_CONSOLE     1   // USB debug console
#define FEATURE_SLEEP       1   // deep sleep for charging / cutoff / off
#define FEATURE_WATCHDOG    1   // ESP-IDF task watchdog on radar, lights, power

// BENCH ONLY. With FEATURE_GAUGE 0 the radar and lights are never allowed on,
// because nothing can vouch for the cell voltage. Setting this to 1 overrides
// that so they can be tested from a bench supply. Never ship with it set.
#define BENCH_ALLOW_LOADS_WITHOUT_GAUGE 0
#if BENCH_ALLOW_LOADS_WITHOUT_GAUGE
#warning "BENCH_ALLOW_LOADS_WITHOUT_GAUGE is set: low-voltage protection is OFF"
#endif

namespace cfg {

constexpr char FW_VERSION[] = "1.2.2";

// ---- Logging (log.cpp) ------------------------------------------------------
constexpr uint8_t  LOG_LEVEL        = 2;    // 0 error, 1 warning, 2 info, 3 debug
constexpr uint16_t LOG_QUEUE_DEPTH  = 64;
constexpr uint16_t LOG_LINE_MAX     = 112;
constexpr uint32_t USB_BAUD         = 115200;  // ignored by native USB
constexpr uint32_t LOG_DRAIN_BEFORE_SLEEP_MS = 300;
constexpr uint32_t LOG_LINE_WRITE_MAX_MS = 20;  // give up on a line the host is not reading

// ---- Health table (health.cpp) ----------------------------------------------
constexpr uint8_t  HEALTH_ERROR_TEXT_MAX = 48;
constexpr uint32_t RADAR_STALE_MS   = 500;
constexpr uint32_t LIGHTS_STALE_MS  = 500;
constexpr uint32_t POWER_STALE_MS   = 1000;
constexpr uint32_t LINK_STALE_MS    = 500;
// The Bluetooth task may sit inside a library connect call; it is only
// considered dead after this long.
constexpr uint32_t BLE_STALE_MS     = 30000;

// ---- Shared state (app_state.cpp) -------------------------------------------
constexpr uint32_t PERMISSION_MAX_AGE_MS   = 1000;  // older permission = loads off
constexpr uint32_t SHUTDOWN_ACK_TIMEOUT_MS = 200;   // radar + lights must confirm off
// VERIFY: time Bluetooth needs to shut down; sleep goes ahead after this anyway.
constexpr uint32_t LINK_SHUTDOWN_ACK_TIMEOUT_MS = 1000;
constexpr uint8_t  ALERT_QUEUE_DEPTH       = 8;
constexpr uint8_t  POWER_CMD_QUEUE_DEPTH   = 4;

// ---- I2C (i2c_bus.cpp): one bus, gauge + LP5569 ------------------------------
constexpr uint32_t I2C_FREQ_HZ             = 400000;  // MAX17048 and LP5569 both allow 400 kHz
constexpr uint16_t I2C_TXN_TIMEOUT_MS      = 5;
constexpr uint32_t I2C_LOCK_TIMEOUT_MS     = 10;
constexpr uint8_t  I2C_FAILS_BEFORE_RECOVERY   = 3;
constexpr uint32_t I2C_RECOVERY_MIN_INTERVAL_MS = 1000;
constexpr uint32_t I2C_RECOVERY_HALF_PERIOD_US  = 5;

// ---- Battery (power*.cpp, max17048.cpp) -------------------------------------
// VERIFY: the radar stops below 3.2 V at its supply pin (K-MD7 ds, electrical
// characteristics). CUTOFF_MV = 3200 mV + the sag measured from +BATT to J501
// pin 3 during radar bursts with all lights on, near empty (seatpost-board.md 12).
constexpr uint16_t CUTOFF_MV               = 3300;
constexpr uint16_t RESTART_MV              = 3500;
constexpr uint16_t LOADS_REENABLE_HYST_MV  = 50;   // VERIFY: no chatter near the cutoff
constexpr uint8_t  CUTOFF_CONSECUTIVE_READINGS = 3;
constexpr uint8_t  LOW_BATT_PCT            = 15;
constexpr uint8_t  LOW_BATT_REARM_PCT      = 17;
constexpr uint8_t  HALF_BATT_PCT           = 50;
constexpr uint32_t GAUGE_POLL_MS           = 250;
constexpr uint32_t GAUGE_MAX_AGE_MS        = 1000;
constexpr uint8_t  GAUGE_FAILS_TO_FAILED   = 4;
constexpr uint32_t GAUGE_RETRY_MS          = 2000;
constexpr uint32_t GAUGE_WAKE_SETTLE_MS    = 1000;   // VERIFY (same as the helmet)
constexpr uint32_t CUTOFF_RETRY_MS         = 600000; // VERIFY
constexpr uint8_t  VBUS_DEBOUNCE_SAMPLES   = 3;
constexpr uint32_t BUTTON_LONG_PRESS_MS    = 2000;
constexpr uint32_t BUTTON_RELEASE_WAIT_MS  = 5000;
constexpr uint32_t INACTIVITY_SLEEP_MS     = 0;      // 0 = disabled
constexpr uint32_t SLEEP_FALLBACK_TIMER_MS = 2000;
constexpr uint32_t BENCH_WARNING_PERIOD_MS = 5000;

// ---- Status and battery LEDs (status_leds.cpp, same as the helmet) ----------
constexpr uint32_t LED_BOOT_STEP_MS        = 300;
constexpr uint32_t LED_LEVEL_SHOW_MS       = 5000;
constexpr uint32_t LED_CUTOFF_SHOW_MS      = 3000;
constexpr uint32_t LED_FAST_FLASH_HALF_MS  = 100;
constexpr uint32_t LED_FAULT_PERIOD_MS     = 3000;
constexpr uint32_t LED_FAULT_BLINK_ON_MS   = 200;
constexpr uint32_t LED_FAULT_BLINK_STEP_MS = 500;
constexpr uint32_t LED_LINK_BLINK_HALF_MS  = 500;
constexpr uint32_t LED_SLOW_PERIOD_MS      = 5000;
constexpr uint32_t LED_SHORT_ON_MS         = 100;

// ---- Radar K-MD7 (radar.cpp, kmd7.cpp) --------------------------------------
constexpr uint32_t RADAR_BAUD              = 115200;  // K-MD7 ds Table 8: 115200, 8 data, even parity, 1 stop
constexpr uint32_t RADAR_EN_SETTLE_MS      = 5;       // seatpost-board.md 9: wait >= 5 ms after RADAR_EN
// VERIFY: the K-MD7 ds gives no boot time. INIT is retried every
// RADAR_INIT_RETRY_MS until RESP arrives or RADAR_BOOT_TIMEOUT_MS passes.
constexpr uint32_t RADAR_INIT_RETRY_MS     = 250;
constexpr uint32_t RADAR_BOOT_TIMEOUT_MS   = 3000;
constexpr uint32_t RADAR_RESP_TIMEOUT_MS   = 300;     // VERIFY: RESP timing not in the K-MD7 ds
constexpr uint32_t RADAR_FRAME_TIMEOUT_MS  = 1000;    // no DONE for this long = radar stuck (frames are 29-114 ms)
// VERIFY: minimum off time from the measured RADAR_VCC decay (seatpost-board.md 12).
constexpr uint32_t RADAR_MIN_OFF_MS        = 500;
constexpr uint32_t RADAR_RETRY_BACKOFF_MS  = 2000;
constexpr uint16_t RADAR_RX_BUFFER_BYTES   = 1024;
constexpr uint32_t RADAR_PERIOD_MS         = 10;
// Radar settings written at start-up when they differ (K-MD7 ds Table 10/11).
// VERIFY all on the road: range 1 = 200 m (2 m resolution) covers the 100 m
// requirement with margin; speed 1 = 100 km/h (57 ms frames, 72 mA typ).
constexpr uint8_t  RADAR_RANGE_SETTING     = 1;   // RRAI: 0=100 m, 1=200 m, 2=300 m
constexpr uint8_t  RADAR_SPEED_SETTING     = 1;   // RSPI: 0=50, 1=100, 2=200 km/h
constexpr uint8_t  RADAR_DIRECTION_FILTER  = 1;   // DEDI: 0=receding, 1=approaching, 2=both
// THOF: factory default 12 dB. Raised to 15 dB (1.2.0) to drop weak clutter
// (ground, signs, multipath). Radar range scales with the fourth root of the
// signal, so +3 dB costs about 16 % of range: ~150 m typical on cars becomes
// ~125 m, still well past ALERT_MAX_DISTANCE_M. VERIFY on the road: if cars
// are picked up late, go back to 12; if ghosts remain, try 18.
constexpr uint8_t  RADAR_THRESHOLD_DB      = 13;
constexpr uint8_t  RADAR_TRACK_FILTER      = 0;   // TRFT: 0=standard, 1=fast, 2=long visibility
// Detection zone (drives the DETECTION pin only): whole range, whole +/-30 deg.
constexpr uint8_t  RADAR_ZONE_MIN_PCT      = 0;
constexpr uint8_t  RADAR_ZONE_MAX_PCT      = 100;
constexpr int8_t   RADAR_ZONE_MIN_DEG      = -30;
constexpr int8_t   RADAR_ZONE_MAX_DEG      = 30;

// ---- Alert decision (radar_track.cpp) ----------------------------------------
// VERIFY: the K-MD7 ds says the angle sign gives left or right but not which.
// The radar faces backwards, so its right is the rider's left. +1 = positive
// radar angle is on the rider's LEFT; -1 = on the rider's right.
constexpr int8_t   RADAR_ANGLE_SIGN_RIDER_LEFT = 1;
// VERIFY all thresholds on the road (radar.md 5: thresholds open).
// Threat (gets one advisory alert):
constexpr uint16_t ALERT_MIN_CLOSING_KMH   = 8;     // slower than this is never alerted (walkers, creeping traffic)
constexpr uint16_t ALERT_MAX_DISTANCE_M    = 80;    // never alert beyond this
constexpr uint16_t ALERT_NEAR_DISTANCE_M   = 20;    // a threat inside this (if closing)
constexpr uint32_t ALERT_MAX_TTC_MS        = 8000;  // a threat when it reaches the rider within this
// Urgent (fast pulses, re-sent every URGENT_REPEAT_MS while it lasts):
// - turn: the rider's turn signal is on and a car on that side, or behind,
//   reaches the rider within TURN_URGENT_TTC_MS (Paul: 8 s);
// - close pass: a car in line with the rider (|y| <= CLOSE_PASS_Y_CM) reaches
//   the rider within URGENT_TTC_MS. Cars passing in the next lane stay advisory.
constexpr uint32_t TURN_URGENT_TTC_MS      = 8000;
constexpr uint32_t URGENT_TTC_MS           = 4000;
constexpr uint16_t CLOSE_PASS_Y_CM         = 150;   // a car whose average line is within 1.5 m of the rider's
constexpr uint8_t  CLOSE_PASS_MIN_SAMPLES  = 3;     // frames before a new vehicle's line is trusted (~170 ms)
// Turn urgency skips a car only when it is clearly on the OTHER side: mean y
// past SIDE_MIN_OFFSET_CM that way and at least TURN_OTHER_SIDE_Z_X10 / 10
// standard errors from zero (weaker proof than calling a side). A car not
// clearly placed counts as behind, so the rider is warned.
constexpr uint8_t  TURN_OTHER_SIDE_Z_X10   = 20;
constexpr uint32_t URGENT_REPEAT_MS        = 600;   // VERIFY on the helmet: the pulses should feel continuous
constexpr uint32_t ADVISORY_MIN_GAP_MS     = 1500;  // a new car within this of the last advisory rides on it
constexpr uint32_t ALERT_MIN_GAP_MS        = 400;   // never two commands closer than this
// Merging the radar's targets into vehicles (one car is often 2-4 targets).
// VERIFY with "radar on": one car should show as one vehicle with several points.
constexpr uint16_t MERGE_DISTANCE_M        = 7;     // targets this close along the road (a car is ~4.5 m, plus the 2 m range step)
constexpr uint16_t MERGE_SPEED_KMH         = 6;     // ... and moving at the same speed
constexpr uint16_t MERGE_Y_CM              = 250;   // ... and this close sideways (only inside MERGE_Y_GATE_MAX_M:
constexpr uint16_t MERGE_Y_GATE_MAX_M      = 30;    //     farther out the angle is too noisy to tell cars apart)
// A leftover cluster just behind a vehicle already matched this frame (within
// ABSORB_DISTANCE_M of its nearest point, same speed, and beside it inside
// MERGE_Y_GATE_MAX_M) is another piece of that car, not a new car.
constexpr uint16_t ABSORB_DISTANCE_M       = 10;
// Following a vehicle from frame to frame (by predicted distance, not radar ID).
constexpr uint16_t ASSOC_GATE_M            = 6;     // a cluster within this of where the vehicle should be
constexpr uint16_t ASSOC_SPEED_KMH         = 15;    // ... at a similar speed is the same vehicle
constexpr uint32_t VEHICLE_HOLD_MS         = 250;   // a vehicle missed for a few frames keeps its alert level
constexpr uint32_t TRACK_TIMEOUT_MS        = 1500;  // forget a vehicle not seen this long
// Side ("L"/"R" instead of "B"): cross-range y = d x sin(angle), averaged
// over the vehicle (radar.md 4). Side is called once all of these hold.
constexpr uint8_t  SIDE_MIN_SAMPLES        = 10;
constexpr uint16_t SIDE_MIN_OFFSET_CM      = 60;    // |mean y| at least this (was 80)
constexpr uint16_t SIDE_MAX_STDERR_CM      = 35;    // standard error of the mean at most this
constexpr uint8_t  SIDE_MIN_Z_X10          = 30;    // and |mean| >= 3.0 standard errors (guards against
                                                    // a chance excursion while the side is checked every frame)
constexpr uint8_t  SIDE_WINDOW_SAMPLES     = 40;    // older samples fade out beyond this

// ---- Rear lights LP5569 (lights.cpp, lp5569.cpp) ------------------------------
// LP5569 ds Table 2: ADDR = GND gives 0x32 on the LP5569 and 0x42 on the
// LP5569A. The board uses LP5569ARTWR (seatpost-board.md 6).
// VERIFY: "scan" at bring-up shows 0x42 (0x32 means the non-A part was fitted).
constexpr uint8_t  LP5569_I2C_ADDR         = 0x42;
constexpr uint32_t LP5569_EN_TO_I2C_MS     = 3;     // LP5569 ds Table 7.9: tEN 2 ms typ, 3 ms max
constexpr uint32_t LP5569_STARTUP_POLL_MS  = 5;     // kernel driver polls STARTUP_BUSY up to 5 ms
// Which LP5569 output drives which LED. The schematic (seatpost-board.md 6)
// says LED0-2 red, LED3-5 left, LED6-8 right, but on the built board LED0-2
// lit the rider's LEFT ambers. Default below: reds and left swapped.
// VERIFY on the board: console "lights ch 0" ... "lights ch 8" lights one
// output at a time; write down what lights and fix these three lines. Each
// The order inside each list does not matter (all three of a side blink together).
constexpr uint8_t  RED_CH[3]               = {3, 4, 5};
constexpr uint8_t  LEFT_CH[3]              = {0, 1, 2};  // rider's left ambers
constexpr uint8_t  RIGHT_CH[3]             = {6, 7, 8};  // rider's right ambers
// Per-channel current: 0.1 mA per step, 255 = 25.5 mA (LP5569 ds 8.3.1.1).
// VERIFY brightness in daylight through the fiber and diffuser (seatpost-board.md 12).
constexpr uint8_t  RED_CURRENT             = 255;   // 25.5 mA
constexpr uint8_t  AMBER_CURRENT           = 255;
constexpr uint8_t  TAIL_PWM                = 15;    // VERIFY: dim tail light (out of 255; was 60 in 1.1.0, 30 in 1.1.1, Paul: dimmer)
constexpr uint8_t  HAZARD_PWM              = 255;
constexpr uint32_t HAZARD_HALF_PERIOD_MS   = 330;   // ~1.5 Hz flash (brake-lights.md 5: 1-1.5 Hz)
constexpr uint8_t  BRAKE_PWM               = 255;   // reds at full while braking (seatpost-board.md 9)
// Turn signal: that side's three ambers blink together (Paul, November 17;
// replaces the sequential sweep in seatpost-board.md 9). On for TURN_ON_MS,
// dark until TURN_PERIOD_MS, repeat: 700 ms = about 1.4 Hz. VERIFY the look.
constexpr uint8_t  TURN_PWM                = 255;
constexpr uint32_t TURN_ON_MS              = 350;
constexpr uint32_t TURN_PERIOD_MS          = 700;
constexpr uint32_t TURN_TIMEOUT_MS         = 20000; // auto-cancel ~20 s after the last press
constexpr uint32_t LIGHTS_PERIOD_MS        = 10;    // also the handlebar sampling period
constexpr uint32_t LIGHTS_RETRY_MS         = 2000;  // LED_EN low this long before retrying a failed init

// ---- Handlebar inputs (handlebar.cpp) -----------------------------------------
// All five lines are active LOW (pull-ups on the seat-post board, button or
// DRV5032FC open-drain output to ground). seatpost-board.md 7 / 9.
constexpr uint32_t BUTTON_DEBOUNCE_MS      = 20;
constexpr uint32_t BRAKE_DEBOUNCE_MS       = 10;    // = two matching reads 10 ms apart (brake-sensors.md 2)
// Brake sensor polarity. The DRV5032FC output is LOW while its magnet is near.
//   false = magnet near means braking (original behaviour).
//   true  = magnet near is the default (dim tail light); magnet FAR means braking
//           (reds at BRAKE_PWM). Applies to both brake lines, not to the buttons.
// With true, an unplugged or broken brake cable (line pulled high) reads as
// braking, and a brake line shorted to ground reads as NOT braking.
constexpr bool     BRAKE_ON_MAGNET_FAR     = true;
// Which brake sensors are actually connected. A brake line with no sensor reads
// HIGH (pull-up), which BRAKE_ON_MAGNET_FAR = true treats as "magnet away" =
// braking, so an empty input would hold the brake light on forever. Set a side
// to false to ignore that line (a warning is logged at start-up). Both true
// for the finished helmet/bike.
constexpr bool     BRAKE_L_FITTED          = false;
constexpr bool     BRAKE_R_FITTED          = true;
// A button held this long is treated as stuck (shorted cable): ignored until
// it reads released again. Brakes have no limit: holding one at a light is normal.
constexpr uint32_t BUTTON_STUCK_MS         = 10000;

// ---- Link to the helmet (link*.cpp) -------------------------------------------
constexpr char     HELMET_NAME[]           = "VG-Helmet";     // for the log; matching uses the service UUID
constexpr char     BLE_DEVICE_NAME[]       = "VG-SeatPost";   // this unit's own Bluetooth name
// Pairing (open design question): empty = connect to any helmet advertising
// the service. Set "aa:bb:cc:dd:ee:ff" to accept only that helmet.
constexpr char     HELMET_ADDRESS[]        = "";
constexpr uint32_t HEARTBEAT_PERIOD_MS     = 500;   // wireless-link.md 3
constexpr uint32_t WIRED_BAUD              = 115200;
constexpr uint32_t LINK_PERIOD_MS          = 20;
constexpr uint32_t BLE_SCAN_SECONDS        = 3;
constexpr uint32_t BLE_CONNECT_TIMEOUT_MS  = 5000;  // used on the 3.x package; 2.0.x has no timeout
constexpr uint32_t BLE_RETRY_MS            = 1000;
constexpr uint8_t  BLE_TX_QUEUE_DEPTH      = 16;
constexpr uint32_t BLE_PERIOD_MS           = 50;    // Bluetooth task pass / longest wait for a byte to send

// ---- Tasks ---------------------------------------------------------------------
// VERIFY (all stack sizes): console "tasks" prints the free stack; keep 25 % spare.
constexpr uint32_t    RADAR_STACK_BYTES     = 4096;
constexpr UBaseType_t RADAR_PRIORITY        = 5;
constexpr BaseType_t  RADAR_CORE            = 1;

constexpr uint32_t    POWER_STACK_BYTES     = 4096;
constexpr UBaseType_t POWER_PRIORITY        = 4;
constexpr BaseType_t  POWER_CORE            = 1;
constexpr uint32_t    POWER_PERIOD_MS       = 100;

constexpr uint32_t    LIGHTS_STACK_BYTES    = 3072;
constexpr UBaseType_t LIGHTS_PRIORITY       = 3;
constexpr BaseType_t  LIGHTS_CORE           = 1;

constexpr uint32_t    LINK_STACK_BYTES      = 3072;
constexpr UBaseType_t LINK_PRIORITY         = 3;
constexpr BaseType_t  LINK_CORE             = 0;

constexpr uint32_t    BLE_STACK_BYTES       = 6144;
constexpr UBaseType_t BLE_PRIORITY          = 2;
constexpr BaseType_t  BLE_CORE              = 0;

constexpr uint32_t SUPERVISOR_PERIOD_MS  = 250;
constexpr uint32_t SUPERVISOR_SLICE_MS   = 20;
constexpr uint32_t HEALTH_LOG_PERIOD_MS  = 10000;

// ---- Watchdog (supervisor.cpp) ----------------------------------------------
constexpr uint32_t TASK_WDT_TIMEOUT_MS      = 1000;
constexpr uint32_t WDT_COUNT_CLEAR_AFTER_MS = 60000;

// ---- Console ----------------------------------------------------------------
constexpr uint8_t CONSOLE_LINE_MAX = 48;

// ---- Compile-time check: the LED map uses each LP5569 output exactly once ----
// (single-return functions: the 2.0.x board package compiles as C++11)
constexpr uint16_t ch_mask(const uint8_t *a, uint8_t n) {
  return n == 0 ? 0 : (uint16_t)((1u << a[n - 1]) | ch_mask(a, n - 1));
}
static_assert((ch_mask(RED_CH, 3) | ch_mask(LEFT_CH, 3) | ch_mask(RIGHT_CH, 3)) == 0x1FF
                  && (ch_mask(RED_CH, 3) & ch_mask(LEFT_CH, 3)) == 0 && (ch_mask(RED_CH, 3) & ch_mask(RIGHT_CH, 3)) == 0
                  && (ch_mask(LEFT_CH, 3) & ch_mask(RIGHT_CH, 3)) == 0,
              "RED_CH / LEFT_CH / RIGHT_CH must use LP5569 outputs 0-8 once each");

}  // namespace cfg
