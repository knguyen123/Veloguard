// =============================================================================
// config.h - feature flags and every tunable number in the helmet firmware
//
// Purpose : one place to switch modules off and to change timings/thresholds.
// Owns    : nothing at run time (compile-time constants only).
// Depends : nothing.
// Failure : none. A wrong value here changes behaviour everywhere that uses it.
//
// Rules   : units are part of every name (_MS, _MV, _PCT, _HZ, _BYTES).
//           "VERIFY:" marks a value that is not in a datasheet or the design
//           brief and must be confirmed on the bench before release.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "esp_idf_version.h"

// Builds on both esp32 board packages: 3.x (ESP-IDF 5) and 2.0.x (ESP-IDF 4.4).
#define VG_IDF5 (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))

// ---- Feature flags: 1 = built in, 0 = module reports DISABLED, creates no task
#define FEATURE_GAUGE       1   // MAX17048 fuel gauge
#define FEATURE_HAPTICS     1   // DRV2605L drivers and pattern player
#define FEATURE_LINK_BLE    1   // Bluetooth Low Energy peripheral
#define FEATURE_LINK_WIRED  1   // wired serial fallback on GPIO 44
#define FEATURE_CONSOLE     1   // USB debug console
#define FEATURE_SLEEP       1   // deep sleep for charging / cutoff / off
#define FEATURE_WATCHDOG    1   // ESP-IDF task watchdog on haptics + power tasks

// BENCH ONLY. With FEATURE_GAUGE 0 the drivers are never allowed on, because
// nothing can vouch for the cell voltage. Setting this to 1 overrides that so
// motors can be tested from a bench supply. Never ship with it set.
#define BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE 0
#if BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE
#warning "BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE is set: driver pin-voltage protection is OFF"
#endif

namespace cfg {

constexpr char FW_VERSION[] = "1.0.3";

// ---- Logging (log.cpp) ------------------------------------------------------
constexpr uint8_t  LOG_LEVEL        = 2;    // 0 error, 1 warning, 2 info, 3 debug
constexpr uint16_t LOG_QUEUE_DEPTH  = 64;   // lines held while no laptop is attached
constexpr uint16_t LOG_LINE_MAX     = 112;  // characters per line, longer is cut
constexpr uint32_t USB_BAUD         = 115200;  // ignored by native USB, kept for clarity
constexpr uint32_t LOG_DRAIN_BEFORE_SLEEP_MS = 300;

// ---- Health table (health.cpp) ----------------------------------------------
constexpr uint8_t  HEALTH_ERROR_TEXT_MAX = 48;
constexpr uint32_t HAPTICS_STALE_MS = 500;   // heartbeat older than this = FAILED
constexpr uint32_t POWER_STALE_MS   = 1000;
constexpr uint32_t LINK_STALE_MS    = 500;

// ---- Shared state (app_state.cpp) -------------------------------------------
constexpr uint32_t PERMISSION_MAX_AGE_MS   = 1000;  // design brief
constexpr uint32_t SHUTDOWN_ACK_TIMEOUT_MS = 100;   // design brief: haptics must confirm EN low
// VERIFY: time Bluetooth needs to shut down; sleep goes ahead after this anyway.
constexpr uint32_t LINK_SHUTDOWN_ACK_TIMEOUT_MS = 1000;
constexpr uint8_t  HAPTIC_CMD_QUEUE_DEPTH  = 8;
constexpr uint8_t  POWER_CMD_QUEUE_DEPTH   = 4;
constexpr uint8_t  LINK_BYTE_QUEUE_DEPTH   = 64;

// ---- I2C (i2c_bus.cpp) ------------------------------------------------------
constexpr uint32_t I2C_FREQ_HZ             = 400000;  // design brief; both parts allow 400 kHz
constexpr uint16_t I2C_TXN_TIMEOUT_MS      = 5;       // design brief: no transaction holds a bus longer
constexpr uint32_t I2C_LOCK_TIMEOUT_MS     = 10;
constexpr uint8_t  I2C_FAILS_BEFORE_RECOVERY   = 3;
constexpr uint32_t I2C_RECOVERY_MIN_INTERVAL_MS = 1000;
constexpr uint32_t I2C_RECOVERY_HALF_PERIOD_US  = 5;     // 100 kHz recovery clock

// ---- Battery (power.cpp, max17048.cpp) --------------------------------------
// VERIFY: final CUTOFF_MV = 3100 mV + the sag measured at a driver VDD pin with
// the strongest effect on both motors at low battery (testing.md 8.3).
constexpr uint16_t CUTOFF_MV               = 3300;
constexpr uint16_t RESTART_MV              = 3500;  // design brief
// VERIFY: after a low reading that did not end in cutoff, EN may return at
// CUTOFF_MV + this. Confirm EN does not chatter near empty.
constexpr uint16_t DRIVER_REENABLE_HYST_MV = 50;
constexpr uint8_t  CUTOFF_CONSECUTIVE_READINGS = 3;  // design brief
constexpr uint8_t  LOW_BATT_PCT            = 15;     // design brief
constexpr uint8_t  LOW_BATT_REARM_PCT      = 17;     // warning re-arms above this
constexpr uint8_t  HALF_BATT_PCT           = 50;     // design brief
// MAX17048 "VCELL Register": updates every 250 ms. With a 100 ms power task
// the reads land every 300 ms, still well inside GAUGE_MAX_AGE_MS.
constexpr uint32_t GAUGE_POLL_MS           = 250;
constexpr uint32_t GAUGE_MAX_AGE_MS        = 1000;   // design brief: older reading = unsafe
constexpr uint8_t  GAUGE_FAILS_TO_FAILED   = 4;      // consecutive read failures
constexpr uint32_t GAUGE_RETRY_MS          = 2000;   // re-initialise a missing gauge
// VERIFY: time from writing HIBRT = 0x0000 until VCELL updates every 250 ms
// again (not stated in the MAX17048 datasheet). Permission is withheld this long
// after every boot.
constexpr uint32_t GAUGE_WAKE_SETTLE_MS    = 1000;
// VERIFY: not in the design brief; agreed starting values.
constexpr uint32_t LOW_BATT_REPEAT_MS      = 120000;
constexpr uint32_t CUTOFF_RETRY_MS         = 600000;
constexpr uint8_t  VBUS_DEBOUNCE_SAMPLES   = 3;      // 3 x 100 ms
constexpr uint32_t BUTTON_LONG_PRESS_MS    = 2000;   // design brief
constexpr uint32_t BUTTON_RELEASE_WAIT_MS  = 5000;   // wait for release before "off" sleep
constexpr uint32_t INACTIVITY_SLEEP_MS     = 0;      // 0 = disabled (design brief)
constexpr uint32_t SLEEP_FALLBACK_TIMER_MS = 2000;   // used when a wake pin is already active
constexpr uint32_t BENCH_WARNING_PERIOD_MS = 5000;   // design brief

// ---- Status LEDs (status_leds.cpp) ------------------------------------------
constexpr uint32_t LED_BOOT_STEP_MS        = 300;    // each step of the power-on sequence
constexpr uint32_t LED_LEVEL_SHOW_MS       = 5000;   // design brief
constexpr uint32_t LED_CUTOFF_SHOW_MS      = 3000;   // design brief
constexpr uint32_t LED_FAST_FLASH_HALF_MS  = 100;    // cutoff flash: 5 Hz
constexpr uint32_t LED_FAULT_PERIOD_MS     = 3000;   // design brief
constexpr uint32_t LED_FAULT_BLINK_ON_MS   = 200;
constexpr uint32_t LED_FAULT_BLINK_STEP_MS = 500;
constexpr uint32_t LED_LINK_BLINK_HALF_MS  = 500;    // 1 Hz (design brief)
constexpr uint32_t LED_SLOW_PERIOD_MS      = 5000;   // green blip and low-battery double blink
constexpr uint32_t LED_SHORT_ON_MS         = 100;

// ---- DRV2605L starting values (drv2605l.cpp) --------------------------------
// Each checked against the DRV2605L datasheet (SLOS854D).
constexpr uint8_t DRV_RATED_VOLTAGE = 0x51;  // Eq. 5 (8.5.2.1): 1.99 V RMS at 200 Hz, 300 us sample
constexpr uint8_t DRV_OD_CLAMP      = 0x88;  // Eq. 9 (8.5.2.2): 2.89 V peak < 2.05 V RMS x sqrt 2
constexpr uint8_t DRV_FEEDBACK_CTRL = 0xAA;  // 8.6.20: LRA, brake 3x, loop gain high, back-EMF gain 15x
constexpr uint8_t DRV_CONTROL1      = 0x94;  // 8.6.21: startup boost, drive time 20 x 0.1 + 0.5 = 2.5 ms
constexpr uint8_t DRV_CONTROL2      = 0xF5;  // 8.6.22: default
constexpr uint8_t DRV_CONTROL3      = 0xA0;  // 8.6.23: default, closed loop
constexpr uint8_t DRV_CONTROL4      = 0x30;  // 8.6.24: auto-calibration 1000-1200 ms; bit 0 (OTP) stays 0
constexpr uint8_t DRV_LIBRARY       = 6;     // 8.6.4: LRA library
// Open-loop fallback (8.5.4.2): clamp sets the RMS level, Eq. 7 at 200 Hz:
// 0x66 = 1.99 V RMS (0x68 = 2.03 V, above the 2.0 V rating).
constexpr uint8_t DRV_OD_CLAMP_OPEN_LOOP = 0x66;
constexpr uint8_t DRV_OL_LRA_PERIOD      = 0x33;  // 8.6.26: 51 x 98.46 us = 5.02 ms = 199 Hz
static_assert((DRV_CONTROL4 & 0x01) == 0, "Control4 bit 0 burns the one-time memory");
static_assert(DRV_OD_CLAMP_OPEN_LOOP <= 0x68, "open-loop clamp above the motor's 2.05 V RMS maximum");

// ---- Stored calibration per motor (run "cal r" / "cal l" and paste here) -----
struct DrvCal {
  bool calibrated;     // false = leave the chip's power-up values and warn
  uint8_t a_cal_comp;  // register 0x18
  uint8_t a_cal_bemf;  // register 0x19
  uint8_t bemf_gain;   // register 0x1A bits 1-0
  bool open_loop;      // true = open-loop fallback (only if calibration keeps failing)
};
// VERIFY: run calibration with the motors mounted in the helmet and paste the
// two lines the console prints over these.
constexpr DrvCal CAL_RIGHT = {false, 0x0C, 0x6C, 2, false};
constexpr DrvCal CAL_LEFT  = {false, 0x0C, 0x6C, 2, false};

// ---- Haptics (haptics.cpp) --------------------------------------------------
constexpr uint32_t DRV_EN_SETTLE_MS       = 1;     // design brief (datasheet 9.3.1 says 250 us after power-up)
// A driver that fails is held with EN low this long, then retried.
// VERIFY: that the EN-low period clears a driver whose I2C interface hung in
// standby (DRV2605L 8.3.11 says only removing its supply clears that).
constexpr uint32_t DRV_RETRY_MS           = 2000;
constexpr uint32_t PATTERN_TIMEOUT_MS     = 5000;  // GO still set after this = stuck
constexpr uint32_t CAL_TIMEOUT_MS         = 2000;  // 8.6.24: calibration takes at most 1200 ms
constexpr uint32_t CAL_TEST_BUZZ_READ_MS  = 150;   // read LRA_PERIOD this far into the test buzz

// ---- Link (link.cpp) --------------------------------------------------------
constexpr char     BLE_DEVICE_NAME[]       = "VG-Helmet";
constexpr uint32_t HEARTBEAT_PERIOD_MS     = 500;    // seat post sends 'H' this often
constexpr uint32_t LINK_LOST_MS            = 2000;   // design brief
constexpr uint32_t WIRED_BAUD              = 115200; // 8N1
// VERIFY: any invalid byte blanks the wired input this long, so the seat post's
// boot text ("Build", "POWERON", ...) cannot fire alerts.
constexpr uint32_t WIRED_BLANK_AFTER_INVALID_MS = 100;
// VERIFY: identical alert on the other transport inside this window is dropped.
constexpr uint32_t LINK_DEDUP_WINDOW_MS    = 50;
constexpr uint32_t LINK_ADV_KICK_MS        = 30000;  // re-issue advertising while unconnected
constexpr uint16_t LINK_BYTES_PER_PASS     = 64;

// ---- Tasks (design brief, section 5) ----------------------------------------
// VERIFY (all stack sizes): console "tasks" prints the free stack; keep 25 % spare.
constexpr uint32_t    HAPTICS_STACK_BYTES   = 4096;
constexpr UBaseType_t HAPTICS_PRIORITY      = 5;
constexpr BaseType_t  HAPTICS_CORE          = 1;
constexpr uint32_t    HAPTICS_QUEUE_WAIT_MS = 20;

constexpr uint32_t    POWER_STACK_BYTES     = 4096;
constexpr UBaseType_t POWER_PRIORITY        = 4;
constexpr BaseType_t  POWER_CORE            = 1;
constexpr uint32_t    POWER_PERIOD_MS       = 100;

constexpr uint32_t    LINK_STACK_BYTES      = 4096;
constexpr UBaseType_t LINK_PRIORITY         = 3;
constexpr BaseType_t  LINK_CORE             = 0;
constexpr uint32_t    LINK_PERIOD_MS        = 20;

constexpr uint32_t SUPERVISOR_PERIOD_MS  = 250;
constexpr uint32_t SUPERVISOR_SLICE_MS   = 20;
constexpr uint32_t HEALTH_LOG_PERIOD_MS  = 10000;

// ---- Watchdog (supervisor.cpp) ----------------------------------------------
constexpr uint32_t TASK_WDT_TIMEOUT_MS      = 1000;   // one timeout for all watched tasks
// VERIFY: force watchdog resets and confirm the count survives and latches.
constexpr uint8_t  WDT_RESET_FAULT_COUNT    = 3;
constexpr uint32_t WDT_COUNT_CLEAR_AFTER_MS = 60000;

// ---- Console (console.cpp) --------------------------------------------------
constexpr uint8_t CONSOLE_LINE_MAX = 48;

}  // namespace cfg
