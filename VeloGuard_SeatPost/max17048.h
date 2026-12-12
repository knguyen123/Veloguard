// =============================================================================
// max17048.h - register-level driver for the MAX17048 fuel gauge
//
// Purpose : read cell voltage and state of charge; set and clear the
//           undervoltage alert; hibernate before the low-power off mode.
// Owns    : nothing; it is a set of functions used only by the power task.
// Depends : config.h, pins.h, i2c_bus.h.
// Failure : every call returns false on any I2C error and leaves outputs
//           untouched. The caller decides what a failure means (no fresh
//           reading = radar and lights off).
//
// Source  : MAX17048/MAX17049 datasheet, 19-6171 Rev 7 (11/16), cited below as
//           "MAX17048 ds". All registers are 16-bit, most significant byte
//           first, and must be written as whole words ("Register Summary").
// =============================================================================
#pragma once
#include <Arduino.h>

namespace max17048 {

// Register addresses: MAX17048 ds, Table 2 "Register Summary".
constexpr uint8_t REG_VCELL   = 0x02;  // 78.125 uV per bit
constexpr uint8_t REG_SOC     = 0x04;  // 1/256 % per bit (high byte = whole percent)
constexpr uint8_t REG_MODE    = 0x06;  // write only
constexpr uint8_t REG_VERSION = 0x08;  // reads 0x001_ (Table 2 default)
constexpr uint8_t REG_HIBRT   = 0x0A;
constexpr uint8_t REG_CONFIG  = 0x0C;
constexpr uint8_t REG_VALRT   = 0x14;  // high byte VALRT.MIN, low byte VALRT.MAX, 20 mV per bit
constexpr uint8_t REG_CRATE   = 0x16;
constexpr uint8_t REG_STATUS  = 0x1A;

// HIBRT values: MAX17048 ds, "HIBRT Register (0x0A)".
constexpr uint16_t HIBRT_NEVER  = 0x0000;  // "To disable hibernate mode, set HIBRT = 0x0000"
constexpr uint16_t HIBRT_ALWAYS = 0xFFFF;  // "To always use hibernate mode, set HIBRT = 0xFFFF"

// CONFIG low byte: MAX17048 ds, Figure 10 (SLEEP bit 7, ALSC bit 6, ALRT bit 5).
constexpr uint16_t CONFIG_ALRT  = 1u << 5;
constexpr uint16_t CONFIG_SLEEP = 1u << 7;

// STATUS high byte: MAX17048 ds, Figure 13 (X, EnVR, SC, HD, VR, VL, VH, RI).
// As 16-bit word bits: RI 8, VH 9, VL 10, VR 11, HD 12, SC 13, EnVR 14.
constexpr uint16_t STATUS_RI   = 1u << 8;
constexpr uint16_t STATUS_VH   = 1u << 9;
constexpr uint16_t STATUS_VL   = 1u << 10;
constexpr uint16_t STATUS_VR   = 1u << 11;
constexpr uint16_t STATUS_HD   = 1u << 12;
constexpr uint16_t STATUS_SC   = 1u << 13;
constexpr uint16_t STATUS_ENVR = 1u << 14;
constexpr uint16_t STATUS_ALERT_FLAGS = STATUS_RI | STATUS_VH | STATUS_VL | STATUS_VR | STATUS_HD | STATUS_SC;

// Check the chip answers and is a MAX1704x (VERSION reads 0x001_).
bool identify(uint16_t *version);

// Running configuration: hibernate off (VCELL every 250 ms), MODE cleared
// (EnSleep off), VALRT.MIN at the cutoff so ALRT pulls GAUGE_INT low, all
// alert flags cleared.
bool configure_running(uint16_t cutoff_mv);

bool read_vcell_mv(uint16_t *mv);
bool read_soc_pct(uint8_t *pct);
bool read_status(uint16_t *status);
// Clear STATUS alert flags and CONFIG.ALRT, which releases the ALRT pin.
bool clear_alerts();

// Before deep sleep: VALRT.MIN to 0 so the alert cannot re-assert while the
// cell is low (ALRT held low draws current through its pull-up), clear the
// alert, and optionally force hibernate (low-power off mode only).
bool prepare_sleep(bool hibernate);

void log_dump();  // every readable register, for the console

}  // namespace max17048
