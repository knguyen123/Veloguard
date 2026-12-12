// =============================================================================
// drv2605l_regs.h - DRV2605L register addresses and bit fields
//
// Purpose : named constants for the registers the firmware uses.
// Owns    : nothing (constants only).
// Depends : nothing.
// Failure : none.
//
// Source  : TI DRV2605L datasheet SLOS854D (May 2014, revised March 2018),
//           section 8.6 "Register Map" (Table 3) unless another section is named.
// =============================================================================
#pragma once
#include <stdint.h>

namespace drv2605l_regs {

// ---- Addresses (Table 3) ----------------------------------------------------
constexpr uint8_t STATUS        = 0x00;  // 8.6.1
constexpr uint8_t MODE          = 0x01;  // 8.6.2
constexpr uint8_t LIBRARY_SEL   = 0x03;  // 8.6.4
constexpr uint8_t WAV_SEQ1      = 0x04;  // 8.6.5, sequencer slots 0x04..0x0B
constexpr uint8_t WAV_SEQ_COUNT = 8;
constexpr uint8_t GO            = 0x0C;  // 8.6.6
constexpr uint8_t RATED_VOLTAGE = 0x16;  // 8.6.16
constexpr uint8_t OD_CLAMP      = 0x17;  // 8.6.17
constexpr uint8_t A_CAL_COMP    = 0x18;  // 8.6.18
constexpr uint8_t A_CAL_BEMF    = 0x19;  // 8.6.19
constexpr uint8_t FEEDBACK_CTRL = 0x1A;  // 8.6.20
constexpr uint8_t CONTROL1      = 0x1B;  // 8.6.21
constexpr uint8_t CONTROL2      = 0x1C;  // 8.6.22
constexpr uint8_t CONTROL3      = 0x1D;  // 8.6.23
constexpr uint8_t CONTROL4      = 0x1E;  // 8.6.24
constexpr uint8_t CONTROL5      = 0x1F;  // 8.6.25
constexpr uint8_t OL_LRA_PERIOD = 0x20;  // 8.6.26
constexpr uint8_t VBAT          = 0x21;  // 8.6.27, valid only while playing
constexpr uint8_t LRA_PERIOD    = 0x22;  // 8.6.28, valid only while playing
constexpr uint8_t LAST_REG      = 0x22;

// ---- STATUS 0x00 (8.6.1, Table 4) -------------------------------------------
constexpr uint8_t STATUS_DEVICE_ID_SHIFT = 5;     // bits 7-5
constexpr uint8_t DEVICE_ID_DRV2605L     = 7;     // "7: DRV2605L"
constexpr uint8_t STATUS_DIAG_RESULT     = 1u << 3;  // calibration failed; clears on read
constexpr uint8_t STATUS_OVER_TEMP       = 1u << 1;  // latching, clears on read
constexpr uint8_t STATUS_OC_DETECT       = 1u << 0;  // latching

// ---- MODE 0x01 (8.6.2, Table 5) ---------------------------------------------
constexpr uint8_t MODE_DEV_RESET         = 1u << 7;
constexpr uint8_t MODE_STANDBY           = 1u << 6;  // 1 = standby (power-up default)
constexpr uint8_t MODE_INTERNAL_TRIGGER  = 0;        // waveforms fired by the GO bit
constexpr uint8_t MODE_AUTO_CALIBRATION  = 7;
// Standby with internal trigger selected: a single write of
// MODE_INTERNAL_TRIGGER (0x00) wakes it ready to play (9.3.2.1 step 3).
constexpr uint8_t MODE_STANDBY_IDLE      = MODE_STANDBY | MODE_INTERNAL_TRIGGER;

// ---- Waveform sequencer 0x04-0x0B (8.6.5, Table 8) --------------------------
// Bit 7 set: bits 6-0 are a wait of N x 10 ms. Bit 7 clear: effect 1-123
// (12.1.2 lists 1-123; 8.3.5.2.1 says 127 but the library ends at 123).
constexpr uint8_t SEQ_WAIT_BIT  = 0x80;
constexpr uint8_t EFFECT_MAX_ID = 123;

// ---- GO 0x0C (8.6.6, Table 9) -----------------------------------------------
constexpr uint8_t GO_BIT = 1u << 0;  // stays 1 until the sequence ends; writing 0 cancels

// ---- FEEDBACK_CTRL 0x1A (8.6.20, Table 23) ----------------------------------
constexpr uint8_t FB_N_ERM_LRA     = 1u << 7;  // 1 = LRA
constexpr uint8_t FB_BEMF_GAIN_MASK = 0x03;    // bits 1-0, written by calibration

// ---- CONTROL3 0x1D (8.6.23, Table 26) ---------------------------------------
constexpr uint8_t CTRL3_LRA_OPEN_LOOP = 1u << 0;

// ---- CONTROL4 0x1E (8.6.24, Table 27) ---------------------------------------
// OTP_PROGRAM: writing 1 burns registers 0x16-0x1A into one-time memory
// (8.5.7). This firmware must never set it; drv2605l.cpp refuses to.
constexpr uint8_t CTRL4_OTP_PROGRAM = 1u << 0;

// ---- Conversions ------------------------------------------------------------
// LRA_PERIOD (8.6.28) and OL_LRA_PERIOD (8.6.26): 98.46 us per bit.
// VBAT (8.6.27): VDD = VBAT x 5.6 V / 255.
constexpr uint32_t LRA_PERIOD_NS_PER_BIT = 98460;

}  // namespace drv2605l_regs
