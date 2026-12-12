// =============================================================================
// lp5569_regs.h - LP5569 register addresses and bit fields used here
//
// Purpose : one place for every LP5569 number, each with its source.
// Owns    : nothing (constants only).
// Depends : nothing.
// Failure : none.
//
// Sources : "LP5569 ds" = TI LP5569 data sheet SNVSAP8A, section 8.6 register
//           map (addresses). "kernel driver" = Linux drivers/leds/leds-lp5569.c
//           (GPL-2.0, C. Marangi, 2024), used for the bit positions inside
//           registers because the data sheet's bit tables were not available
//           here. Only facts are taken from it (addresses and bit numbers),
//           no code.
// Only direct PWM control is used: the three program engines stay idle, so
// none of the engine, program-memory or fader registers appear here.
// =============================================================================
#pragma once
#include <stdint.h>

namespace lp5569 {
namespace reg {

// CONFIG (0x00). kernel driver: LP5569_REG_ENABLE, LP5569_ENABLE = BIT(6).
constexpr uint8_t CONFIG              = 0x00;
constexpr uint8_t CONFIG_CHIP_EN      = 1u << 6;

// LEDx_PWM (0x16 + channel), 0-255 duty. kernel driver: LP5569_REG_LED_PWM_BASE.
constexpr uint8_t PWM_BASE            = 0x16;

// LEDx_CURRENT (0x22 + channel), 0.1 mA per step, 255 = 25.5 mA (LP5569 ds
// 8.3.1.1). kernel driver: LP5569_REG_LED_CURRENT_BASE.
constexpr uint8_t CURRENT_BASE        = 0x22;

// MISC (0x2F). kernel driver bit positions:
constexpr uint8_t MISC                = 0x2F;
constexpr uint8_t MISC_AUTO_INC       = 1u << 6;  // register address auto-increment
constexpr uint8_t MISC_PWR_SAVE       = 1u << 5;  // automatic power save (not used)
constexpr uint8_t MISC_CP_MODE_SHIFT  = 3;        // CP_MODE bits 4:3; 0 = charge pump off
constexpr uint8_t MISC_CP_MODE_MASK   = 3u << 3;
constexpr uint8_t MISC_PWM_PWR_SAVE   = 1u << 2;  // PWM power save (not used)
constexpr uint8_t MISC_INTERNAL_CLK   = 1u << 0;  // INT_CLK_EN: use the internal oscillator

// STATUS (0x3C), read only. kernel driver: STARTUP_BUSY = BIT(6).
constexpr uint8_t STATUS              = 0x3C;
constexpr uint8_t STATUS_STARTUP_BUSY = 1u << 6;

// IO_CONTROL (0x3D). kernel driver: CLK_OUTPUT = BIT(3) (EN_CLK_OUT).
constexpr uint8_t IO_CONTROL          = 0x3D;
constexpr uint8_t IO_CONTROL_CLK_OUT  = 1u << 3;

// Not written by this firmware (see lp5569.cpp):
//   LEDx_CONTROL (0x07 + channel, kernel driver LP5569_REG_LED_CTRL_BASE) holds
//   the EXTERNAL_POWER bit the design notes ask for; its bit position is in
//   neither source available here. VERIFY: LP5569 ds, LEDx_CONTROL bit table.
//   OUTPUT enable (0x04/0x05, kernel driver ENABLE_LEDS_MSB/LSB): read back and
//   logged at start-up only.
constexpr uint8_t LED_CONTROL_BASE    = 0x07;
constexpr uint8_t ENABLE_LEDS_MSB     = 0x04;
constexpr uint8_t ENABLE_LEDS_LSB     = 0x05;

constexpr uint8_t CHANNELS            = 9;

}  // namespace reg
}  // namespace lp5569
