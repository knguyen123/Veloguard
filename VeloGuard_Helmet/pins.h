// =============================================================================
// pins.h - every GPIO number and I2C address on helmet board v2
//
// Purpose : the only file that maps board nets to GPIO numbers.
// Owns    : nothing at run time, except small inline helpers for the pins that
//           matter most: driving both EN pins low (boot, forced-off path),
//           holding them low through deep sleep, and releasing wake pins.
// Depends : Arduino core, ESP-IDF GPIO driver.
// Failure : none at run time. The #error below stops the build if the IDE is
//           set to Arduino pin numbering, which would silently move every pin.
//
// Numbers are GPIO numbers; the Nano ESP32 silk label is in the comment.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"

#if defined(BOARD_HAS_PIN_REMAP) && !defined(BOARD_USES_HW_GPIO_NUMBERS)
#error "Set Tools > Pin Numbering > By GPIO number (legacy). This sketch uses GPIO numbers."
#endif

namespace pins {

// ---- Wired link from the seat post (hardware serial port 0) -----------------
constexpr uint8_t FALLBACK_RX     = 44;  // D0, 100 Ohm series, 115200 8N1
constexpr uint8_t FALLBACK_TX     = 43;  // D1, unused for now; chip boot text appears here

// ---- Right motor driver + fuel gauge: I2C bus "Wire" ------------------------
constexpr uint8_t RIGHT_MOTOR_EN  = 6;   // D3, through 10 kOhm; driver has ~2 MOhm pull-down
constexpr uint8_t RIGHT_MOTOR_SDA = 7;   // D4, 2.2 kOhm to +3.3V_I2C_R (cell-fed LDO)
constexpr uint8_t RIGHT_MOTOR_SCL = 8;   // D5
constexpr uint8_t GAUGE_INT       = 9;   // D6, MAX17048 ALRT, active low, 10 kOhm pull-up

// ---- Left motor driver: I2C bus "Wire1" (NOT the default bus) ---------------
constexpr uint8_t LEFT_MOTOR_EN   = 4;   // A3, through 10 kOhm
constexpr uint8_t LEFT_MOTOR_SDA  = 11;  // A4, 2.2 kOhm to +3.3V_I2C_L (cell-fed LDO)
constexpr uint8_t LEFT_MOTOR_SCL  = 12;  // A5

// ---- User interface ---------------------------------------------------------
constexpr uint8_t BATT_BUTTON     = 18;  // D9, active low, internal pull-up only
constexpr uint8_t BATT_LED_1      = 21;  // D10, green, active high
constexpr uint8_t BATT_LED_2      = 38;  // D11, green, active high
constexpr uint8_t STATUS_LED      = 47;  // D12, red, active high

// ---- Power ------------------------------------------------------------------
constexpr uint8_t VBUS_DET        = 1;   // A0, low = charger plugged in, 100 kOhm pull-up

// ---- Unconnected pins: pulled down so they never float ----------------------
// GPIO 48 (D13) drives the Nano's own LED, so it must be pulled DOWN.
constexpr uint8_t SPARE_PINS[]    = {5, 10, 17, 2, 13, 14, 48};

// Never touch: GPIO 3 (A2), 46 (B0), 0 (B1), 45 are strapping pins. 46, 0 and
// 45 also drive the Nano's RGB LED.

// ---- I2C addresses (7-bit) --------------------------------------------------
// DRV2605L datasheet, section 8.5.3.1 note: "slave address is 0x5A (7-bit)".
constexpr uint8_t ADDR_DRV2605L   = 0x5A;
// MAX17048 datasheet, "Slave Address": 0x6C write / 0x6D read = 0x36 (7-bit).
constexpr uint8_t ADDR_MAX17048   = 0x36;

// Drive one EN pin low without a high glitch on the way.
// Why this order: the output register is set low BEFORE the output driver is
// switched on, and a deep-sleep pad hold is released only AFTER the pin is
// actively low. EN high with a low cell breaks the driver's VDD + 0.3 V limit.
// VERIFY: scope both EN nets through power-on, reset and upload. They must
// stay below 0.5 V (DRV2605L datasheet section 6.3, VIL) the whole time; the
// ESP32-S3's pin behaviour during reset is not covered by the attached documents.
inline void drive_en_low(uint8_t gpio) {
  gpio_set_level((gpio_num_t)gpio, 0);
  pinMode(gpio, OUTPUT);
  digitalWrite(gpio, LOW);
  gpio_hold_dis((gpio_num_t)gpio);
}

inline void en_pins_drive_low() {
  drive_en_low(RIGHT_MOTOR_EN);
  drive_en_low(LEFT_MOTOR_EN);
  gpio_deep_sleep_hold_dis();  // set before the last deep sleep; harmless otherwise
}

// Before deep sleep: latch both EN pins low so they stay low while the chip
// sleeps (pad hold + deep-sleep hold). en_pins_drive_low() releases it.
inline void en_pins_hold_low_for_sleep() {
  drive_en_low(RIGHT_MOTOR_EN);
  drive_en_low(LEFT_MOTOR_EN);
  gpio_hold_en((gpio_num_t)RIGHT_MOTOR_EN);
  gpio_hold_en((gpio_num_t)LEFT_MOTOR_EN);
  gpio_deep_sleep_hold_en();
}

// The wake pins are switched to the low-power (RTC) pad function for deep
// sleep. Hand them back to the normal GPIO matrix before using them again.
inline void release_wake_pins() {
  rtc_gpio_deinit((gpio_num_t)BATT_BUTTON);
  rtc_gpio_deinit((gpio_num_t)VBUS_DET);
}

}  // namespace pins
