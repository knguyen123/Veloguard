// =============================================================================
// pins.h - every GPIO number and I2C address on the seat-post board
//
// Purpose : the only file that maps board nets to GPIO numbers
//           (seatpost-board.md section 2, final pin map November 6, 2026).
// Owns    : nothing at run time, except small inline helpers for the load
//           enables (radar switch, LED driver): drive low, hold low through
//           deep sleep, release wake pins.
// Depends : Arduino core, ESP-IDF GPIO driver.
// Failure : none at run time. The #error below stops the build if the IDE is
//           set to Arduino pin numbering, which would silently move every pin.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"

#if defined(BOARD_HAS_PIN_REMAP) && !defined(BOARD_USES_HW_GPIO_NUMBERS)
#error "Set Tools > Pin Numbering > By GPIO number (legacy). This sketch uses GPIO numbers."
#endif

namespace pins {

// ---- Wired fallback to the helmet (serial port 0) ---------------------------
constexpr uint8_t FALLBACK_TX   = 43;  // D1 -> R104 100 Ohm -> J101 pin 1
constexpr uint8_t FALLBACK_RX   = 44;  // D0 <- R103 100 Ohm <- J101 pin 3 (unused: helmet never sends)

// ---- Rear lights: LP5569 ------------------------------------------------------
constexpr uint8_t LED_EN        = 5;   // D2, LP5569 EN/PWM, R601 100 kOhm pull-down

// ---- Power --------------------------------------------------------------------
constexpr uint8_t VBUS_DET      = 6;   // D3, low = charger plugged in (R209 100 kOhm pull-up)

// ---- Handlebar cable (J701): all active LOW, pulled up on the board ------------
constexpr uint8_t BRAKE_L       = 7;   // D4, DRV5032FC open drain, 4.7 kOhm pull-up
constexpr uint8_t BUTTON_LEFT   = 8;   // D5
constexpr uint8_t BUTTON_HZRD   = 9;   // D6
constexpr uint8_t BUTTON_RIGHT  = 10;  // D7
constexpr uint8_t BRAKE_R       = 17;  // D8, DRV5032FC open drain, 4.7 kOhm pull-up
constexpr uint8_t HANDLEBAR_PINS[] = {BRAKE_L, BUTTON_LEFT, BUTTON_HZRD, BUTTON_RIGHT, BRAKE_R};  // 10 kOhm pull-ups on buttons

// ---- User interface (same pins as the helmet) ---------------------------------
constexpr uint8_t BATT_BUTTON   = 18;  // D9, active low, internal pull-up only
constexpr uint8_t BATT_LED_1    = 21;  // D10, green
constexpr uint8_t BATT_LED_2    = 38;  // D11, green
constexpr uint8_t STATUS_LED    = 47;  // D12, red

// ---- I2C: one bus, MAX17048 + LP5569, 2.2 kOhm pull-ups to the Nano's 3.3 V ---
constexpr uint8_t I2C_SDA       = 1;   // A0
constexpr uint8_t I2C_SCL       = 2;   // A1
constexpr uint8_t GAUGE_INT     = 4;   // A3, MAX17048 ALRT, R404 10 kOhm pull-up

// ---- Radar K-MD7 ---------------------------------------------------------------
constexpr uint8_t RADAR_EN      = 11;  // A4, TPS22917 ON, R504 100 kOhm pull-down
constexpr uint8_t DETECTION     = 12;  // A5, radar detection output via U503 buffer
constexpr uint8_t RADAR_RX      = 13;  // A6, Nano TX -> R502 1 kOhm -> radar receive
constexpr uint8_t RADAR_TX      = 14;  // A7, radar transmit -> U502 buffer -> Nano RX

// ---- Unconnected: GPIO 48 (D13) drives the Nano LED, pulled down. -------------
constexpr uint8_t SPARE_PINS[]  = {48};
// Never touch: GPIO 3 (A2), 46 (B0), 0 (B1), 45 (strapping pins / Nano RGB LED).

// ---- I2C addresses (7-bit) ----------------------------------------------------
constexpr uint8_t ADDR_MAX17048 = 0x36;  // MAX17048 ds "Slave Address"
// LP5569 address: cfg::LP5569_I2C_ADDR (config.h), depends on the part variant.

// Drive one load-enable low with no high glitch (output latch set first).
inline void drive_low(uint8_t gpio) {
  gpio_set_level((gpio_num_t)gpio, 0);
  pinMode(gpio, OUTPUT);
  digitalWrite(gpio, LOW);
  gpio_hold_dis((gpio_num_t)gpio);
}

// Radar off and LED driver off, from any task (boot, backstop, forced off).
// The Nano's TX into the radar goes low too, so nothing back-powers the
// unpowered radar through R502 (seatpost-board.md 9, power-off order).
inline void loads_drive_low() {
  drive_low(RADAR_EN);
  drive_low(LED_EN);
  drive_low(RADAR_RX);
  gpio_deep_sleep_hold_dis();
}

inline void loads_hold_low_for_sleep() {
  loads_drive_low();
  gpio_hold_en((gpio_num_t)RADAR_EN);
  gpio_hold_en((gpio_num_t)LED_EN);
  gpio_hold_en((gpio_num_t)RADAR_RX);
  gpio_deep_sleep_hold_en();
}

inline void release_wake_pins() {
  rtc_gpio_deinit((gpio_num_t)BATT_BUTTON);
  rtc_gpio_deinit((gpio_num_t)VBUS_DET);
}

}  // namespace pins
