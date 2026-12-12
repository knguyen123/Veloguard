// =============================================================================
// lp5569.h - register-level driver for the LP5569 9-channel LED driver
//
// Purpose : bring the chip up for direct PWM control and set the nine PWM
//           values in one transaction.
// Owns    : nothing; a set of functions used only by the lights task. LED_EN
//           itself belongs to the lights task.
// Depends : config.h, lp5569_regs.h, i2c_bus.h, log.h.
// Failure : every call returns false on an I2C error or a wrong read-back. The
//           lights task then drops LED_EN (which resets the chip) and retries.
//
// Which output drives which LED is not decided here: see RED_CH / LEFT_CH /
// RIGHT_CH in config.h.
// Start-up order (brake-lights.md 11, kernel driver): LED_EN high, wait
// >= 3 ms (caller), internal clock on with CHIP_EN = 0, charge pump off,
// clock output off, currents, then CHIP_EN and wait for STARTUP_BUSY to clear.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace lp5569 {

constexpr uint8_t CH_COUNT       = 9;

// Caller has raised LED_EN and waited LP5569_EN_TO_I2C_MS. current[] is the
// per-output current (0.1 mA steps). Blocks for at most LP5569_STARTUP_POLL_MS
// (bounded poll, yields while waiting). All PWM = 0 on return. *step names the
// failing step for the log.
bool start(const uint8_t current[CH_COUNT], const char **step);

// All nine PWM registers in one auto-increment write.
bool set_pwm(const uint8_t pwm[CH_COUNT]);

// Cheap "is it still configured?" check: CONFIG still has CHIP_EN set.
// False after an I2C error or if the chip reset itself.
bool still_enabled();

}  // namespace lp5569
