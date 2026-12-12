// =============================================================================
// lp5569.cpp - see lp5569.h for the module header
// =============================================================================
#include "lp5569.h"
#include "lp5569_regs.h"
#include "config.h"
#include "log.h"
#include "i2c_bus.h"

namespace lp5569 {

static const char *TAG = "lp5569";
static const i2c_bus::Bus BUS = i2c_bus::BUS_MAIN;

static bool wr(uint8_t r, uint8_t v) {
  return i2c_bus::write_reg(BUS, cfg::LP5569_I2C_ADDR, r, &v, 1) == i2c_bus::I2C_OK;
}

static bool rd(uint8_t r, uint8_t *v) {
  return i2c_bus::read_reg(BUS, cfg::LP5569_I2C_ADDR, r, v, 1) == i2c_bus::I2C_OK;
}

static bool fail(const char **step, const char *what) {
  if (step != nullptr) {
    *step = what;
  }
  return false;
}

bool start(const uint8_t current[CH_COUNT], const char **step) {
  using namespace reg;
  // MISC with the chip still disabled: internal clock (the CLK pin is grounded),
  // charge pump off (CP_MODE = 00: the LED anodes are on +BATT, the pump pins
  // are unconnected), auto-increment for the 9-byte PWM write. The two
  // power-save bits stay off so a hazard flash never waits for a wake-up.
  const uint8_t misc = MISC_INTERNAL_CLK | MISC_AUTO_INC;
  if (!wr(CONFIG, 0x00)) {
    return fail(step, "CONFIG=0 (not answering?)");
  }
  if (!wr(MISC, misc)) {
    return fail(step, "MISC write");
  }
  // EN_CLK_OUT must stay 0 (brake-lights.md 11): the CLK pin is tied to ground.
  uint8_t io = 0;
  if (!rd(IO_CONTROL, &io)) {
    return fail(step, "IO_CONTROL read");
  }
  if ((io & IO_CONTROL_CLK_OUT) != 0 && !wr(IO_CONTROL, (uint8_t)(io & ~IO_CONTROL_CLK_OUT))) {
    return fail(step, "IO_CONTROL write");
  }
  if (i2c_bus::write_reg(BUS, cfg::LP5569_I2C_ADDR, CURRENT_BASE, current, CH_COUNT) != i2c_bus::I2C_OK) {
    return fail(step, "CURRENT write");
  }
  const uint8_t zero[CH_COUNT] = {};
  if (!set_pwm(zero)) {
    return fail(step, "PWM clear");
  }
  if (!wr(CONFIG, CONFIG_CHIP_EN)) {
    return fail(step, "CHIP_EN write");
  }
  // Bounded wait for the internal start-up to finish (kernel driver polls the
  // same bit). Runs in the lights task: vTaskDelay yields, no busy loop.
  const uint32_t t0 = millis();
  uint8_t status = STATUS_STARTUP_BUSY;
  for (;;) {
    if (!rd(STATUS, &status)) {
      return fail(step, "STATUS read");
    }
    if ((status & STATUS_STARTUP_BUSY) == 0) {
      break;
    }
    if ((millis() - t0) >= cfg::LP5569_STARTUP_POLL_MS) {
      return fail(step, "STARTUP_BUSY did not clear");
    }
    vTaskDelay(1);
  }
  // Read back what was written: a different part at this address, or a write
  // the chip ignored, shows up here instead of as dark lights.
  uint8_t cfg_rb = 0, misc_rb = 0, cur0 = 0;
  if (!rd(CONFIG, &cfg_rb) || !rd(MISC, &misc_rb) || !rd(CURRENT_BASE, &cur0)) {
    return fail(step, "read-back");
  }
  if ((cfg_rb & CONFIG_CHIP_EN) == 0 || (misc_rb & (MISC_INTERNAL_CLK | MISC_AUTO_INC | MISC_CP_MODE_MASK))
                                            != (MISC_INTERNAL_CLK | MISC_AUTO_INC)
      || cur0 != current[0]) {
    LOGW(TAG, "read-back CONFIG 0x%02X MISC 0x%02X CURRENT0 %u", cfg_rb, misc_rb, cur0);
    return fail(step, "read-back mismatch");
  }
  // Bring-up information only: the output-enable registers are not written.
  uint8_t en_msb = 0, en_lsb = 0;
  if (rd(ENABLE_LEDS_MSB, &en_msb) && rd(ENABLE_LEDS_LSB, &en_lsb)) {
    LOGD(TAG, "output enable 0x04 = 0x%02X, 0x05 = 0x%02X", en_msb, en_lsb);
  }
  return true;
}

bool set_pwm(const uint8_t pwm[CH_COUNT]) {
  return i2c_bus::write_reg(BUS, cfg::LP5569_I2C_ADDR, reg::PWM_BASE, pwm, CH_COUNT) == i2c_bus::I2C_OK;
}

bool still_enabled() {
  uint8_t v = 0;
  return rd(reg::CONFIG, &v) && (v & reg::CONFIG_CHIP_EN) != 0;
}

}  // namespace lp5569
