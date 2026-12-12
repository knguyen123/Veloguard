// =============================================================================
// drv2605l.cpp - see drv2605l.h for the module header
// =============================================================================
#include "drv2605l.h"
#include "drv2605l_regs.h"
#include "pins.h"
#include "log.h"

namespace drv2605l {

namespace R = drv2605l_regs;
static const char *TAG = "drv";

bool read_reg(const Drv &d, uint8_t reg, uint8_t *value) {
  return i2c_bus::read_reg(d.bus, pins::ADDR_DRV2605L, reg, value, 1) == i2c_bus::I2C_OK;
}

bool write_reg(const Drv &d, uint8_t reg, uint8_t value) {
  if (reg == R::CONTROL4 && (value & R::CTRL4_OTP_PROGRAM)) {
    LOGE(TAG, "%s: refused write 0x%02X to CONTROL4: would program one-time memory", d.name, value);
    return false;
  }
  return i2c_bus::write_reg(d.bus, pins::ADDR_DRV2605L, reg, &value, 1) == i2c_bus::I2C_OK;
}

bool identify(const Drv &d, uint8_t *status) {
  uint8_t s = 0;
  if (!read_reg(d, R::STATUS, &s)) {
    return false;
  }
  if (status != nullptr) {
    *status = s;
  }
  return (s >> R::STATUS_DEVICE_ID_SHIFT) == R::DEVICE_ID_DRV2605L;
}

bool configure(const Drv &d, const cfg::DrvCal &cal) {
  // Order follows 9.3.1 "Initialization Procedure": leave standby, write the
  // stored calibration (step 5 alternative: "rewrite the results from a
  // previous calibration"), select the library, set the controls, standby.
  const uint8_t clamp = cal.open_loop ? cfg::DRV_OD_CLAMP_OPEN_LOOP : cfg::DRV_OD_CLAMP;
  const uint8_t ctrl3 = cfg::DRV_CONTROL3 | (cal.open_loop ? R::CTRL3_LRA_OPEN_LOOP : 0);
  uint8_t feedback = cfg::DRV_FEEDBACK_CTRL;
  if (cal.calibrated) {
    feedback = (uint8_t)((feedback & ~R::FB_BEMF_GAIN_MASK) | (cal.bemf_gain & R::FB_BEMF_GAIN_MASK));
  }
  bool ok = write_reg(d, R::MODE, R::MODE_INTERNAL_TRIGGER);
  ok = ok && write_reg(d, R::RATED_VOLTAGE, cfg::DRV_RATED_VOLTAGE);
  ok = ok && write_reg(d, R::OD_CLAMP, clamp);
  ok = ok && write_reg(d, R::FEEDBACK_CTRL, feedback);
  if (cal.calibrated) {
    ok = ok && write_reg(d, R::A_CAL_COMP, cal.a_cal_comp);
    ok = ok && write_reg(d, R::A_CAL_BEMF, cal.a_cal_bemf);
  }
  ok = ok && write_reg(d, R::CONTROL1, cfg::DRV_CONTROL1);
  ok = ok && write_reg(d, R::CONTROL2, cfg::DRV_CONTROL2);
  ok = ok && write_reg(d, R::CONTROL3, ctrl3);
  ok = ok && write_reg(d, R::CONTROL4, cfg::DRV_CONTROL4);
  if (cal.open_loop) {
    ok = ok && write_reg(d, R::OL_LRA_PERIOD, cfg::DRV_OL_LRA_PERIOD);
  }
  ok = ok && write_reg(d, R::LIBRARY_SEL, cfg::DRV_LIBRARY);
  ok = ok && standby(d);
  if (!ok) {
    return false;
  }
  // Read back what matters most for the motor's voltage limits.
  uint8_t rated = 0, od = 0, fb = 0, lib = 0;
  ok = read_reg(d, R::RATED_VOLTAGE, &rated) && read_reg(d, R::OD_CLAMP, &od)
       && read_reg(d, R::FEEDBACK_CTRL, &fb) && read_reg(d, R::LIBRARY_SEL, &lib);
  if (!ok || rated != cfg::DRV_RATED_VOLTAGE || od != clamp || fb != feedback || (lib & 0x07) != cfg::DRV_LIBRARY) {
    LOGE(TAG, "%s: read-back mismatch (rated 0x%02X clamp 0x%02X fb 0x%02X lib %u)", d.name, rated, od, fb, lib);
    return false;
  }
  return true;
}

bool config_intact(const Drv &d) {
  uint8_t lib = 0;
  return read_reg(d, R::LIBRARY_SEL, &lib) && (lib & 0x07) == cfg::DRV_LIBRARY;
}

bool standby(const Drv &d) {
  return write_reg(d, R::MODE, R::MODE_STANDBY_IDLE);
}

bool ready(const Drv &d) {
  return write_reg(d, R::MODE, R::MODE_INTERNAL_TRIGGER);
}

bool load_sequence(const Drv &d, const uint8_t seq[8]) {
  // 8.5.3.4: multiple-byte write with auto-increment from 0x04 to 0x0B.
  return i2c_bus::write_reg(d.bus, pins::ADDR_DRV2605L, R::WAV_SEQ1, seq, R::WAV_SEQ_COUNT) == i2c_bus::I2C_OK;
}

bool go(const Drv &d) {
  return write_reg(d, R::GO, R::GO_BIT);
}

bool cancel(const Drv &d) {
  return write_reg(d, R::GO, 0);
}

bool is_busy(const Drv &d, bool *busy) {
  uint8_t g = 0;
  if (!read_reg(d, R::GO, &g)) {
    return false;
  }
  *busy = (g & R::GO_BIT) != 0;
  return true;
}

void log_dump(const Drv &d) {
  // Reading STATUS clears DIAG_RESULT and OVER_TEMP (8.6.1).
  char line[cfg::LOG_LINE_MAX];
  for (uint8_t base = 0; base <= R::LAST_REG; base += 12) {
    size_t used = (size_t)snprintf(line, sizeof(line), "%s 0x%02X:", d.name, base);
    for (uint8_t r = base; r < base + 12 && r <= R::LAST_REG && used < sizeof(line); r++) {
      uint8_t v;
      const int n = read_reg(d, r, &v) ? snprintf(line + used, sizeof(line) - used, " %02X", v)
                                       : snprintf(line + used, sizeof(line) - used, " --");
      used += (n > 0) ? (size_t)n : 0;
    }
    LOGI(TAG, "%s", line);
  }
}

}  // namespace drv2605l
