// =============================================================================
// max17048.cpp - see max17048.h for the module header
// =============================================================================
#include "max17048.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "i2c_bus.h"

namespace max17048 {

static const char *TAG = "gauge";
static const i2c_bus::Bus BUS = i2c_bus::BUS_RIGHT;  // shares "Wire" with the right driver

// MAX17048 ds, "Read Data Protocol": both register bytes in one transaction,
// most significant byte first.
static bool read16(uint8_t reg, uint16_t *value) {
  uint8_t b[2];
  if (i2c_bus::read_reg(BUS, pins::ADDR_MAX17048, reg, b, 2) != i2c_bus::I2C_OK) {
    return false;
  }
  *value = (uint16_t)((b[0] << 8) | b[1]);
  return true;
}

// MAX17048 ds, "Register Summary": 8-bit writes have no effect; always write
// the whole 16-bit word.
static bool write16(uint8_t reg, uint16_t value) {
  const uint8_t b[2] = {(uint8_t)(value >> 8), (uint8_t)(value & 0xFF)};
  return i2c_bus::write_reg(BUS, pins::ADDR_MAX17048, reg, b, 2) == i2c_bus::I2C_OK;
}

bool identify(uint16_t *version) {
  uint16_t v = 0;
  if (!read16(REG_VERSION, &v)) {
    return false;
  }
  if (version != nullptr) {
    *version = v;
  }
  // Table 2: VERSION default "0x001_" (last digit is the production version).
  return (v & 0xFFF0) == 0x0010;
}

bool configure_running(uint16_t cutoff_mv) {
  // VALRT.MIN in the high byte, 20 mV per bit (Figure 11). VALRT.MAX = 0xFF
  // (5.1 V) means the overvoltage alert never fires.
  const uint16_t min_code = (uint16_t)(cutoff_mv / 20);
  const uint16_t valrt = (uint16_t)((min_code & 0xFF) << 8) | 0x00FF;
  bool ok = write16(REG_HIBRT, HIBRT_NEVER);  // 250 ms updates ("VCELL Register")
  ok = ok && write16(REG_MODE, 0x0000);       // Figure 8: EnSleep (bit 13) and Quick-Start off
  ok = ok && write16(REG_VALRT, valrt);
  ok = ok && clear_alerts();                  // also clears RI ("STATUS Register": RI set at power-up)
  uint16_t check = 0;
  ok = ok && read16(REG_VALRT, &check) && check == valrt;
  return ok;
}

bool read_vcell_mv(uint16_t *mv) {
  uint16_t raw;
  if (!read16(REG_VCELL, &raw)) {
    return false;
  }
  // Table 2: 78.125 uV per bit = 5/64 mV per bit (exact, integer only).
  *mv = (uint16_t)(((uint32_t)raw * 5u) >> 6);
  return true;
}

bool read_soc_pct(uint8_t *pct) {
  uint16_t raw;
  if (!read16(REG_SOC, &raw)) {
    return false;
  }
  // "SOC Register (0x04)": high byte is whole percent. The model can report
  // a little over 100 % near full; clamp for display.
  const uint16_t whole = raw >> 8;
  *pct = (uint8_t)(whole > 100 ? 100 : whole);
  return true;
}

bool read_status(uint16_t *status) {
  return read16(REG_STATUS, status);
}

bool clear_alerts() {
  // "STATUS Register": clear the flag bits after servicing; keep EnVR as is.
  uint16_t status, config;
  if (!read16(REG_STATUS, &status) || !read16(REG_CONFIG, &config)) {
    return false;
  }
  bool ok = write16(REG_STATUS, status & (uint16_t)~STATUS_ALERT_FLAGS);
  // "Alert Interrupt": ALRT stays low until software writes CONFIG.ALRT = 0.
  ok = ok && write16(REG_CONFIG, config & (uint16_t)~CONFIG_ALRT);
  return ok;
}

bool prepare_sleep(bool hibernate) {
  // VALRT.MIN = 0: VCELL can no longer be "below the minimum", so the alert
  // cannot re-assert during sleep (VALRT Register: "alerts while VCELL < MIN").
  bool ok = write16(REG_VALRT, 0x00FF);
  ok = ok && clear_alerts();
  if (hibernate) {
    ok = ok && write16(REG_HIBRT, HIBRT_ALWAYS);  // 45 s updates, ~3-4 uA (Electrical Characteristics)
  }
  return ok;
}

void log_dump() {
  static const uint8_t REGS[] = {REG_VCELL, REG_SOC, REG_VERSION, REG_HIBRT, REG_CONFIG, REG_VALRT, REG_CRATE, REG_STATUS};
  static const char *const NAMES[] = {"VCELL", "SOC", "VERSION", "HIBRT", "CONFIG", "VALRT", "CRATE", "STATUS"};
  for (uint8_t i = 0; i < sizeof(REGS); i++) {
    uint16_t v;
    if (read16(REGS[i], &v)) {
      LOGI(TAG, "0x%02X %-7s = 0x%04X", REGS[i], NAMES[i], v);
    } else {
      LOGW(TAG, "0x%02X %-7s read failed", REGS[i], NAMES[i]);
    }
  }
  uint16_t mv;
  uint8_t pct;
  if (read_vcell_mv(&mv) && read_soc_pct(&pct)) {
    LOGI(TAG, "VCELL %u mV, SOC %u %%, GAUGE_INT (ALRT) pin = %d", mv, pct, digitalRead(pins::GAUGE_INT));
  }
}

}  // namespace max17048
