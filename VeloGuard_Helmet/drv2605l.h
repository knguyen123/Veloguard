// =============================================================================
// drv2605l.h - register-level driver for one DRV2605L on a given I2C bus
//
// Purpose : configure the driver for the VL120628H motor, load and fire
//           library effects, standby, calibration steps, register dump.
// Owns    : nothing; one Drv value per driver, used only by the haptics task.
// Depends : config.h, i2c_bus.h, drv2605l_regs.h.
// Failure : every call returns false on any I2C error. The caller (haptics)
//           decides what to do; nothing here retries or waits on its own.
//
// Rules   : EN must already be high for register access (datasheet 8.4.1.3:
//           with EN low the device may acknowledge but cannot be read or
//           written). The one-time memory is never programmed: write_reg()
//           refuses any write to CONTROL4 with bit 0 set.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"
#include "i2c_bus.h"

namespace drv2605l {

struct Drv {
  i2c_bus::Bus bus;
  const char *name;  // "right" / "left"
};

bool read_reg(const Drv &d, uint8_t reg, uint8_t *value);
bool write_reg(const Drv &d, uint8_t reg, uint8_t value);

// Read STATUS and check DEVICE_ID = 7 (DRV2605L). Reading clears the latched
// flags (8.6.1), so the value is returned for logging.
bool identify(const Drv &d, uint8_t *status);

// Full configuration after EN goes high: rated voltage, clamp, feedback,
// controls, library, stored calibration (or chip defaults if not yet
// calibrated), then standby. Reads back the key registers.
bool configure(const Drv &d, const cfg::DrvCal &cal);

// LIBRARY_SEL still 6? A brownout resets every register to its default
// (8.3.12.4), which this catches before a pattern plays.
bool config_intact(const Drv &d);

bool standby(const Drv &d);   // MODE = standby, internal trigger (stops any waveform)
bool ready(const Drv &d);     // MODE = 0x00: out of standby, internal trigger
bool load_sequence(const Drv &d, const uint8_t seq[8]);  // 0x04..0x0B in one write
bool go(const Drv &d);        // GO = 1
bool cancel(const Drv &d);    // GO = 0 (8.6.6: clearing GO cancels the sequence)
bool is_busy(const Drv &d, bool *busy);  // GO still 1?

void log_dump(const Drv &d);  // registers 0x00..0x22

}  // namespace drv2605l
