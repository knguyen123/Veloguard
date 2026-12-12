// =============================================================================
// i2c_bus.h - the only code that touches Wire and Wire1
//
// Purpose : safe access to both I2C buses from several tasks.
// Owns    : Wire (right driver 0x5A + gauge 0x36, GPIO 7/8) and Wire1 (left
//           driver 0x5A, GPIO 11/12), one mutex per bus, the bus statistics.
// Depends : config.h, pins.h, log.h, health.h.
// Failure : every call returns a Result; nothing waits longer than the lock
//           timeout plus one transaction timeout. After repeated failures the
//           bus is recovered (9 clock pulses on SCL, stop condition, restart).
//           Health: i2cR / i2cL go DEGRADED on errors, FAILED when the lines
//           are stuck low (typical when no cell is connected, because the
//           pull-up regulators are fed from the cell).
//
// Rules   : - No other file may call Wire or Wire1 directly.
//           - The ESP32's internal pull-ups on the four bus pins are switched
//             off after every Wire.begin() and never re-enabled, so the bus
//             high level comes only from the cell-fed regulators. (No DRV2605L
//             pin may exceed its supply by more than 0.3 V.)
//           - Each call is one transaction and always ends with a stop
//             condition. DRV2605L section 8.3.11: a transaction cut short
//             while the driver is in standby can only be cleared by removing
//             its supply.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace i2c_bus {

enum Bus : uint8_t { BUS_RIGHT = 0, BUS_LEFT = 1, BUS_COUNT };

enum Result : uint8_t {
  I2C_OK = 0,
  I2C_NO_DEVICE,     // address not acknowledged (device absent, unpowered or EN low)
  I2C_FAIL,          // device answered its address but the transfer failed
  I2C_TIMEOUT,       // transaction exceeded I2C_TXN_TIMEOUT_MS
  I2C_BUS_LOW,       // SDA or SCL low before the start (no pull-up supply, or a stuck device)
  I2C_LOCK_TIMEOUT,  // another task held the bus longer than I2C_LOCK_TIMEOUT_MS
  I2C_BAD_ARG,
  I2C_NOT_STARTED
};

struct Stats {
  uint32_t ok;
  uint32_t no_device;
  uint32_t errors;
  uint32_t lock_timeouts;
  uint32_t recoveries;
  uint32_t max_txn_us;  // longest transaction seen, to check the 5 ms rule
};

bool begin();  // starts both buses, pull-ups off; false if either failed

// Write len bytes (first byte is normally the register address).
Result write(Bus bus, uint8_t addr, const uint8_t *data, size_t len);
// Write wr_len bytes, repeated start, read rd_len bytes.
Result write_read(Bus bus, uint8_t addr, const uint8_t *wr, size_t wr_len, uint8_t *rd, size_t rd_len);
// Address-only check: I2C_OK if something acknowledges.
Result probe(Bus bus, uint8_t addr);

// Convenience wrappers used by the device drivers (len <= 8).
Result write_reg(Bus bus, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len);
Result read_reg(Bus bus, uint8_t addr, uint8_t reg, uint8_t *data, size_t len);

// Probe 0x08..0x77 and log what answers. Returns the number found.
size_t log_scan(Bus bus, uint8_t *found, size_t found_max);

Result recover(Bus bus);  // 9 clock pulses + stop + restart; normally automatic
Stats stats(Bus bus);
const char *bus_name(Bus bus);
const char *result_name(Result r);

}  // namespace i2c_bus
