// =============================================================================
// i2c_bus.cpp - see i2c_bus.h for the module header
// =============================================================================
#include "i2c_bus.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include <Wire.h>
#include "driver/gpio.h"

namespace i2c_bus {

static const char *TAG = "i2c";
static const size_t MAX_XFER_BYTES = 16;  // longest transfer any driver here needs

struct BusCtx {
  TwoWire *wire;
  uint8_t sda;
  uint8_t scl;
  health::Module mod;
  const char *name;
  SemaphoreHandle_t mutex;
  bool started;
  uint8_t fails_in_row;
  uint32_t last_recovery_ms;
  Stats st;
};

static BusCtx s_bus[BUS_COUNT] = {
  {&Wire, pins::RIGHT_MOTOR_SDA, pins::RIGHT_MOTOR_SCL, health::MOD_I2C_RIGHT, "i2cR", nullptr, false, 0, 0, {}},
  {&Wire1, pins::LEFT_MOTOR_SDA, pins::LEFT_MOTOR_SCL, health::MOD_I2C_LEFT, "i2cL", nullptr, false, 0, 0, {}},
};

const char *bus_name(Bus bus) {
  return (bus < BUS_COUNT) ? s_bus[bus].name : "?";
}

const char *result_name(Result r) {
  static const char *const NAMES[] = {"OK", "NO_DEVICE", "FAIL", "TIMEOUT", "BUS_LOW", "LOCK_TIMEOUT", "BAD_ARG", "NOT_STARTED"};
  return (r <= I2C_NOT_STARTED) ? NAMES[r] : "?";
}

// The core's Wire.begin() turns the ESP32's internal pull-ups on. They pull to
// the Nano's fixed 3.3 V, which can sit above a low cell, so they go off again
// at once and after every restart of the bus.
static void pullups_off(const BusCtx &b) {
  if (gpio_pullup_dis((gpio_num_t)b.sda) != ESP_OK || gpio_pullup_dis((gpio_num_t)b.scl) != ESP_OK) {
    health::error(b.mod, "could not switch internal pull-ups off");
  }
}

static bool start(BusCtx &b) {
  b.started = b.wire->begin((int)b.sda, (int)b.scl, cfg::I2C_FREQ_HZ);
  pullups_off(b);  // even if begin() failed part-way, the pins may be configured
  if (b.started) {
    b.wire->setTimeOut(cfg::I2C_TXN_TIMEOUT_MS);  // core default is 50 ms
  }
  return b.started;
}

static bool lock(BusCtx &b) {
  if (b.mutex != nullptr && xSemaphoreTake(b.mutex, pdMS_TO_TICKS(cfg::I2C_LOCK_TIMEOUT_MS)) == pdTRUE) {
    return true;
  }
  b.st.lock_timeouts++;
  return false;
}

// 9 clock pulses free a device that is holding SDA low in the middle of a byte;
// the stop condition then returns every device to idle. Open-drain outputs
// with no pull-up: this code can pull a line low or release it, never drive it
// high. Uses Wire.end()/begin(), which allocate inside the core (rare path).
static Result recover_locked(BusCtx &b) {
  const uint32_t t0 = micros();
  const uint32_t half = cfg::I2C_RECOVERY_HALF_PERIOD_US;
  b.last_recovery_ms = millis();
  b.st.recoveries++;
  if (b.started && !b.wire->end()) {
    LOGW(TAG, "%s: Wire.end() failed", b.name);
  }
  b.started = false;
  gpio_set_level((gpio_num_t)b.sda, 1);  // "released" before the pins become outputs
  gpio_set_level((gpio_num_t)b.scl, 1);
  pinMode(b.sda, OUTPUT_OPEN_DRAIN);
  pinMode(b.scl, OUTPUT_OPEN_DRAIN);
  pullups_off(b);
  delayMicroseconds(half);
  const bool scl_free = gpio_get_level((gpio_num_t)b.scl) == 1;
  if (scl_free) {
    for (uint8_t i = 0; i < 9; i++) {
      digitalWrite(b.scl, LOW);
      delayMicroseconds(half);
      digitalWrite(b.scl, HIGH);
      delayMicroseconds(half);
    }
    digitalWrite(b.scl, LOW);  // stop condition: SDA rises while SCL is high
    delayMicroseconds(half);
    digitalWrite(b.sda, LOW);
    delayMicroseconds(half);
    digitalWrite(b.scl, HIGH);
    delayMicroseconds(half);
    digitalWrite(b.sda, HIGH);
    delayMicroseconds(half);
  }
  const bool restarted = start(b);
  const bool idle = gpio_get_level((gpio_num_t)b.sda) == 1 && gpio_get_level((gpio_num_t)b.scl) == 1;
  LOGW(TAG, "%s: recovery #%lu %s in %lu us (restart %s, lines %s)", b.name, (unsigned long)b.st.recoveries,
       scl_free ? "clocked" : "skipped: SCL held low", (unsigned long)(micros() - t0), restarted ? "ok" : "FAILED",
       idle ? "high" : "LOW");
  if (!restarted) {
    return I2C_NOT_STARTED;
  }
  return idle ? I2C_OK : I2C_BUS_LOW;
}

// One transaction on the wire. Caller holds the bus mutex.
static Result raw(BusCtx &b, uint8_t addr, const uint8_t *wr, size_t wr_len, uint8_t *rd, size_t rd_len) {
  if (!b.started) {
    return I2C_NOT_STARTED;
  }
  // Both lines must idle high. Checking first turns "no cell, so no pull-up
  // supply" into an instant, clearly named error instead of a timeout.
  if (gpio_get_level((gpio_num_t)b.scl) == 0 || gpio_get_level((gpio_num_t)b.sda) == 0) {
    return I2C_BUS_LOW;
  }
  TwoWire &w = *b.wire;
  uint8_t err;
  w.beginTransmission(addr);
  const size_t queued = (wr_len > 0) ? w.write(wr, wr_len) : 0;
  if (rd_len == 0) {
    err = w.endTransmission(true);
  } else {
    (void)w.endTransmission(false);  // the core defers this and sends it with the read
    const size_t got = w.requestFrom(addr, rd_len, true);
    err = (got == rd_len) ? 0 : 4;
    for (size_t i = 0; i < got && i < rd_len; i++) {
      rd[i] = (uint8_t)w.read();
    }
  }
  if (queued != wr_len) {  // cannot happen: lengths are checked against MAX_XFER_BYTES
    return I2C_FAIL;
  }
  switch (err) {
    case 0: return I2C_OK;
    case 2: return I2C_NO_DEVICE;
    case 5: return I2C_TIMEOUT;
    default: break;
  }
  // The core reports "address not acknowledged" during a data transfer as a
  // generic error. One address-only probe tells an absent device (normal for
  // a driver with EN low or a missing cell) from a real bus fault.
  w.beginTransmission(addr);
  err = w.endTransmission(true);
  if (err == 2) {
    return I2C_NO_DEVICE;
  }
  return (err == 5) ? I2C_TIMEOUT : I2C_FAIL;
}

// Book-keeping after every transaction. Caller holds the bus mutex.
static Result finish(BusCtx &b, Result r, uint32_t t0_us) {
  const uint32_t us = micros() - t0_us;
  if (us > b.st.max_txn_us) {
    b.st.max_txn_us = us;
  }
  if (r == I2C_OK) {
    b.st.ok++;
    if (b.fails_in_row != 0) {
      b.fails_in_row = 0;
      health::set_state(b.mod, health::ST_OK);
    }
    return r;
  }
  if (r == I2C_NO_DEVICE) {  // the bus worked; the device just is not there
    b.st.no_device++;
    return r;
  }
  b.st.errors++;
  if (b.fails_in_row < 255) {
    b.fails_in_row++;
  }
  const bool scl_low = gpio_get_level((gpio_num_t)b.scl) == 0;
  if (b.fails_in_row == 1) {  // log the start of a streak, not every failure
    health::error(b.mod, "%s%s", result_name(r), scl_low ? ": SCL low (no cell or pull-up rail off?)" : "");
  }
  health::set_state(b.mod, (r == I2C_BUS_LOW) ? health::ST_FAILED : health::ST_DEGRADED);
  // Recovery cannot help when SCL itself is low (no pull-up supply), so skip it.
  if (!scl_low && b.fails_in_row >= cfg::I2C_FAILS_BEFORE_RECOVERY
      && (millis() - b.last_recovery_ms) >= cfg::I2C_RECOVERY_MIN_INTERVAL_MS) {
    recover_locked(b);
  }
  return r;
}

static Result transact(Bus bus, uint8_t addr, const uint8_t *wr, size_t wr_len, uint8_t *rd, size_t rd_len) {
  if (bus >= BUS_COUNT || addr > 0x7F || wr_len > MAX_XFER_BYTES || rd_len > MAX_XFER_BYTES
      || (wr_len > 0 && wr == nullptr) || (rd_len > 0 && (rd == nullptr || wr_len == 0))) {
    return I2C_BAD_ARG;
  }
  BusCtx &b = s_bus[bus];
  if (!lock(b)) {
    return I2C_LOCK_TIMEOUT;
  }
  const uint32_t t0 = micros();
  const Result r = finish(b, raw(b, addr, wr, wr_len, rd, rd_len), t0);
  xSemaphoreGive(b.mutex);
  return r;
}

bool begin() {
  bool all_ok = true;
  for (uint8_t i = 0; i < BUS_COUNT; i++) {
    BusCtx &b = s_bus[i];
    b.mutex = xSemaphoreCreateMutex();  // mutex, not binary: gives priority inheritance
    const bool ok = (b.mutex != nullptr) && start(b);
    health::set_state(b.mod, ok ? health::ST_OK : health::ST_FAILED);
    if (!ok) {
      health::error(b.mod, "bus start failed");
      all_ok = false;
    }
    LOGI(TAG, "%s: SDA GPIO %u = %d, SCL GPIO %u = %d (both should read 1)", b.name, b.sda,
         gpio_get_level((gpio_num_t)b.sda), b.scl, gpio_get_level((gpio_num_t)b.scl));
  }
  // The core allocates a small record the first time an address is used. Touch
  // the three known devices now so that happens inside setup(), not in a task.
  // A one-byte write only sets a register pointer. The result is ignored and
  // kept out of the statistics: a driver with EN low is expected to refuse it.
  const uint8_t reg0 = 0x00;
  (void)raw(s_bus[BUS_RIGHT], pins::ADDR_MAX17048, &reg0, 1, nullptr, 0);
  (void)raw(s_bus[BUS_RIGHT], pins::ADDR_DRV2605L, &reg0, 1, nullptr, 0);
  (void)raw(s_bus[BUS_LEFT], pins::ADDR_DRV2605L, &reg0, 1, nullptr, 0);
  return all_ok;
}

Result write(Bus bus, uint8_t addr, const uint8_t *data, size_t len) {
  return transact(bus, addr, data, len, nullptr, 0);
}

Result write_read(Bus bus, uint8_t addr, const uint8_t *wr, size_t wr_len, uint8_t *rd, size_t rd_len) {
  return transact(bus, addr, wr, wr_len, rd, rd_len);
}

Result probe(Bus bus, uint8_t addr) {
  return transact(bus, addr, nullptr, 0, nullptr, 0);
}

Result write_reg(Bus bus, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len) {
  uint8_t buf[9];
  if (len > sizeof(buf) - 1 || (len > 0 && data == nullptr)) {
    return I2C_BAD_ARG;
  }
  buf[0] = reg;
  memcpy(&buf[1], data, len);
  return transact(bus, addr, buf, len + 1, nullptr, 0);
}

Result read_reg(Bus bus, uint8_t addr, uint8_t reg, uint8_t *data, size_t len) {
  return transact(bus, addr, &reg, 1, data, len);
}

size_t log_scan(Bus bus, uint8_t *found, size_t found_max) {
  if (bus >= BUS_COUNT) {
    return 0;
  }
  size_t count = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    const Result r = probe(bus, addr);
    if (r == I2C_OK) {
      if (found != nullptr && count < found_max) {
        found[count] = addr;
      }
      count++;
      LOGI(TAG, "%s: found 0x%02X%s", s_bus[bus].name, addr,
           addr == pins::ADDR_MAX17048 ? " (MAX17048 gauge)" : addr == pins::ADDR_DRV2605L ? " (DRV2605L driver)" : "");
    } else if (r != I2C_NO_DEVICE) {
      // A bus fault would repeat for all 112 addresses; one report is enough.
      LOGW(TAG, "%s: scan stopped at 0x%02X: %s", s_bus[bus].name, addr, result_name(r));
      break;
    }
  }
  LOGI(TAG, "%s: scan done, %u device(s)", s_bus[bus].name, (unsigned)count);
  return count;
}

Result recover(Bus bus) {
  if (bus >= BUS_COUNT) {
    return I2C_BAD_ARG;
  }
  BusCtx &b = s_bus[bus];
  if (!lock(b)) {
    return I2C_LOCK_TIMEOUT;
  }
  const Result r = recover_locked(b);
  xSemaphoreGive(b.mutex);
  return r;
}

Stats stats(Bus bus) {
  return (bus < BUS_COUNT) ? s_bus[bus].st : Stats{};
}

}  // namespace i2c_bus
