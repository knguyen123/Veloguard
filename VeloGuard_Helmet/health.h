// =============================================================================
// health.h - one health record per module
//
// Purpose : a single table that says, for every module, whether it is running,
//           when it last proved it was alive, and what last went wrong.
// Owns    : the health table.
// Depends : config.h, log.h.
// Failure : none of its own. If a task stops calling beat(), the supervisor
//           marks that module stale and it reads as FAILED.
//
// Who writes what: each module sets its own state, heartbeat and errors.
// Only the supervisor calls check_heartbeats() and log_table().
// =============================================================================
#pragma once
#include <Arduino.h>

namespace health {

enum Module : uint8_t {
  MOD_HAPTICS = 0,  // haptics task: drivers, EN lines, pattern player
  MOD_POWER,        // power task: permission, cutoff, sleep, LEDs
  MOD_GAUGE,        // MAX17048 (owned by the power task)
  MOD_LINK,         // link task: parser, link-loss timer
  MOD_LINK_BLE,     // Bluetooth peripheral
  MOD_LINK_WIRED,   // wired fallback
  MOD_I2C_RIGHT,    // bus "Wire":  right driver + gauge
  MOD_I2C_LEFT,     // bus "Wire1": left driver
  MOD_SUPERVISOR,   // Arduino loop task
  MOD_CONSOLE,      // USB debug console
  MOD_COUNT
};

// ST_ prefix: the Arduino core defines DISABLED as a macro, and the chip ROM
// headers already use OK.
enum State : uint8_t { ST_DISABLED = 0, ST_STARTING, ST_OK, ST_DEGRADED, ST_FAILED };

void begin();  // every module starts as ST_DISABLED until its begin() says otherwise

void set_state(Module m, State s);
void beat(Module m);  // "I am alive": call once per task loop pass
void error(Module m, const char *fmt, ...)  // count it, keep the text, log it
  __attribute__((format(printf, 2, 3)));

// Tell the supervisor this module has a task that must beat at least this often.
void expect_heartbeat(Module m, uint32_t stale_after_ms);

// State as others should see it: ST_FAILED if the heartbeat is stale.
State effective_state(Module m);
uint32_t error_count(Module m);

const char *module_name(Module m);
const char *state_name(State s);

// --- supervisor task only ---
void check_heartbeats(uint32_t now_ms);
void log_table();                         // one log line per module
void summary(char *buf, size_t buf_len);  // one compact line, e.g. "haptics=OK power=OK ..."

}  // namespace health
