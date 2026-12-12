// =============================================================================
// radar_start.cpp - the K-MD7 start-up command sequence (radar task only)
//
// Purpose : from "radar just powered" to "radar streaming TDAT + DONE".
// Owns    : the settings table.
// Depends : config.h, pins.h, log.h, kmd7.h, radar_internal.h.
// Failure : a missing response within RADAR_RESP_TIMEOUT_MS, no answer to
//           INIT within RADAR_BOOT_TIMEOUT_MS, or RDOT refused: fail() powers
//           the radar off and schedules a retry. A refused setting is logged
//           and skipped (it is a configuration mistake, not a radar fault).
//
// Sequence (K-MD7 ds chapter 5, Table 11):
//   S_SETTLE     RADAR_EN high, wait RADAR_EN_SETTLE_MS, attach the UART pins
//   S_INIT       INIT (115200) every RADAR_INIT_RETRY_MS until RESP OK
//                (the boot time is not in the data sheet)
//   S_GET_PARAMS GRPS -> RESP + RPST; find the settings that differ
//   S_SET_PARAM  one command per differing setting, each waits for its RESP
//   S_VERIFY     GRPS once more; a mismatch is logged (VERIFY RPST offsets)
//   S_STREAM     RDOT with TDAT + DONE -> RESP OK -> running
// Settings are written only when they differ, so a radar that keeps its
// settings is not rewritten on every start. VERIFY: whether the K-MD7 stores
// settings in flash (the data sheet does not say).
// =============================================================================
#include "radar_internal.h"
#include "config.h"
#include "pins.h"
#include "log.h"

namespace radar {

#if FEATURE_RADAR

static const char *TAG = "radar";

struct Setting {
  char cmd[5];
  uint8_t offset;
  uint8_t value;
};
// Range and speed first: the zone limits are percentages of them.
static const Setting SETTINGS[] = {
  {"RRAI", kmd7::rpst::RANGE, cfg::RADAR_RANGE_SETTING},
  {"RSPI", kmd7::rpst::SPEED, cfg::RADAR_SPEED_SETTING},
  {"DEDI", kmd7::rpst::DEDI, cfg::RADAR_DIRECTION_FILTER},
  {"THOF", kmd7::rpst::THOF, cfg::RADAR_THRESHOLD_DB},
  {"TRFT", kmd7::rpst::TRFT, cfg::RADAR_TRACK_FILTER},
  {"MIRA", kmd7::rpst::MIRA, cfg::RADAR_ZONE_MIN_PCT},
  {"MARA", kmd7::rpst::MARA, cfg::RADAR_ZONE_MAX_PCT},
  {"MIAN", kmd7::rpst::MIAN, (uint8_t)cfg::RADAR_ZONE_MIN_DEG},
  {"MAAN", kmd7::rpst::MAAN, (uint8_t)cfg::RADAR_ZONE_MAX_DEG},
};
static const uint8_t SETTING_COUNT = sizeof(SETTINGS) / sizeof(SETTINGS[0]);

// Next setting at or after `from` that differs from the radar's parameters.
static uint8_t next_differing(uint8_t from) {
  for (uint8_t i = from; i < SETTING_COUNT; i++) {
    if (g.rpst[SETTINGS[i].offset] != SETTINGS[i].value) {
      return i;
    }
  }
  return SETTING_COUNT;
}

// True once the RESP for the last command has arrived; fails on a timeout.
static bool resp_ready(uint32_t now, const char *what) {
  if (!g.waiting_resp) {
    return true;
  }
  if ((now - g.last_tx_ms) >= cfg::RADAR_RESP_TIMEOUT_MS) {
    char why[40];
    snprintf(why, sizeof(why), "no response to %s", what);
    fail(now, why);
  }
  return false;
}

static void send_init(uint32_t now) {
  const uint8_t baud = 0;  // 0 = 115200 (K-MD7 ds Table 11)
  (void)send("INIT", &baud, 1, now);
}

static void read_params(Step next, uint32_t now) {
  g.have_rpst = false;
  (void)send("GRPS", nullptr, 0, now);
  go(next, now);
}

static void start_streaming(uint32_t now) {
  const uint8_t out = kmd7::OUT_TDAT | kmd7::OUT_DONE;  // 0x28
  (void)send("RDOT", &out, 1, now);
  go(S_STREAM, now);
}

// GRPS answered: RESP first, then RPST. True when RPST is in.
static bool params_in(uint32_t now) {
  if (!resp_ready(now, "GRPS")) {
    return false;
  }
  if (!g.have_rpst && (now - g.step_ms) >= cfg::RADAR_RESP_TIMEOUT_MS) {
    fail(now, "no RPST after GRPS");
  }
  return g.have_rpst;
}

void start_step(uint32_t now) {
  const uint32_t in_step = now - g.step_ms;
  switch (g.step) {
    case S_SETTLE:
      if (in_step >= cfg::RADAR_EN_SETTLE_MS) {
        uart_flush_input(PORT);
        // Re-attach TX (the power-off made it a plain low GPIO) and RX.
        if (uart_set_pin(PORT, pins::RADAR_RX, pins::RADAR_TX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
          fail(now, "uart_set_pin failed");
          return;
        }
        send_init(now);
        go(S_INIT, now);
      }
      return;
    case S_INIT:
      if (g.resp == kmd7::RESP_OK) {
        read_params(S_GET_PARAMS, now);
      } else if (in_step >= cfg::RADAR_BOOT_TIMEOUT_MS) {
        fail(now, g.resp > 0 ? "INIT refused" : "no answer to INIT");
      } else if ((now - g.last_tx_ms) >= cfg::RADAR_INIT_RETRY_MS) {
        send_init(now);
      }
      return;
    case S_GET_PARAMS:
      if (!params_in(now)) {
        return;
      }
      g.setting = next_differing(0);
      if (g.setting == SETTING_COUNT) {
        LOGI(TAG, "settings already as configured");
        start_streaming(now);
      } else {
        go(S_SET_PARAM, now);
        (void)send(SETTINGS[g.setting].cmd, &SETTINGS[g.setting].value, 1, now);
      }
      return;
    case S_SET_PARAM: {
      const Setting &st = SETTINGS[g.setting];
      if (!resp_ready(now, st.cmd)) {
        return;
      }
      LOGI(TAG, "%s %d -> %d: %s", st.cmd, (int8_t)g.rpst[st.offset], (int8_t)st.value,
           kmd7::resp_name((uint8_t)g.resp));
      g.setting = next_differing(g.setting + 1);
      if (g.setting < SETTING_COUNT) {
        (void)send(SETTINGS[g.setting].cmd, &SETTINGS[g.setting].value, 1, now);
      } else {
        read_params(S_VERIFY, now);  // read back once
      }
      return;
    }
    case S_VERIFY: {
      if (!params_in(now)) {
        return;
      }
      const uint8_t bad = next_differing(0);
      if (bad < SETTING_COUNT) {
        LOGW(TAG, "%s still reads %d after writing %d (VERIFY: RPST offsets in kmd7.h)", SETTINGS[bad].cmd,
             (int8_t)g.rpst[SETTINGS[bad].offset], (int8_t)SETTINGS[bad].value);
      }
      start_streaming(now);
      return;
    }
    case S_STREAM:
      if (!resp_ready(now, "RDOT")) {
        return;
      }
      if (g.resp != kmd7::RESP_OK) {
        fail(now, "RDOT refused");
        return;
      }
      on_streaming(now);
      return;
    default:
      return;  // S_OFF and S_RUNNING are handled in radar.cpp
  }
}

#endif  // FEATURE_RADAR

}  // namespace radar
