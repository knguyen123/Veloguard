// =============================================================================
// console.cpp - see console.h for the module header
// =============================================================================
#include "console.h"
#include "link_ble.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "i2c_bus.h"
#include "link_protocol.h"  // constants only: the heartbeat character

namespace console {

#if FEATURE_CONSOLE

using namespace app_state;
static const char *TAG = "console";
static char s_line[cfg::CONSOLE_LINE_MAX];
static uint8_t s_len = 0;
static bool s_fake_hb = false;
static uint32_t s_fake_hb_ms = 0;

static void cmd_help() {
  static const char *const LINES[] = {
    "Commands:",
    "  help             this list",
    "  health           one line per module: state, heartbeat age, errors",
    "  state            driver permission, EN pins, battery, link, haptics",
    "  tasks            free stack per task",
    "  ble              print this helmet's Bluetooth address (for the seat post)",
    "  scan             probe every address on both I2C buses",
    "  i2c              transaction counters per bus",
    "  gauge            dump the MAX17048 registers",
    "  drv r|l          dump a DRV2605L's registers (EN must be high)",
    "  cal r|l          auto-calibrate one motor (mounted in the helmet!)",
    "  play <name>      left | right | both | lost | lowbatt",
    "  stop             stop the pattern playing",
    "  inject <c>       pretend the seat post sent character c (L R B H ...)",
    "  fakehb on|off    console sends 'H' every 500 ms (link up without a seat post)",
    "  mute on|off      ignore Bluetooth and wired input (test link loss)",
    "  off              low-power off, same as a long button press",
  };
  for (const char *line : LINES) {
    vglog::direct("%s\r\n", line);
  }
}

static void cmd_state() {
  DenyReason why;
  const bool allowed = drivers_allowed_now(&why);
  LOGI(TAG, "drivers %s, forced off %s, shutdown %s", allowed ? "ALLOWED" : deny_name(why),
       drivers_forced_off() ? "YES" : "no", shutdown_name(shutdown_requested()));
  LOGI(TAG, "EN pins: right GPIO %u = %d, left GPIO %u = %d", pins::RIGHT_MOTOR_EN, digitalRead(pins::RIGHT_MOTOR_EN),
       pins::LEFT_MOTOR_EN, digitalRead(pins::LEFT_MOTOR_EN));
  const Battery b = get_battery();
  LOGI(TAG, "battery: %s%u mV, %u %%, reading %lu ms old, charging %s", b.valid ? "" : "(no reading yet) ", b.vcell_mv,
       b.soc_pct, (unsigned long)(b.valid ? millis() - b.stamp_ms : 0), b.charging ? "yes" : "no");
  const Link l = get_link();
  LOGI(TAG, "link: %s, Bluetooth %s, commands %lu, ignored %lu, duplicates %lu%s", link_state_name(l.state),
       l.ble_connected ? "connected" : "not connected", (unsigned long)l.valid_commands, (unsigned long)l.ignored_bytes,
       (unsigned long)l.duplicates_dropped, link_muted() ? " (MUTED)" : "");
  const Haptics h = get_haptics();
  LOGI(TAG, "haptics: EN %s, ready %s%s, playing %s, played %lu, dropped (off %lu, priority %lu), interrupted %lu",
       h.en_high ? "high" : "low", (h.ready_mask & 1) ? "R" : "-", (h.ready_mask & 2) ? "L" : "-",
       pattern_name(h.playing), (unsigned long)h.played, (unsigned long)h.dropped_not_allowed,
       (unsigned long)h.dropped_priority, (unsigned long)h.interrupted);
}

static void cmd_tasks() {
  for (uint8_t i = 0; i < task_count(); i++) {
    const char *name;
    TaskHandle_t handle;
    if (task_at(i, &name, &handle)) {
      LOGI(TAG, "%-8s free stack %u bytes (never used)", name, (unsigned)uxTaskGetStackHighWaterMark(handle));
    }
  }
  LOGI(TAG, "%-8s free stack %u bytes (never used)", "loop", (unsigned)uxTaskGetStackHighWaterMark(nullptr));
}

static void cmd_i2c() {
  for (uint8_t i = 0; i < i2c_bus::BUS_COUNT; i++) {
    const i2c_bus::Stats s = i2c_bus::stats((i2c_bus::Bus)i);
    LOGI(TAG, "%s: ok %lu, no-device %lu, errors %lu, lock timeouts %lu, recoveries %lu, longest %lu us",
         i2c_bus::bus_name((i2c_bus::Bus)i), (unsigned long)s.ok, (unsigned long)s.no_device,
         (unsigned long)s.errors, (unsigned long)s.lock_timeouts, (unsigned long)s.recoveries,
         (unsigned long)s.max_txn_us);
  }
}

// "r" / "l" -> motor index, 255 if neither.
static uint8_t parse_motor(const char *arg) {
  if (arg != nullptr && (arg[0] == 'r' || arg[0] == 'R') && arg[1] == '\0') {
    return MOTOR_RIGHT;
  }
  if (arg != nullptr && (arg[0] == 'l' || arg[0] == 'L') && arg[1] == '\0') {
    return MOTOR_LEFT;
  }
  return 255;
}

static int parse_on_off(const char *arg) {
  if (arg != nullptr && strcmp(arg, "on") == 0) {
    return 1;
  }
  if (arg != nullptr && strcmp(arg, "off") == 0) {
    return 0;
  }
  return -1;
}

static void queued(bool ok) {
  if (!ok) {
    vglog::direct("queue full, try again\r\n");
  }
}

static void run(char *line) {
  char *arg = strchr(line, ' ');
  if (arg != nullptr) {
    *arg++ = '\0';
    while (*arg == ' ') {
      arg++;
    }
  }
  if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
    cmd_help();
  } else if (strcmp(line, "health") == 0) {
    health::log_table();
  } else if (strcmp(line, "state") == 0) {
    cmd_state();
  } else if (strcmp(line, "tasks") == 0) {
    cmd_tasks();
  } else if (strcmp(line, "ble") == 0) {
    vglog::direct("Bluetooth address: %s, %s\r\n", link_ble::address()[0] ? link_ble::address() : "(Bluetooth not running)",
                  link_ble::connected() ? "connected" : "not connected");
  } else if (strcmp(line, "scan") == 0) {
    i2c_bus::log_scan(i2c_bus::BUS_RIGHT, nullptr, 0);
    i2c_bus::log_scan(i2c_bus::BUS_LEFT, nullptr, 0);
  } else if (strcmp(line, "i2c") == 0) {
    cmd_i2c();
  } else if (strcmp(line, "gauge") == 0) {
    queued(send_power_cmd(PCMD_GAUGE_DUMP));
  } else if (strcmp(line, "drv") == 0 || strcmp(line, "cal") == 0) {
    const uint8_t m = parse_motor(arg);
    if (m == 255) {
      vglog::direct("usage: %s r|l\r\n", line);
    } else {
      const HapticCmdType type = (line[0] == 'd') ? HCMD_DUMP : HCMD_CALIBRATE;
      queued(send_haptic_cmd(type, m));
    }
  } else if (strcmp(line, "play") == 0) {
    const uint8_t id = (arg != nullptr) ? pattern_from_name(arg) : (uint8_t)PAT_NONE;
    if (id == PAT_NONE) {
      vglog::direct("usage: play left|right|both|lost|lowbatt\r\n");
    } else {
      queued(request_pattern((PatternId)id));
    }
  } else if (strcmp(line, "stop") == 0) {
    queued(send_haptic_cmd(HCMD_STOP, 0));
  } else if (strcmp(line, "inject") == 0 && arg != nullptr && arg[0] != '\0' && arg[1] == '\0') {
    queued(push_link_byte((uint8_t)arg[0], SRC_CONSOLE));
  } else if (strcmp(line, "fakehb") == 0 && parse_on_off(arg) >= 0) {
    s_fake_hb = parse_on_off(arg) == 1;
    LOGI(TAG, "fake heartbeat %s", s_fake_hb ? "ON" : "off");
  } else if (strcmp(line, "mute") == 0 && parse_on_off(arg) >= 0) {
    set_link_muted(parse_on_off(arg) == 1);
    LOGI(TAG, "Bluetooth and wired input %s", link_muted() ? "MUTED" : "listened to");
  } else if (strcmp(line, "off") == 0) {
    queued(send_power_cmd(PCMD_OFF));
  } else {
    vglog::direct("unknown command '%s' (try: help)\r\n", line);
  }
}

void begin() {
  health::set_state(health::MOD_CONSOLE, health::ST_OK);
  LOGI(TAG, "ready: type 'help' and press Enter");
}

void poll() {
  const uint32_t now = millis();
  if (s_fake_hb && (now - s_fake_hb_ms) >= cfg::HEARTBEAT_PERIOD_MS) {
    s_fake_hb_ms = now;
    push_link_byte((uint8_t)link_protocol::CMD_HEARTBEAT, SRC_CONSOLE);
  }
  // Bounded work per call so a flood of input cannot stall the supervisor.
  for (uint8_t budget = 32; budget > 0 && Serial.available() > 0; budget--) {
    const int c = Serial.read();
    if (c < 0) {
      break;
    }
    if (c == '\r' || c == '\n') {
      if (s_len > 0) {
        s_line[s_len] = '\0';
        s_len = 0;
        vglog::direct("\r\n");
        run(s_line);
      }
    } else if (c == 0x08 || c == 0x7F) {  // backspace / delete
      if (s_len > 0) {
        s_len--;
        vglog::direct("\b \b");
      }
    } else if (c >= 0x20 && c < 0x7F && s_len < sizeof(s_line) - 1) {
      s_line[s_len++] = (char)c;
      vglog::direct("%c", c);  // echo
    }
  }
}

#else  // FEATURE_CONSOLE == 0: safe stubs

void begin() {
  health::set_state(health::MOD_CONSOLE, health::ST_DISABLED);
}

void poll() {}

#endif

}  // namespace console
