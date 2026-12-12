// =============================================================================
// console.cpp - see console.h for the module header
// =============================================================================
#include "console.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "i2c_bus.h"
#include "link_protocol.h"  // constants only: the alert characters

namespace console {

#if FEATURE_CONSOLE

using namespace app_state;
static const char *TAG = "console";
static char s_line[cfg::CONSOLE_LINE_MAX];
static uint8_t s_len = 0;

static void cmd_help() {
  static const char *const LINES[] = {
    "Commands:",
    "  help             this list",
    "  health           one line per module: state, heartbeat age, errors",
    "  state            load permission, enable pins, battery, radar, lights, link",
    "  tasks            free stack per task",
    "  scan             probe every I2C address (0x36 gauge, 0x42 LP5569 when lit)",
    "  i2c              I2C transaction counters",
    "  gauge            dump the MAX17048 registers",
    "  radar on|off     log every tracked vehicle + every alert (5 frames/s at most)",
    "  alert L|R|B      send one alert to the helmet as if the radar had",
    "  hb on|off        heartbeats on / paused (test the helmet's link-loss alarm)",
    "  lights <mode>    auto | off | tail | hazard | full (bench test)",
    "  lights ch <0-8>  light ONE LP5569 output (find the LED map), 'lights auto' to end",
    "  lights map       print the LED map in use (config.h RED_CH / LEFT_CH / RIGHT_CH)",
    "  press l|r|h      one press of the left / right / hazard button",
    "  pins             raw level of the 5 handlebar pins now + raw low-edge counts",
    "  pins on|off      print that line whenever a pin changes (press the buttons)",
    "  brake on|off|auto  fake the brake inputs (auto = real handlebar)",
    "  hazard on|off    set / clear the crash hazard latch",
    "  off              low-power off, same as a long button press",
  };
  for (const char *line : LINES) {
    vglog::direct("%s\r\n", line);
  }
}

static void cmd_state() {
  DenyReason why;
  const bool allowed = loads_allowed_now(&why);
  LOGI(TAG, "loads %s, forced off %s, shutdown %s, hazard latch %s", allowed ? "ALLOWED" : deny_name(why),
       loads_forced_off() ? "YES" : "no", shutdown_name(shutdown_requested()), hazard_latched() ? "ON" : "off");
  LOGI(TAG, "RADAR_EN GPIO %u = %d, LED_EN GPIO %u = %d, DETECTION GPIO %u = %d", pins::RADAR_EN,
       digitalRead(pins::RADAR_EN), pins::LED_EN, digitalRead(pins::LED_EN), pins::DETECTION,
       digitalRead(pins::DETECTION));
  const Battery b = get_battery();
  LOGI(TAG, "battery: %s%u mV, %u %%, reading %lu ms old, charging %s", b.valid ? "" : "(no reading yet) ", b.vcell_mv,
       b.soc_pct, (unsigned long)(b.valid ? millis() - b.stamp_ms : 0), b.charging ? "yes" : "no");
  const Radar r = get_radar();
  LOGI(TAG, "radar: %s, %s, frames %lu, targets %u, nearest threat %u m, alerts %lu (last '%c'), "
            "resync bytes %lu, restarts %lu", radar_state_name(r.state), r.version[0] ? r.version : "version ?",
       (unsigned long)r.frames, r.targets, r.threat_dist_m, (unsigned long)r.alerts_sent,
       r.last_alert ? r.last_alert : '-', (unsigned long)r.parse_errors, (unsigned long)r.restarts);
  LOGI(TAG, "radar: %u vehicle(s) from %u target(s), urgent %c", r.vehicles, r.targets, r.urgent ? r.urgent : '-');
  const Lights l = get_lights();
  static const char *const LS[] = {"off", "on", "FAILED"};
  LOGI(TAG, "lights: %s, brake %s, turn %c, hazards %s, start failures %lu, override %d",
       LS[l.state <= LIGHTS_FAILED ? l.state : 0], l.brake ? "ON" : "off", l.turn ? l.turn : '-',
       l.hazard ? "flashing" : "off", (unsigned long)l.init_failures, (int)lights_override());
  const Handlebar h = get_handlebar();
  static const char *const HN[HB_COUNT] = {"brakeL", "left", "hazard", "right", "brakeR"};
  char line[96];
  int used = 0;
  for (uint8_t i = 0; i < HB_COUNT && used < (int)sizeof(line); i++) {
    used += snprintf(line + used, sizeof(line) - used, " %s=%s%s(%lu)", HN[i], (h.pressed_mask >> i) & 1 ? "ON" : "off",
                     (h.stuck_mask >> i) & 1 ? ",STUCK" : "", (unsigned long)h.presses[i]);
  }
  LOGI(TAG, "handlebar:%s%s", line, fake_brake() >= 0 ? " (brake faked)" : "");
  const Link k = get_link();
  LOGI(TAG, "link: Bluetooth %s, connections %lu, heartbeats %lu%s, alerts %lu (lost %lu), BLE dropped %lu",
       ble_state_name(k.ble), (unsigned long)k.connections, (unsigned long)k.heartbeats_sent,
       heartbeats_paused() ? " (PAUSED)" : "", (unsigned long)k.alerts_sent, (unsigned long)alerts_dropped(),
       (unsigned long)k.ble_tx_dropped);
}

static bool s_pins_watch = false;

// Raw GPIO levels (1 = high/idle, 0 = pulled low), straight from the pins.
static void print_pins() {
  static const char *const HN[HB_COUNT] = {"brakeL", "left", "hazard", "right", "brakeR"};
  const Handlebar h = get_handlebar();
  char line[128];
  int used = 0;
  for (uint8_t i = 0; i < HB_COUNT && used < (int)sizeof(line); i++) {
    used += snprintf(line + used, sizeof(line) - used, " %s(GPIO%u)=%d lows=%lu", HN[i],
                     pins::HANDLEBAR_PINS[i], digitalRead(pins::HANDLEBAR_PINS[i]), (unsigned long)h.lows[i]);
  }
  LOGI(TAG, "pins:%s", line);
}

static void watch_pins() {
  static uint32_t s_last_sig = 0xFFFFFFFFu;
  if (!s_pins_watch) {
    return;
  }
  const Handlebar h = get_handlebar();
  uint32_t sig = 0;
  for (uint8_t i = 0; i < HB_COUNT; i++) {
    sig = sig * 31u + (uint32_t)digitalRead(pins::HANDLEBAR_PINS[i]) + h.lows[i] * 7u;
  }
  if (sig != s_last_sig) {
    s_last_sig = sig;
    print_pins();
  }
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

static bool cmd_lights(const char *arg) {
  if (arg != nullptr && strncmp(arg, "ch ", 3) == 0 && arg[3] >= '0' && arg[3] <= '8' && arg[4] == '\0') {
    set_lights_test_channel((uint8_t)(arg[3] - '0'));
    set_lights_override(OVR_CHANNEL);
    LOGI(TAG, "only LP5569 output %c lit: note which LED it is ('lights auto' to end)", arg[3]);
    return true;
  }
  if (arg != nullptr && strcmp(arg, "map") == 0) {
    LOGI(TAG, "red %u %u %u | left %u %u %u | right %u %u %u ", cfg::RED_CH[0], cfg::RED_CH[1],
         cfg::RED_CH[2], cfg::LEFT_CH[0], cfg::LEFT_CH[1], cfg::LEFT_CH[2], cfg::RIGHT_CH[0], cfg::RIGHT_CH[1],
         cfg::RIGHT_CH[2]);
    return true;
  }
  static const char *const NAMES[] = {"auto", "off", "tail", "hazard", "full"};
  for (uint8_t i = 0; arg != nullptr && i < 5; i++) {
    if (strcmp(arg, NAMES[i]) == 0) {
      set_lights_override((LightsOverride)i);  // OVR_NONE .. OVR_FULL in the same order
      LOGI(TAG, "lights: %s%s", NAMES[i], i ? " (override; 'lights auto' to end)" : "");
      return true;
    }
  }
  return false;
}

static void run(char *line) {
  char *arg = strchr(line, ' ');
  if (arg != nullptr) {
    *arg++ = '\0';
    while (*arg == ' ') {
      arg++;
    }
  }
  const int on_off = parse_on_off(arg);
  if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
    cmd_help();
  } else if (strcmp(line, "health") == 0) {
    health::log_table();
  } else if (strcmp(line, "state") == 0) {
    cmd_state();
  } else if (strcmp(line, "tasks") == 0) {
    cmd_tasks();
  } else if (strcmp(line, "scan") == 0) {
    i2c_bus::log_scan(i2c_bus::BUS_MAIN, nullptr, 0);
  } else if (strcmp(line, "i2c") == 0) {
    cmd_i2c();
  } else if (strcmp(line, "gauge") == 0) {
    queued(send_power_cmd(PCMD_GAUGE_DUMP));
  } else if (strcmp(line, "radar") == 0 && on_off >= 0) {
    set_radar_verbose(on_off == 1);
    LOGI(TAG, "radar target log %s", on_off ? "ON" : "off");
  } else if (strcmp(line, "alert") == 0 && arg != nullptr && arg[0] != '\0' && arg[1] == '\0') {
    const char c = (char)toupper((unsigned char)arg[0]);
    if (c == link_protocol::CMD_ALERT_LEFT || c == link_protocol::CMD_ALERT_RIGHT || c == link_protocol::CMD_ALERT_BOTH) {
      queued(send_alert(c));
      LOGI(TAG, "test alert '%c' queued", c);
    } else {
      vglog::direct("usage: alert L|R|B\r\n");
    }
  } else if (strcmp(line, "hb") == 0 && on_off >= 0) {
    set_heartbeats_paused(on_off == 0);
  } else if (strcmp(line, "lights") == 0 && cmd_lights(arg)) {
    // done
  } else if (strcmp(line, "press") == 0 && arg != nullptr && arg[1] == '\0'
             && (arg[0] == 'l' || arg[0] == 'r' || arg[0] == 'h')) {
    fake_press(arg[0] == 'l' ? HB_LEFT : arg[0] == 'r' ? HB_RIGHT : HB_HAZARD);
  } else if (strcmp(line, "pins") == 0 && (arg == nullptr || on_off >= 0)) {
    if (on_off >= 0) {
      s_pins_watch = (on_off == 1);
      LOGI(TAG, "pin watch %s", s_pins_watch ? "ON: press each button" : "off");
    }
    print_pins();
  } else if (strcmp(line, "brake") == 0 && (on_off >= 0 || (arg != nullptr && strcmp(arg, "auto") == 0))) {
    set_fake_brake(on_off >= 0 ? (int8_t)on_off : (int8_t)-1);
    LOGI(TAG, "brake %s", on_off == 1 ? "faked ON" : on_off == 0 ? "faked off" : "from the handlebar");
  } else if (strcmp(line, "hazard") == 0 && on_off >= 0) {
    set_hazard_latched(on_off == 1);
    LOGI(TAG, "hazard latch %s", on_off ? "ON" : "cleared for this run");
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
  watch_pins();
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
