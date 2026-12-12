// =============================================================================
// radar.cpp - see radar.h for the module header
//
// One pass every 10 ms: shutdown and permission checks, read and parse what
// the radar sent, then advance the start-up steps (radar_start.cpp) or, while
// streaming, check that frames keep coming. A frame (DONE) goes through the
// tracker and any command it returns is queued for the link task.
// =============================================================================
#include "radar.h"
#include "radar_internal.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include "kmd7.h"
#include "radar_track.h"
#include "esp_err.h"
#include "esp_task_wdt.h"

namespace radar {

#if FEATURE_RADAR

using namespace app_state;
static const char *TAG = "radar";
static const size_t READ_BUDGET = 256;          // bytes handled per pass (about 22 ms of data)
static const uint32_t VERBOSE_MIN_GAP_MS = 200;  // "radar on" logs at most 5 frames a second

Ctx g = {};
static uint32_t s_last_frame_ms = 0, s_off_ms = 0;
static uint32_t s_retry_after_ms = 0;  // 0 = no back-off pending
static kmd7::Parser s_parser;
static kmd7::Message s_msg;
static kmd7::Target s_targets[kmd7::TDAT_MAX_TARGETS];
static uint8_t s_target_count = 0;
static uint32_t s_last_verbose_ms = 0;

void publish() { set_radar(g.snap); }

void go(Step st, uint32_t now) {
  g.step = st;
  g.step_ms = now;
}

bool send(const char *hdr, const uint8_t *payload, uint32_t len, uint32_t now) {
  uint8_t pkt[kmd7::CMD_MAX];
  const size_t n = kmd7::build(hdr, payload, len, pkt, sizeof(pkt));
  // With no transmit buffer the driver copies straight into the 128-byte
  // hardware FIFO; 9 bytes always fit, so this returns at once.
  const int written = (n == 0) ? -1 : uart_write_bytes(PORT, (const char *)pkt, n);
  g.last_tx_ms = now;
  g.waiting_resp = true;
  g.resp = -1;
  return written == (int)n;  // a lost command shows up as a response timeout
}

// Power-off order (seatpost-board.md 9): finish sending, TX pin to a plain low
// output, then RADAR_EN low, so nothing feeds the radar through its RX pin.
static void power_off(uint32_t now) {
  if (g.step != S_OFF) {
    (void)uart_wait_tx_done(PORT, pdMS_TO_TICKS(5));  // bounded; at most 9 bytes queued
    LOGI(TAG, "radar off");
  }
  pins::drive_low(pins::RADAR_RX);  // pinMode() hands the pin back from the UART to plain GPIO
  pins::drive_low(pins::RADAR_EN);
  s_off_ms = now | 1;
  g.waiting_resp = false;
  g.snap.state = RADAR_OFF;
  g.snap.targets = 0;
  g.snap.vehicles = 0;
  g.snap.threat_dist_m = 0;
  g.snap.urgent = 0;
  publish();
  go(S_OFF, now);
}

void fail(uint32_t now, const char *why) {
  health::set_state(health::MOD_RADAR, health::ST_FAILED);
  health::error(health::MOD_RADAR, "%s", why);
  power_off(now);
  g.snap.state = RADAR_FAILED;
  g.snap.restarts++;
  publish();
  s_retry_after_ms = (now + cfg::RADAR_RETRY_BACKOFF_MS) | 1;
}

static void power_on(uint32_t now) {
  s_parser.reset();
  g.resp = -1;
  g.waiting_resp = false;
  g.on_ms = now;
  digitalWrite(pins::RADAR_EN, HIGH);
  g.snap.state = RADAR_STARTING;
  publish();
  if (health::effective_state(health::MOD_RADAR) != health::ST_FAILED) {
    health::set_state(health::MOD_RADAR, health::ST_STARTING);  // a failed radar stays FAILED until it runs
  }
  LOGI(TAG, "radar on, starting");
  go(S_SETTLE, now);
}

void on_streaming(uint32_t now) {
  radar_track::reset();
  s_target_count = 0;
  s_last_frame_ms = now;
  g.snap.state = RADAR_RUNNING;
  publish();
  health::set_state(health::MOD_RADAR, health::ST_OK);
  LOGI(TAG, "streaming (start-up took %lu ms)", (unsigned long)(now - g.on_ms));
  go(S_RUNNING, now);
}

// Signed value in hundredths as text, e.g. -1234 -> "-12.34", -5 -> "-0.05".
static void fmt_x100(char *out, size_t n, int32_t v) {
  const uint32_t a = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
  snprintf(out, n, "%s%lu.%02lu", (v < 0) ? "-" : "", (unsigned long)(a / 100), (unsigned long)(a % 100));
}

// One line per vehicle. Keep it under cfg::LOG_LINE_MAX (112) or the end is cut off.
// ang is the radar's own reading of the nearest point (sign before
// RADAR_ANGLE_SIGN_RIDER_LEFT); y and side use the rider-left sign (+ = left).
static void log_vehicles(uint32_t now, uint32_t frame_no, uint8_t raw_targets) {
  if (!radar_verbose() || (now - s_last_verbose_ms) < VERBOSE_MIN_GAP_MS) {
    return;
  }
  s_last_verbose_ms = now;
  radar_track::VehicleInfo v;
  for (uint8_t i = 0; radar_track::vehicle_at(i, &v); i++) {
    char ang[12];
    fmt_x100(ang, sizeof(ang), v.angle_deg_x100);
    LOGI(TAG, "#%lu car %u (%u/%u pts): %u m, close %d.%d km/h, ttc %lu ms, ang %s, y %ld+/-%u (%u), %c %s%s",
         (unsigned long)frame_no, v.id, v.points, raw_targets, v.dist_m, v.closing_kmh_x10 / 10,
         abs(v.closing_kmh_x10 % 10), (unsigned long)v.ttc_ms, ang, (long)v.mean_y_cm, v.stderr_cm, v.samples, v.side,
         radar_track::level_name(v.level), v.fresh ? "" : " (lost)");
  }
}

// The rider's turn signal right now, for the tracker: 0, 'L' or 'R'. Only
// trusted while the lights task is running them (it publishes 0 during hazards).
static char rider_turn() {
  const Lights l = get_lights();
  return (l.state == LIGHTS_ON && !l.hazard) ? l.turn : (char)0;
}

static void on_frame(uint32_t now, uint32_t frame_no) {
  s_last_frame_ms = now;
  g.snap.frames++;
  g.snap.targets = s_target_count;
  g.snap.detection_pin = digitalRead(pins::DETECTION) == HIGH;
  const uint8_t raw = s_target_count;
  const char turn = rider_turn();
  const radar_track::Decision d = radar_track::update(s_targets, s_target_count, now, turn);
  s_target_count = 0;
  g.snap.vehicles = d.vehicles;
  g.snap.threat_dist_m = d.nearest_threat_m;
  if (d.urgent != g.snap.urgent) {
    if (d.urgent != 0) {
      LOGW(TAG, "URGENT '%c' started (%s, nearest %u m, ttc %lu ms, turn %c)", d.urgent,
           radar_track::reason_name(d.urgent_reason), d.nearest_threat_m, (unsigned long)d.nearest_ttc_ms,
           turn ? turn : '-');
    } else {
      LOGI(TAG, "urgent ended");
    }
    g.snap.urgent = d.urgent;
  }
  if (d.command != 0) {
    const bool queued = send_alert(d.command);
    g.snap.last_alert = d.command;
    g.snap.alerts_sent++;
    // Advisories always; urgent pulses only in the verbose log (one every 600 ms).
    if (d.level == radar_track::LEVEL_ADVISORY || radar_verbose() || !queued) {
      LOGI(TAG, "ALERT '%c' %s (%s): %u car(s), nearest %u m, ttc %lu ms, turn %c%s", d.command,
           radar_track::level_name(d.level), radar_track::reason_name(d.reason), d.threats, d.nearest_threat_m,
           (unsigned long)d.nearest_ttc_ms, turn ? turn : '-', queued ? "" : " (queue full, dropped)");
    }
  }
  publish();
  log_vehicles(now, frame_no, raw);
}

static void handle(const kmd7::Message &m, uint32_t now) {
  switch (m.type) {
    case kmd7::MSG_RESP:
      g.resp = m.payload[0];
      g.waiting_resp = false;
      break;
    case kmd7::MSG_VERS:
      kmd7::decode_vers(m, g.snap.version, sizeof(g.snap.version));
      LOGI(TAG, "version %s", g.snap.version);
      break;
    case kmd7::MSG_RPST:
      memcpy(g.rpst, m.payload, kmd7::RPST_LEN);
      g.have_rpst = true;
      break;
    case kmd7::MSG_TDAT:  // TDAT comes before the DONE that ends its frame
      s_target_count = kmd7::decode_tdat(m, s_targets, kmd7::TDAT_MAX_TARGETS);
      break;
    case kmd7::MSG_DONE: {
      uint32_t frame_no = 0;
      if (kmd7::decode_done(m, &frame_no) && g.step == S_RUNNING) {
        on_frame(now, frame_no);
      }
      break;
    }
    default:
      break;  // PDAT is never enabled
  }
}

static void read_input(uint32_t now) {
  uint8_t buf[64];
  size_t total = 0;
  while (total < READ_BUDGET) {
    const int n = uart_read_bytes(PORT, buf, sizeof(buf), 0);  // 0 ticks: never waits
    if (n <= 0) {
      break;
    }
    total += (size_t)n;
    for (int i = 0; i < n; i++) {
      if (s_parser.feed(buf[i], &s_msg)) {
        handle(s_msg, now);
      }
    }
  }
  g.snap.parse_errors = s_parser.resyncs();
}

static void pass(uint32_t now) {
  if (shutdown_requested() != SHUT_NONE) {
    if (g.step != S_OFF || digitalRead(pins::RADAR_EN) == HIGH) {
      power_off(now);
    }
    ack_shutdown(ACK_RADAR);
    return;
  }
  if (!loads_allowed_now()) {
    if (g.step != S_OFF) {
      power_off(now);
    }
    uart_flush_input(PORT);  // radar unpowered: its receive line carries nothing useful
    return;
  }
  if (g.step == S_OFF) {
    const bool backoff = s_retry_after_ms != 0 && (int32_t)(now - s_retry_after_ms) < 0;
    const bool min_off = s_off_ms != 0 && (now - s_off_ms) < cfg::RADAR_MIN_OFF_MS;
    if (backoff || min_off) {
      uart_flush_input(PORT);
      return;
    }
    s_retry_after_ms = 0;
    power_on(now);
    return;
  }
  read_input(now);
  if (g.step == S_RUNNING) {
    if ((now - s_last_frame_ms) >= cfg::RADAR_FRAME_TIMEOUT_MS) {
      fail(now, "frames stopped");
    }
  } else {
    start_step(now);
  }
}

static void task(void *) {
#if FEATURE_WATCHDOG
  if (esp_task_wdt_add(nullptr) != ESP_OK) {
    health::error(health::MOD_RADAR, "could not join the task watchdog");
  }
#endif
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::RADAR_PERIOD_MS));
#if FEATURE_WATCHDOG
    esp_task_wdt_reset();
#endif
    health::beat(health::MOD_RADAR);
    pass(millis());
  }
}

bool begin() {
  pins::drive_low(pins::RADAR_EN);
  pins::drive_low(pins::RADAR_RX);
  pinMode(pins::RADAR_TX, INPUT);   // driven by the U502 buffer
  pinMode(pins::DETECTION, INPUT);  // driven by the U503 buffer
  health::set_state(health::MOD_RADAR, health::ST_STARTING);
  uart_config_t uc;
  memset(&uc, 0, sizeof(uc));
  uc.baud_rate = (int)cfg::RADAR_BAUD;
  uc.data_bits = UART_DATA_8_BITS;
  uc.parity = UART_PARITY_EVEN;  // K-MD7 ds Table 8
  uc.stop_bits = UART_STOP_BITS_1;
  uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
#if VG_IDF5
  uc.source_clk = UART_SCLK_DEFAULT;
#else
  uc.source_clk = UART_SCLK_APB;
#endif
  // Installed once here (setup), never removed: the task itself never allocates.
  esp_err_t err = uart_driver_install(PORT, cfg::RADAR_RX_BUFFER_BYTES, 0, 0, nullptr, 0);
  if (err == ESP_OK) {
    err = uart_param_config(PORT, &uc);
  }
  if (err != ESP_OK) {
    health::set_state(health::MOD_RADAR, health::ST_FAILED);
    health::error(health::MOD_RADAR, "UART setup: %s", esp_err_to_name(err));
    return false;
  }
  g.step = S_OFF;
  g.snap.state = RADAR_OFF;
  publish();
  expect_shutdown_ack(ACK_RADAR);
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "radar", cfg::RADAR_STACK_BYTES, nullptr, cfg::RADAR_PRIORITY, &handle,
                              cfg::RADAR_CORE) != pdPASS) {
    health::set_state(health::MOD_RADAR, health::ST_FAILED);
    health::error(health::MOD_RADAR, "task create failed");
    return false;  // RADAR_EN stays low; power's shutdown sequence forces it low anyway
  }
  register_task("radar", handle);
  health::expect_heartbeat(health::MOD_RADAR, cfg::RADAR_STALE_MS);
  return true;
}

#else  // FEATURE_RADAR == 0

bool begin() {
  pins::drive_low(pins::RADAR_EN);
  pins::drive_low(pins::RADAR_RX);
  health::set_state(health::MOD_RADAR, health::ST_DISABLED);
  return false;
}

#endif

}  // namespace radar
