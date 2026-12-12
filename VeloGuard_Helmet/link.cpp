// =============================================================================
// link.cpp - link task. See link.h for the module header.
//
// Each pass (20 ms): restart advertising if needed, read the wired port, take
// the Bluetooth and console bytes from the queue, parse every byte, run the
// link-loss timer, publish the link snapshot.
// =============================================================================
#include "link.h"
#include "link_protocol.h"
#include "link_ble.h"
#include "link_wired.h"
#include "config.h"
#include "log.h"
#include "health.h"
#include "app_state.h"

namespace vglink {

using namespace app_state;
static const char *TAG = "link";

#if FEATURE_LINK_BLE || FEATURE_LINK_WIRED

static Link s_link = {};
static bool s_blank_active = false;   // wired input ignored after a garbage byte
static uint32_t s_blank_until_ms = 0;
static uint8_t s_last_alert = 0;
static LinkSource s_last_alert_src = SRC_BLE;
static uint32_t s_last_alert_ms = 0;
static bool s_shutdown_done = false;

static const char *source_name(LinkSource s) {
  return s == SRC_BLE ? "Bluetooth" : (s == SRC_WIRED ? "wired" : "console");
}

static PatternId pattern_for(uint8_t c) {
  switch (c) {
    case link_protocol::CMD_ALERT_LEFT:  return PAT_ALERT_LEFT;
    case link_protocol::CMD_ALERT_RIGHT: return PAT_ALERT_RIGHT;
    case link_protocol::CMD_ALERT_BOTH:  return PAT_ALERT_BOTH;
    default:                             return PAT_NONE;
  }
}

static void on_byte(uint8_t c, LinkSource src, uint32_t now) {
  if (link_muted() && src != SRC_CONSOLE) {  // bench test of link loss
    s_link.ignored_bytes++;
    return;
  }
  if (link_protocol::is_separator(c)) {
    return;
  }
  const bool blanked = src == SRC_WIRED && s_blank_active && (int32_t)(s_blank_until_ms - now) > 0;
  if (!link_protocol::is_command(c)) {
    // Not a command: most likely the seat post's boot text on the wired port.
    // Its words contain command letters ("Build", "POWERON"), so the wired
    // input is ignored for a moment after any garbage byte.
    s_link.ignored_bytes++;
    if (src == SRC_WIRED) {
      s_blank_active = true;
      s_blank_until_ms = now + cfg::WIRED_BLANK_AFTER_INVALID_MS;
    }
    return;
  }
  if (blanked) {
    s_link.ignored_bytes++;
    return;
  }
  s_link.last_valid_rx_ms = now;
  s_link.valid_commands++;
  if (s_link.state != LINK_UP) {
    LOGI(TAG, "Link up (%s)", source_name(src));
    s_link.state = LINK_UP;
  }
  const PatternId pat = pattern_for(c);
  if (pat == PAT_NONE) {
    return;  // heartbeat: only resets the link-loss timer
  }
  // The same alert sent on both transports arrives twice: play it once.
  if (c == s_last_alert && src != s_last_alert_src && (now - s_last_alert_ms) < cfg::LINK_DEDUP_WINDOW_MS) {
    s_link.duplicates_dropped++;
    return;
  }
  s_last_alert = c;
  s_last_alert_src = src;
  s_last_alert_ms = now;
  LOGI(TAG, "alert '%c' (%s)", (char)c, source_name(src));
  request_pattern(pat);
}

static void link_loss_timer(uint32_t now) {
  if (s_link.state == LINK_UP && (now - s_link.last_valid_rx_ms) > cfg::LINK_LOST_MS) {
    s_link.state = LINK_LOST;
    LOGW(TAG, "LINK LOST: nothing valid for %lu ms", (unsigned long)(now - s_link.last_valid_rx_ms));
    request_pattern(PAT_LINK_LOST);  // the rider must be told (fail-safe, not silent)
  }
}

static void task(void *) {
  health::set_state(health::MOD_LINK, health::ST_OK);
  TickType_t last_wake = xTaskGetTickCount();
  uint8_t buf[cfg::LINK_BYTES_PER_PASS];
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::LINK_PERIOD_MS));
    const uint32_t now = millis();
    health::beat(health::MOD_LINK);

    if (shutdown_requested() != SHUT_NONE) {
      if (!s_shutdown_done) {  // Bluetooth off before sleep, then confirm
        link_ble::end();
        ack_shutdown(ACK_LINK);
        s_shutdown_done = true;
      }
      continue;
    }
    link_ble::service(now);
    const size_t n = link_wired::read(buf, sizeof(buf));
    for (size_t i = 0; i < n; i++) {
      on_byte(buf[i], SRC_WIRED, now);
    }
    LinkByte b;
    for (uint16_t k = 0; k < cfg::LINK_BYTES_PER_PASS && take_link_byte(&b, 0); k++) {
      on_byte(b.value, b.source, now);
    }
    link_loss_timer(now);
    s_link.ble_connected = link_ble::connected();
    set_link(s_link);
  }
}

bool begin() {
  health::set_state(health::MOD_LINK, health::ST_STARTING);
  const bool ble = link_ble::begin();
  const bool wired = link_wired::begin();
  if (!ble && !wired) {
    health::error(health::MOD_LINK, "no transport started");
  }
  expect_shutdown_ack(ACK_LINK);
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "link", cfg::LINK_STACK_BYTES, nullptr, cfg::LINK_PRIORITY, &handle,
                              cfg::LINK_CORE) != pdPASS) {
    health::set_state(health::MOD_LINK, health::ST_FAILED);
    health::error(health::MOD_LINK, "task create failed");
    return false;
  }
  register_task("link", handle);
  health::expect_heartbeat(health::MOD_LINK, cfg::LINK_STALE_MS);
  LOGI(TAG, "searching (Bluetooth %s, wired %s)", ble ? "on" : "off", wired ? "on" : "off");
  return true;
}

#else  // both transports disabled: no task

bool begin() {
  health::set_state(health::MOD_LINK, health::ST_DISABLED);
  health::set_state(health::MOD_LINK_BLE, health::ST_DISABLED);
  health::set_state(health::MOD_LINK_WIRED, health::ST_DISABLED);
  LOGI(TAG, "FEATURE_LINK_BLE and FEATURE_LINK_WIRED are 0");
  return true;
}

#endif

}  // namespace vglink
