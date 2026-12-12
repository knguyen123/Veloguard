// =============================================================================
// link.cpp - link task. See link.h for the module header.
//
// Each pass (20 ms): send queued alerts, send the heartbeat when due, publish
// the link snapshot.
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
static uint32_t s_last_hb_ms = 0;
static bool s_was_paused = false;

// One command on every transport that is up. True if at least one took it.
static bool send_both(char c) {
  const bool wired = link_wired::send((uint8_t)c);
  bool ble = false;
  if (link_ble::connected()) {
    ble = link_ble::send((uint8_t)c);
    if (!ble) {
      s_link.ble_tx_dropped++;
    }
  }
  s_link.last_sent = c;
  return wired || ble;
}

static void pass(uint32_t now) {
  char c;
  while (take_alert(&c)) {  // alerts first: they matter most
    const bool ok = send_both(c);
    s_link.alerts_sent++;
    if (!ok) {
      LOGW(TAG, "alert '%c' not sent: no transport up", c);
    }
  }
  const bool paused = heartbeats_paused();
  if (paused != s_was_paused) {
    LOGW(TAG, "heartbeats %s", paused ? "PAUSED (console)" : "resumed");
    s_was_paused = paused;
  }
  // Heartbeats stop during a shutdown: the helmet then reports the link lost,
  // which is true from the rider's point of view.
  if (!paused && shutdown_requested() == SHUT_NONE && (now - s_last_hb_ms) >= cfg::HEARTBEAT_PERIOD_MS) {
    s_last_hb_ms = now;
    (void)send_both(link_protocol::CMD_HEARTBEAT);
    s_link.heartbeats_sent++;
  }
  s_link.ble = link_ble::state();
  s_link.connections = link_ble::connections();
  set_link(s_link);
}

static void task(void *) {
  health::set_state(health::MOD_LINK, health::ST_OK);
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::LINK_PERIOD_MS));
    health::beat(health::MOD_LINK);
    pass(millis());
  }
}

bool begin() {
  const bool wired_ok = link_wired::begin();
  const bool ble_ok = link_ble::begin();
  if (!wired_ok && !ble_ok) {
    health::set_state(health::MOD_LINK, health::ST_FAILED);
    health::error(health::MOD_LINK, "neither Bluetooth nor wired started");
    // keep going: the task still runs so the console and snapshot work
  }
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "link", cfg::LINK_STACK_BYTES, nullptr, cfg::LINK_PRIORITY, &handle,
                              cfg::LINK_CORE) != pdPASS) {
    health::set_state(health::MOD_LINK, health::ST_FAILED);
    health::error(health::MOD_LINK, "task create failed");
    return false;
  }
  register_task("link", handle);
  health::expect_heartbeat(health::MOD_LINK, cfg::LINK_STALE_MS);
  LOGI(TAG, "heartbeat '%c' every %lu ms", link_protocol::CMD_HEARTBEAT, (unsigned long)cfg::HEARTBEAT_PERIOD_MS);
  return true;
}

#else  // no transport built in

bool begin() {
  health::set_state(health::MOD_LINK, health::ST_DISABLED);
  (void)link_wired::begin();  // report their DISABLED states
  (void)link_ble::begin();
  LOGW(TAG, "no link built in: alerts go nowhere");
  return false;
}

#endif

}  // namespace vglink
