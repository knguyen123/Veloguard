// =============================================================================
// link_wired.cpp - see link_wired.h for the module header
// =============================================================================
#include "link_wired.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include <atomic>

namespace link_wired {

#if FEATURE_LINK_WIRED
static const char *TAG = "wired";
static bool s_started = false;
static std::atomic<uint32_t> s_dropped{0};

bool begin() {
  // Serial0 is the chip's UART0 on the Nano's D0/D1. With native USB as
  // "Serial", Serial0 is free for the helmet cable on both board packages.
  Serial0.setTxBufferSize(256);  // must come before begin(); a few bytes per second are sent
  Serial0.begin(cfg::WIRED_BAUD, SERIAL_8N1, pins::FALLBACK_RX, pins::FALLBACK_TX);
  s_started = (bool)Serial0;
  if (!s_started) {
    health::set_state(health::MOD_LINK_WIRED, health::ST_FAILED);
    health::error(health::MOD_LINK_WIRED, "Serial0 did not start");
    return false;
  }
  health::set_state(health::MOD_LINK_WIRED, health::ST_OK);
  LOGI(TAG, "sending on GPIO %u at %lu baud", pins::FALLBACK_TX, (unsigned long)cfg::WIRED_BAUD);
  return true;
}

bool send(uint8_t c) {
  // availableForWrite() first: write() would wait for room on a full buffer.
  if (!s_started || Serial0.availableForWrite() < 1 || Serial0.write(c) != 1) {
    s_dropped.fetch_add(1);
    return false;
  }
  return true;
}

uint32_t dropped() { return s_dropped.load(); }

#else

bool begin() {
  health::set_state(health::MOD_LINK_WIRED, health::ST_DISABLED);
  return false;
}
bool send(uint8_t) { return false; }
uint32_t dropped() { return 0; }

#endif

}  // namespace link_wired
