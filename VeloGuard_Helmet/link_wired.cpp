// =============================================================================
// link_wired.cpp - see link_wired.h for the module header
// =============================================================================
#include "link_wired.h"
#include "config.h"
#include "pins.h"
#include "log.h"
#include "health.h"
#include "driver/gpio.h"

namespace link_wired {

#if FEATURE_LINK_WIRED
static const char *TAG = "wired";
static bool s_started = false;
#endif

bool begin() {
#if FEATURE_LINK_WIRED
  // Serial0 is the chip's UART0 on the Nano's D0/D1. With native USB as
  // "Serial", Serial0 is free for the seat-post cable on both board packages.
  Serial0.setRxBufferSize(256);  // must come before begin()
  Serial0.begin(cfg::WIRED_BAUD, SERIAL_8N1, pins::FALLBACK_RX, pins::FALLBACK_TX);
  s_started = (bool)Serial0;
  if (!s_started) {
    health::set_state(health::MOD_LINK_WIRED, health::ST_FAILED);
    health::error(health::MOD_LINK_WIRED, "Serial0 did not start");
    return false;
  }
  // An unplugged cable leaves RX floating: the internal pull-up holds it at
  // the idle (high) level so noise does not look like bytes.
  gpio_pullup_en((gpio_num_t)pins::FALLBACK_RX);
  health::set_state(health::MOD_LINK_WIRED, health::ST_OK);
  LOGI(TAG, "listening on GPIO %u at %lu baud", pins::FALLBACK_RX, (unsigned long)cfg::WIRED_BAUD);
  return true;
#else
  health::set_state(health::MOD_LINK_WIRED, health::ST_DISABLED);
  return false;
#endif
}

size_t read(uint8_t *buf, size_t max) {
#if FEATURE_LINK_WIRED
  if (!s_started) {
    return 0;
  }
  size_t n = 0;
  while (n < max && Serial0.available() > 0) {
    const int c = Serial0.read();
    if (c < 0) {
      break;
    }
    buf[n++] = (uint8_t)c;
  }
  return n;
#else
  (void)buf;
  (void)max;
  return 0;
#endif
}

}  // namespace link_wired
