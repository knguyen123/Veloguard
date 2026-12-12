// =============================================================================
// link_wired.h - wired fallback receive (hardware serial port 0)
//
// Purpose : receive command bytes on GPIO 44 from the seat post's cable.
// Owns    : Serial0 (RX GPIO 44, TX GPIO 43), 115200 8N1.
// Depends : config.h, pins.h, log.h, health.h.
// Failure : begin() returns false and reports FAILED; the link then runs on
//           Bluetooth only. Used only by the link task.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace link_wired {

bool begin();
// Copy up to max bytes that have arrived into buf; never waits.
size_t read(uint8_t *buf, size_t max);

}  // namespace link_wired
