// =============================================================================
// link_wired.h - wired fallback transmit (hardware serial port 0)
//
// Purpose : send command bytes to the helmet over the cable on GPIO 43.
// Owns    : Serial0 (TX GPIO 43, RX GPIO 44 unused), 115200 8N1.
// Depends : config.h, pins.h, log.h, health.h.
// Failure : begin() returns false and reports FAILED; commands then go by
//           Bluetooth only. send() never waits: no room = dropped, counted.
//           Used only by the link task.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace link_wired {

bool begin();
bool send(uint8_t c);  // false if not started or the transmit buffer is full
uint32_t dropped();

}  // namespace link_wired
