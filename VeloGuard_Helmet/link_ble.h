// =============================================================================
// link_ble.h - Bluetooth Low Energy peripheral "VG-Helmet"
//
// Purpose : advertise, accept one connection from the seat post, and hand
//           every byte written to the receive characteristic to the link task.
// Owns    : the Bluetooth stack (the core's built-in BLE library).
// Depends : config.h, log.h, health.h, app_state.h.
// Failure : begin() returns false and reports FAILED; the link then runs on
//           the wired fallback only. Used only by the link task.
//
// Layout  : Nordic UART Service, 6E400001-B5A3-F393-E0A9-E50E24DCCA9E; the seat
//           post writes (with or without response) to 6E400002-... . The
//           helmet never sends, so the service has no transmit characteristic.
// Rule    : the library's callbacks only push bytes to a queue or set a flag;
//           advertising restarts from service(), in the link task.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace link_ble {

bool begin();      // in setup(): stack, service, advertising
void service(uint32_t now_ms);  // link task, every pass: restart advertising when needed
bool connected();
void end();        // shutdown: disconnect and switch the radio off
uint32_t connections();
const char *address();  // this helmet's own Bluetooth address ("" if Bluetooth is off)

}  // namespace link_ble
