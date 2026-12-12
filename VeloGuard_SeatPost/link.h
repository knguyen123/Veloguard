// =============================================================================
// link.h - link task: heartbeat and alert commands to the helmet
//
// Purpose : send every radar alert to the helmet at once, and a heartbeat
//           every HEARTBEAT_PERIOD_MS so the helmet can tell the rider when
//           the link is lost.
// Owns    : the wired transmit port (link_wired.*) and the Bluetooth central
//           (link_ble.*, which has its own task for the slow connect calls).
// Depends : config.h, log.h, health.h, app_state.h, link_protocol.h.
// Failure : each command goes out on BOTH transports (the helmet drops the
//           duplicate). If one transport is down or failed, the other still
//           carries it. Nothing here waits: a full transmit buffer or queue
//           drops the byte and counts it.
//
// The namespace is "vglink" because "link" is already a C library function.
//
// Task    : "link", core 0, priority 3, every 20 ms (supervisor heartbeat).
// =============================================================================
#pragma once
#include <Arduino.h>

namespace vglink {

bool begin();  // in setup(): wired port, Bluetooth, then the task

}  // namespace vglink
