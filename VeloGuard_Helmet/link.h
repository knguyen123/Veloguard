// =============================================================================
// link.h - link task: commands from the seat post, link-loss timer
//
// Purpose : turn bytes from Bluetooth, the wired fallback and the console into
//           pattern requests, and detect link loss.
// Owns    : the Bluetooth peripheral (link_ble.*), the wired receive port
//           (link_wired.*), the command parser, the link-loss timer.
// Depends : config.h, log.h, health.h, app_state.h (no other task module's
//           header). Command characters: link_protocol.h.
// Failure : no valid character from either transport for LINK_LOST_MS => link
//           lost: the LEDs blink red and the link-lost pattern plays once. If
//           one transport fails to start, the other carries on alone.
//           Watched by the supervisor's heartbeat check (not the hardware
//           watchdog); it never blocks, so it has nothing to recover from
//           except Bluetooth advertising, which it restarts itself.
//
// The namespace is "vglink" because "link" is already a C library function.
//
// Task    : "link", core 0, priority 3, every 20 ms.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace vglink {

bool begin();  // in setup(): starts Bluetooth and the wired port, then the task

}  // namespace vglink
