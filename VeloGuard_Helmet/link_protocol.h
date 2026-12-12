// =============================================================================
// link_protocol.h - command characters from the seat post to the helmet
//
// Purpose : the single list of command characters. Must stay identical to the
//           seat post's copy of this file.
// Owns    : nothing (constants only).
// Depends : nothing.
// Failure : none.
//
// Every command is one ASCII character, the same on Bluetooth and on the wired
// fallback. Anything else is ignored (the seat post's boot messages arrive on
// the wired port too). The seat post sends CMD_HEARTBEAT every 500 ms.
// =============================================================================
#pragma once
#include <stdint.h>

namespace link_protocol {

constexpr char CMD_ALERT_LEFT  = 'L';  // car approaching, left side
constexpr char CMD_ALERT_RIGHT = 'R';  // car approaching, right side
constexpr char CMD_ALERT_BOTH  = 'B';  // car approaching, both / directly behind
constexpr char CMD_HEARTBEAT   = 'H';  // link alive, no action
// constexpr char CMD_ADVISORY = ?;    // placeholder: not designed yet
// constexpr char CMD_OVERHEAT = ?;    // placeholder: seat-post overheat, not designed yet

// Line endings are not commands, but they are not "garbage" either: the wired
// input is not blanked for them (see link.cpp).
constexpr bool is_separator(uint8_t c) {
  return c == '\r' || c == '\n';
}

constexpr bool is_command(uint8_t c) {
  return c == CMD_ALERT_LEFT || c == CMD_ALERT_RIGHT || c == CMD_ALERT_BOTH || c == CMD_HEARTBEAT;
}

}  // namespace link_protocol
