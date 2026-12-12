// =============================================================================
// haptic_patterns.h - every haptic pattern, in one table
//
// Purpose : what each alert feels like. Tune here after the blindfold test;
//           no other file needs to change.
// Owns    : the PATTERNS table (constants only).
// Depends : app_state.h (PatternId), drv2605l_regs.h (sequencer encoding).
// Failure : compile-time checks below catch a wrong table size, an effect
//           number outside the library, or an empty pattern.
//
// Each entry: motors, up to 8 sequencer slots, play count, priority.
//   Slots are loaded into registers 0x04-0x0B (DRV2605L datasheet 8.6.5) and
//   played in order until a 0 or the end. A slot is either a library effect
//   (1-123, LRA library, list in datasheet 12.1.2) or WAIT_MS(n), a pause of
//   n ms in 10 ms steps (bit 7 set, n / 10 in bits 6-0, at most 1270 ms).
//   plays = how many times the whole sequence runs (1 = once).
// Priority: higher interrupts lower; equal replaces; lower is dropped while a
//   higher one plays. Patterns are dropped, never queued, when the drivers are
//   not allowed on.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "app_state.h"
#include "drv2605l_regs.h"

namespace haptic_patterns {

constexpr uint8_t MOTORS_RIGHT = 0x01;
constexpr uint8_t MOTORS_LEFT  = 0x02;
constexpr uint8_t MOTORS_BOTH  = MOTORS_RIGHT | MOTORS_LEFT;

constexpr uint8_t WAIT_MS(uint16_t ms) {
  return (uint8_t)(drv2605l_regs::SEQ_WAIT_BIT | ((ms / 10) & 0x7F));
}

// Library effect numbers used below (DRV2605L datasheet 12.1.2).
constexpr uint8_t EFF_STRONG_CLICK_100 = 1;
constexpr uint8_t EFF_DOUBLE_CLICK_100 = 10;
constexpr uint8_t EFF_TRIPLE_CLICK_100 = 12;
constexpr uint8_t EFF_STRONG_BUZZ_100  = 14;
constexpr uint8_t EFF_ALERT_1000MS     = 16;   // "1000 ms Alert 100%" (prototype link-lost)
constexpr uint8_t EFF_BUZZ1_100        = 47;   // used by the calibration test buzz

struct Pattern {
  const char *description;
  uint8_t motors;
  uint8_t seq[8];
  uint8_t plays;
  uint8_t priority;
};

// Indexed by app_state::PatternId. Starting values; VERIFY each by the
// blindfold test (left/right must be told apart instantly, link lost and low
// battery must not be mistaken for an alert).
constexpr Pattern PATTERNS[app_state::PAT_COUNT] = {
  // PAT_NONE
  {"none", 0, {0}, 0, 0},
  // PAT_ALERT_LEFT 'L': strong, fast pulse, left only
  {"alert left", MOTORS_LEFT,
   {EFF_STRONG_CLICK_100, WAIT_MS(50), EFF_STRONG_CLICK_100, WAIT_MS(50), EFF_STRONG_CLICK_100}, 1, 3},
  // PAT_ALERT_RIGHT 'R': strong, fast pulse, right only
  {"alert right", MOTORS_RIGHT,
   {EFF_STRONG_CLICK_100, WAIT_MS(50), EFF_STRONG_CLICK_100, WAIT_MS(50), EFF_STRONG_CLICK_100}, 1, 3},
  // PAT_ALERT_BOTH 'B': strong pulse, both sides
  {"alert both", MOTORS_BOTH, {EFF_TRIPLE_CLICK_100}, 1, 3},
  // PAT_LINK_LOST: distinct long buzz, both sides (prototype: effect 16, ~1 s)
  {"link lost", MOTORS_BOTH, {EFF_ALERT_1000MS}, 1, 2},
  // PAT_LOW_BATTERY: distinct warning, both sides
  {"low battery", MOTORS_BOTH, {EFF_DOUBLE_CLICK_100, WAIT_MS(300), EFF_DOUBLE_CLICK_100}, 1, 1},
  // PAT_ADVISORY: placeholder, priority 2, pattern not designed yet
  // PAT_OVERHEAT: placeholder, priority 2, pattern not designed yet
};

// ---- Compile-time checks ----------------------------------------------------
// Written as single-return recursion: the 2.0.x board package compiles C++11.
constexpr bool slot_valid(uint8_t s) {
  return (s & drv2605l_regs::SEQ_WAIT_BIT) != 0 || s <= drv2605l_regs::EFFECT_MAX_ID;
}
constexpr bool slots_valid(const Pattern &p, uint8_t i = 0) {
  return i >= 8 || (slot_valid(p.seq[i]) && slots_valid(p, (uint8_t)(i + 1)));
}
constexpr bool table_valid(uint8_t i = 1) {
  return i >= app_state::PAT_COUNT
         || (slots_valid(PATTERNS[i]) && PATTERNS[i].motors != 0 && PATTERNS[i].plays > 0 && PATTERNS[i].seq[0] != 0
             && table_valid((uint8_t)(i + 1)));
}
static_assert(sizeof(PATTERNS) / sizeof(PATTERNS[0]) == app_state::PAT_COUNT, "one entry per PatternId");
static_assert(table_valid(), "pattern with no motors, no plays, empty sequence or an effect above 123");

}  // namespace haptic_patterns
