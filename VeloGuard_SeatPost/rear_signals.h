// =============================================================================
// rear_signals.h - what the nine rear LEDs should show, from the rider's inputs
//
// Purpose : turn-signal and hazard state from button presses, and the nine
//           PWM values for any moment. No hardware, no heap, no clock of its
//           own: testable on a PC.
// Owns    : the turn / hazard state (one instance, used by the lights task).
// Depends : config.h (timings, PWM levels, LED map).
// Failure : none of its own.
//
// Rules (seatpost-board.md 9):
//   tail      reds at TAIL_PWM; braking: reds at BRAKE_PWM, ambers unaffected
//   left/right that side's three ambers blink together; same side again
//             cancels; the other side switches; TURN_TIMEOUT_MS after the
//             last press it cancels itself
//   hazard    all six ambers flash together; overrides turn signals, no
//             timeout; pressed again: off, and no turn signal resumes;
//             left / right presses are ignored while hazards are on
//   crash     hazards latched after a watchdog reset / crash (app_state) look
//             the same; the hazard button turns them off too
// =============================================================================
#pragma once
#include <stdint.h>

namespace rear_signals {

constexpr uint8_t CHANNELS = 9;

struct Status {
  char turn;     // 0, 'L' or 'R'
  bool hazard;   // ambers flashing as hazards (button or crash latch)
  bool brake;
};

void reset();

// One button press. crash_hazard = the crash latch is set. Returns true when
// the press means "clear the crash latch" (hazard button while it flashes).
bool press_left(uint32_t now, bool crash_hazard);
bool press_right(uint32_t now, bool crash_hazard);
bool press_hazard(uint32_t now, bool crash_hazard);

// The nine PWM values for this moment (indexed by LP5569 output).
Status frame(uint32_t now, bool braking, bool crash_hazard, uint8_t out[CHANNELS]);

}  // namespace rear_signals
