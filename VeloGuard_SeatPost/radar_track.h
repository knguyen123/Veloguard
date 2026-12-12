// =============================================================================
// radar_track.h - turns the radar's targets into helmet alerts
//
// Purpose : once per radar frame, merge the radar's targets into vehicles,
//           follow each vehicle, and decide what the helmet should get.
// Owns    : a small table of vehicles and the send timing. No hardware, no
//           heap: testable on a PC.
// Depends : config.h (thresholds), kmd7.h (Target), link_protocol.h.
// Failure : none of its own. Garbage targets can at worst cause an alert.
//
// MERGING. The K-MD7 often reports one car as several targets (bumper,
// mirrors, wheels), each with its own tracking ID, and it reuses IDs. Every
// frame the targets are grouped into clusters: same speed (within
// MERGE_SPEED_KMH) and within MERGE_DISTANCE_M of each other along the road;
// inside MERGE_Y_GATE_MAX_M they must also be within MERGE_Y_CM sideways, so
// two cars side by side close in stay apart. Each cluster is then matched to
// a vehicle by where that vehicle should be now (its last distance minus its
// closing speed times the time since), not by radar ID. A cluster nobody
// claims that sits just behind a vehicle matched this frame (ABSORB_DISTANCE_M,
// same speed, beside it) is another piece of that car, not a new one.
//
// SIDE. Sideways offset y = distance x sin(angle) is averaged over the vehicle
// (exponentially weighted over SIDE_WINDOW_SAMPLES). The side is called when
// there are enough samples, the mean is far enough from the centre line, its
// standard error is small, and the mean is at least SIDE_MIN_Z_X10 / 10
// standard errors from zero; kept until the mean falls below half the offset
// threshold. y > 0 = rider's LEFT, set by RADAR_ANGLE_SIGN_RIDER_LEFT (VERIFY).
//
// LEVELS (all thresholds in config.h, all VERIFY on the road):
//   threat    closing >= ALERT_MIN_CLOSING_KMH, within ALERT_MAX_DISTANCE_M,
//             and within ALERT_NEAR_DISTANCE_M or reaching the rider within
//             ALERT_MAX_TTC_MS.
//   ADVISORY  a vehicle that becomes a threat gets ONE alert: its side if
//             already known, else 'B'. No repeats. A vehicle that turns up
//             within ADVISORY_MIN_GAP_MS of the last advisory is covered by it.
//   URGENT    fast pulses: the command is re-sent every URGENT_REPEAT_MS while
//             the condition lasts. Either
//     turn    the rider's turn signal is on, and a vehicle on that side or
//             behind (side not decided) reaches the rider within
//             TURN_URGENT_TTC_MS: pulses on the turn side ("not safe to move
//             over / turn"). Only a car clearly on the other side is skipped;
//     close   a vehicle in line with the rider (|mean y| <= CLOSE_PASS_Y_CM,
//             after CLOSE_PASS_MIN_SAMPLES frames) reaches the rider within
//             URGENT_TTC_MS: a close pass or a car about to hit; pulses on its
//             side, 'B' if not decided.
//   Urgent sides that disagree give 'B'. Never two commands within
//   ALERT_MIN_GAP_MS.
// The helmet needs no change: urgency is the same 'L' / 'R' / 'B' sent fast.
// =============================================================================
#pragma once
#include <stdint.h>
#include "kmd7.h"

namespace radar_track {

enum Level : uint8_t { LEVEL_NONE = 0, LEVEL_ADVISORY, LEVEL_URGENT };
enum Reason : uint8_t { REASON_NONE = 0, REASON_NEW_CAR, REASON_CLOSE_PASS, REASON_TURN };
const char *level_name(Level l);
const char *reason_name(Reason r);

struct Decision {
  char command;          // 0 = send nothing this frame, else 'L' 'R' 'B'
  Level level;           // of `command` (LEVEL_NONE when nothing is sent)
  Reason reason;         // of `command`
  char urgent;           // urgent side right now, sent or not (0 = none)
  Reason urgent_reason;  // why it is urgent (REASON_TURN wins over REASON_CLOSE_PASS)
  uint8_t vehicles;      // vehicles being followed (merged targets)
  uint8_t threats;       // of those, threats or urgent this frame
  uint16_t nearest_threat_m;       // 0 = none
  int16_t nearest_speed_kmh_x100;  // radar speed of the nearest threat (negative = approaching)
  int16_t nearest_angle_deg_x100;  // radar angle of the nearest threat
  uint32_t nearest_ttc_ms;         // time for the nearest threat to reach the rider
};

struct VehicleInfo {
  uint8_t id;          // running number, for the log
  uint8_t points;      // radar targets merged into it in its last frame
  bool fresh;          // seen within VEHICLE_HOLD_MS
  Level level;
  char side;           // 'L', 'R' or 'B' (not decided)
  uint16_t dist_m;
  int16_t closing_kmh_x10;
  int16_t speed_kmh_x100;  // radar reading of the nearest point: negative = approaching
  int16_t angle_deg_x100;  // radar reading (before RADAR_ANGLE_SIGN_RIDER_LEFT)
  uint32_t ttc_ms;     // 0 = not closing
  int32_t mean_y_cm;   // + = rider's left
  uint16_t stderr_cm;
  uint16_t samples;
};

void reset();  // forget everything (radar restart)
// Once per radar frame (DONE). turn = the rider's turn signal now: 0, 'L' or 'R'.
Decision update(const kmd7::Target *t, uint8_t n, uint32_t now_ms, char turn);
uint8_t vehicle_count();
bool vehicle_at(uint8_t i, VehicleInfo *out);  // for the verbose log

}  // namespace radar_track
