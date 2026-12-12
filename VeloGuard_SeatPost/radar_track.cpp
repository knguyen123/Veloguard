// =============================================================================
// radar_track.cpp - see radar_track.h for the module header
//
// Each frame: (1) group the radar's targets into clusters, (2) match clusters
// to vehicles by predicted distance, (3) forget vehicles not seen for
// TRACK_TIMEOUT_MS, (4) work out each vehicle's level, (5) decide what to send.
// =============================================================================
#include "radar_track.h"
#include "config.h"
#include "link_protocol.h"
#include <math.h>
#include <string.h>

namespace radar_track {

using link_protocol::CMD_ALERT_BOTH;
using link_protocol::CMD_ALERT_LEFT;
using link_protocol::CMD_ALERT_RIGHT;

static const uint8_t MAX_VEHICLES = kmd7::TDAT_MAX_TARGETS;

struct Vehicle {
  bool used;
  bool matched;        // got a cluster this frame
  bool announced;      // an alert (advisory or urgent) has covered it
  bool is_fresh;       // seen within VEHICLE_HOLD_MS (as of the last update)
  uint8_t id;
  uint8_t points;
  uint32_t last_seen_ms;
  uint16_t samples;
  float mean_y_cm;
  float var_cm2;       // exponentially weighted (population) variance of y
  char side;           // latched side, 'B' = not decided
  uint16_t dist_cm;
  int16_t closing_kmh_x10;  // > 0 = coming closer
  int16_t speed_kmh_x100;
  int16_t angle_deg_x100;
  uint32_t ttc_ms;
  // Worked out each frame (step 4):
  bool threat;
  Level level;
  char urgent_side;
  Reason urgent_reason;
};

struct Cluster {
  uint16_t near_cm;          // nearest point: what matters for timing
  uint16_t far_cm;           // farthest point merged so far
  int16_t speed_kmh_x100;    // of the nearest point
  int16_t angle_deg_x100;    // of the nearest point
  float sum_y_cm;
  uint8_t points;
};

static Vehicle s_veh[MAX_VEHICLES];
static uint8_t s_next_id = 1;
static bool s_sent_once = false;
static uint32_t s_last_sent_ms = 0;
static bool s_adv_once = false;
static uint32_t s_last_adv_ms = 0;
static char s_last_urgent = 0;  // urgent command last sent, 0 = urgency ended
static uint32_t s_last_urgent_ms = 0;

const char *level_name(Level l) {
  static const char *const N[] = {"-", "advisory", "URGENT"};
  return (l <= LEVEL_URGENT) ? N[l] : "?";
}
const char *reason_name(Reason r) {
  static const char *const N[] = {"-", "new car", "close pass", "turn"};
  return (r <= REASON_TURN) ? N[r] : "?";
}

void reset() {
  memset(s_veh, 0, sizeof(s_veh));
  s_next_id = 1;
  s_sent_once = false;
  s_adv_once = false;
  s_last_urgent = 0;
}

// Sideways offset of one target, + = rider's left.
static float target_y_cm(const kmd7::Target &t) {
  const float angle_rad = (float)t.angle_deg_x100 * (3.14159265f / 18000.0f);
  return (float)t.distance_cm * sinf(angle_rad) * (float)cfg::RADAR_ANGLE_SIGN_RIDER_LEFT;
}

static char merge_side(char have, char add) {
  return (have == 0 || have == add) ? add : CMD_ALERT_BOTH;
}

// ---- 1. Clusters ----------------------------------------------------------------
static uint8_t make_clusters(const kmd7::Target *t, uint8_t n, Cluster *out) {
  uint8_t order[kmd7::TDAT_MAX_TARGETS];
  if (n > kmd7::TDAT_MAX_TARGETS) {
    n = kmd7::TDAT_MAX_TARGETS;
  }
  for (uint8_t i = 0; i < n; i++) {  // nearest first (insertion sort, n <= 8)
    uint8_t j = i;
    while (j > 0 && t[order[j - 1]].distance_cm > t[i].distance_cm) {
      order[j] = order[j - 1];
      j--;
    }
    order[j] = i;
  }
  uint8_t count = 0;
  for (uint8_t k = 0; k < n; k++) {
    const kmd7::Target &p = t[order[k]];
    const float y = target_y_cm(p);
    Cluster *home = nullptr;
    for (uint8_t c = 0; c < count && home == nullptr; c++) {
      Cluster &cl = out[c];
      const bool along = (uint32_t)p.distance_cm <= (uint32_t)cl.far_cm + cfg::MERGE_DISTANCE_M * 100u;
      const int32_t dv = (int32_t)p.speed_kmh_x100 - (int32_t)cl.speed_kmh_x100;
      const bool same_speed = dv <= (int32_t)cfg::MERGE_SPEED_KMH * 100 && dv >= -(int32_t)cfg::MERGE_SPEED_KMH * 100;
      const bool far_out = p.distance_cm > (uint32_t)cfg::MERGE_Y_GATE_MAX_M * 100u;
      const bool beside = far_out || fabsf(y - cl.sum_y_cm / cl.points) <= (float)cfg::MERGE_Y_CM;
      if (along && same_speed && beside) {
        home = &cl;
      }
    }
    if (home != nullptr) {
      home->far_cm = p.distance_cm;  // sorted: never nearer than what is there
      home->sum_y_cm += y;
      home->points++;
    } else {
      Cluster &cl = out[count++];
      cl.near_cm = p.distance_cm;
      cl.far_cm = p.distance_cm;
      cl.speed_kmh_x100 = p.speed_kmh_x100;
      cl.angle_deg_x100 = p.angle_deg_x100;
      cl.sum_y_cm = y;
      cl.points = 1;
    }
  }
  return count;
}

// ---- 2. Vehicles: side statistics, matching, update ------------------------------
// Exponentially weighted mean and variance. While samples < window this is
// Welford's running mean / population variance; after that each new sample
// has weight 1/window, so a car changing lanes is followed.
static void add_sample(Vehicle &v, float y) {
  if (v.samples < 0xFFFF) {
    v.samples++;
  }
  const float n_eff = (float)((v.samples < cfg::SIDE_WINDOW_SAMPLES) ? v.samples : cfg::SIDE_WINDOW_SAMPLES);
  const float a = 1.0f / n_eff;
  const float d = y - v.mean_y_cm;
  v.mean_y_cm += a * d;
  v.var_cm2 = (1.0f - a) * (v.var_cm2 + a * d * d);
}

static float stderr_cm(const Vehicle &v) {
  const uint16_t n = (v.samples < cfg::SIDE_WINDOW_SAMPLES) ? v.samples : cfg::SIDE_WINDOW_SAMPLES;
  if (n < 2) {
    return 1e9f;
  }
  return sqrtf(v.var_cm2 / (float)(n - 1));  // sample std dev / sqrt(n)
}

static void update_side(Vehicle &v) {
  const float m = v.mean_y_cm;
  const float th = (float)cfg::SIDE_MIN_OFFSET_CM;
  if (v.side == CMD_ALERT_LEFT && m >= th / 2) {
    return;  // hysteresis: keep a called side
  }
  if (v.side == CMD_ALERT_RIGHT && m <= -th / 2) {
    return;
  }
  v.side = CMD_ALERT_BOTH;
  const float se = stderr_cm(v);
  const bool confident = v.samples >= cfg::SIDE_MIN_SAMPLES && se <= (float)cfg::SIDE_MAX_STDERR_CM
                         && fabsf(m) * 10.0f >= se * (float)cfg::SIDE_MIN_Z_X10;
  if (confident) {
    if (m >= th) {
      v.side = CMD_ALERT_LEFT;
    } else if (m <= -th) {
      v.side = CMD_ALERT_RIGHT;
    }
  }
}

// Where vehicle v should be now: last distance minus closing speed x time.
// 1 km/h = 1/36 cm per ms, so closing_kmh_x10 x dt_ms / 360 = cm moved.
static int32_t predicted_cm(const Vehicle &v, uint32_t now) {
  const int32_t dt = (int32_t)(now - v.last_seen_ms);
  return (int32_t)v.dist_cm - ((int32_t)v.closing_kmh_x10 * dt) / 360;
}

static Vehicle *match(const Cluster &c, uint32_t now) {
  Vehicle *best = nullptr;
  int32_t best_err = 0;
  const int32_t c_closing_x10 = -(int32_t)c.speed_kmh_x100 / 10;
  for (Vehicle &v : s_veh) {
    if (!v.used || v.matched) {
      continue;
    }
    int32_t err = (int32_t)c.near_cm - predicted_cm(v, now);
    err = (err < 0) ? -err : err;
    int32_t dv = c_closing_x10 - (int32_t)v.closing_kmh_x10;
    dv = (dv < 0) ? -dv : dv;
    if (err <= (int32_t)cfg::ASSOC_GATE_M * 100 && dv <= (int32_t)cfg::ASSOC_SPEED_KMH * 10
        && (best == nullptr || err < best_err)) {
      best = &v;
      best_err = err;
    }
  }
  return best;
}

// A cluster no vehicle claimed: if it sits just behind a vehicle matched this
// frame, at the same speed and beside it, it is another piece of that car.
static bool absorb(const Cluster &c) {
  const float y = c.sum_y_cm / c.points;
  for (Vehicle &v : s_veh) {
    if (!v.used || !v.matched) {
      continue;
    }
    const int32_t gap = (int32_t)c.near_cm - (int32_t)v.dist_cm;
    const int32_t dv = (int32_t)c.speed_kmh_x100 - (int32_t)v.speed_kmh_x100;
    const bool behind = gap >= -200 && gap <= (int32_t)cfg::ABSORB_DISTANCE_M * 100;
    const bool same_speed = dv <= (int32_t)cfg::MERGE_SPEED_KMH * 100 && dv >= -(int32_t)cfg::MERGE_SPEED_KMH * 100;
    const bool far_out = c.near_cm > (uint32_t)cfg::MERGE_Y_GATE_MAX_M * 100u;
    const bool beside = far_out || fabsf(y - v.mean_y_cm) <= (float)cfg::MERGE_Y_CM;
    if (behind && same_speed && beside) {
      v.points = (uint8_t)(v.points + c.points);
      return true;
    }
  }
  return false;
}

static Vehicle *new_vehicle() {
  Vehicle *slot = nullptr;
  for (Vehicle &v : s_veh) {
    if (!v.used) {
      slot = &v;
      break;
    }
  }
  if (slot == nullptr) {  // full: take over the vehicle seen longest ago (never one matched this frame)
    for (Vehicle &v : s_veh) {
      if (!v.matched && (slot == nullptr || (int32_t)(v.last_seen_ms - slot->last_seen_ms) < 0)) {
        slot = &v;
      }
    }
  }
  if (slot == nullptr) {
    return nullptr;  // more clusters than slots this frame: the farthest are skipped
  }
  memset(slot, 0, sizeof(*slot));
  slot->used = true;
  slot->id = s_next_id;
  s_next_id = (uint8_t)((s_next_id == 255) ? 1 : s_next_id + 1);
  slot->side = CMD_ALERT_BOTH;
  return slot;
}

static void apply(Vehicle &v, const Cluster &c, uint32_t now) {
  v.matched = true;
  v.last_seen_ms = now;
  v.points = c.points;
  v.dist_cm = c.near_cm;
  v.speed_kmh_x100 = c.speed_kmh_x100;
  v.angle_deg_x100 = c.angle_deg_x100;
  // K-MD7 ds 3.3: negative speed = approaching.
  const int32_t closing_x100 = -(int32_t)c.speed_kmh_x100;
  v.closing_kmh_x10 = (int16_t)(closing_x100 / 10);
  // Time to reach the rider: t [ms] = d [cm] x 3600 / v [km/h x100]. 20 m at 36 km/h = 2000 ms.
  v.ttc_ms = (closing_x100 > 0) ? (uint32_t)(((uint64_t)c.near_cm * 3600u) / (uint32_t)closing_x100) : 0;
  add_sample(v, c.sum_y_cm / c.points);
  update_side(v);
}

// ---- 4. Levels ----------------------------------------------------------------------
static void classify(Vehicle &v, char turn) {
  v.threat = false;
  v.level = LEVEL_NONE;
  v.urgent_side = 0;
  v.urgent_reason = REASON_NONE;
  const bool closing = v.closing_kmh_x10 >= (int16_t)(cfg::ALERT_MIN_CLOSING_KMH * 10);
  const bool in_range = v.dist_cm <= (uint32_t)cfg::ALERT_MAX_DISTANCE_M * 100u;
  if (!closing || !in_range) {
    return;
  }
  const bool near = v.dist_cm <= (uint32_t)cfg::ALERT_NEAR_DISTANCE_M * 100u;
  v.threat = near || v.ttc_ms <= cfg::ALERT_MAX_TTC_MS;

  const bool turning = (turn == CMD_ALERT_LEFT || turn == CMD_ALERT_RIGHT);
  // y > 0 = rider's left. "Other side" = right when signalling left, and back.
  const float other_y = (turn == CMD_ALERT_LEFT) ? -v.mean_y_cm : v.mean_y_cm;
  const bool other_side = (v.side != CMD_ALERT_BOTH && v.side != turn)
                          || (v.samples >= cfg::SIDE_MIN_SAMPLES && other_y >= (float)cfg::SIDE_MIN_OFFSET_CM
                              && other_y * 10.0f >= stderr_cm(v) * (float)cfg::TURN_OTHER_SIDE_Z_X10);
  if (turning && !other_side && v.ttc_ms <= cfg::TURN_URGENT_TTC_MS) {
    v.level = LEVEL_URGENT;
    v.urgent_side = turn;
    v.urgent_reason = REASON_TURN;
    return;
  }
  const bool in_line = v.samples >= cfg::CLOSE_PASS_MIN_SAMPLES && fabsf(v.mean_y_cm) <= (float)cfg::CLOSE_PASS_Y_CM;
  if (in_line && v.ttc_ms <= cfg::URGENT_TTC_MS) {
    v.level = LEVEL_URGENT;
    v.urgent_side = v.side;
    v.urgent_reason = REASON_CLOSE_PASS;
    return;
  }
  if (v.threat) {
    v.level = LEVEL_ADVISORY;
  }
}

static bool fresh(const Vehicle &v, uint32_t now) {
  return v.used && (now - v.last_seen_ms) <= cfg::VEHICLE_HOLD_MS;
}

// ---- 5. Decision -----------------------------------------------------------------------
Decision update(const kmd7::Target *targets, uint8_t n, uint32_t now, char turn) {
  for (Vehicle &v : s_veh) {  // forget vehicles the radar has stopped reporting
    if (v.used && (now - v.last_seen_ms) > cfg::TRACK_TIMEOUT_MS) {
      v.used = false;
    }
    v.matched = false;
  }
  Cluster clusters[kmd7::TDAT_MAX_TARGETS];
  const uint8_t nc = make_clusters(targets, n, clusters);
  for (uint8_t c = 0; c < nc; c++) {  // nearest first: they get first pick
    Vehicle *v = match(clusters[c], now);
    if (v == nullptr) {
      if (absorb(clusters[c])) {
        continue;
      }
      v = new_vehicle();
    }
    if (v != nullptr) {
      apply(*v, clusters[c], now);
    }
  }

  Decision d = {};
  char unannounced_sides = 0;
  Reason urgent_reason = REASON_NONE;
  for (Vehicle &v : s_veh) {
    if (!v.used) {
      continue;
    }
    d.vehicles++;
    v.is_fresh = fresh(v, now);
    if (!v.is_fresh) {  // briefly lost: keep it, but it does not drive alerts
      v.threat = false;
      v.level = LEVEL_NONE;
      continue;
    }
    classify(v, turn);
    if (v.level == LEVEL_NONE) {
      continue;
    }
    d.threats++;
    const uint16_t m = (uint16_t)(v.dist_cm / 100);
    if (d.nearest_threat_m == 0 || m < d.nearest_threat_m) {
      d.nearest_threat_m = (m == 0) ? 1 : m;
      d.nearest_speed_kmh_x100 = v.speed_kmh_x100;
      d.nearest_angle_deg_x100 = v.angle_deg_x100;
      d.nearest_ttc_ms = v.ttc_ms;
    }
    if (v.level == LEVEL_URGENT) {
      d.urgent = merge_side(d.urgent, v.urgent_side);
      if (urgent_reason != REASON_TURN) {
        urgent_reason = v.urgent_reason;  // a turn conflict is the one to report
      }
    } else if (!v.announced) {
      unannounced_sides = merge_side(unannounced_sides, v.side);
    }
  }

  const uint32_t since_any = now - s_last_sent_ms;
  const bool gap_ok = !s_sent_once || since_any >= cfg::ALERT_MIN_GAP_MS;

  d.urgent_reason = urgent_reason;
  if (d.urgent != 0) {
    // Fast pulses: send now when urgency starts or changes side, then every
    // URGENT_REPEAT_MS for as long as it lasts.
    const bool due = d.urgent != s_last_urgent || (now - s_last_urgent_ms) >= cfg::URGENT_REPEAT_MS;
    for (Vehicle &v : s_veh) {
      if (fresh(v, now) && v.level != LEVEL_NONE) {
        v.announced = true;  // urgency covers the advisory
      }
    }
    if (due && gap_ok) {
      d.command = d.urgent;
      d.level = LEVEL_URGENT;
      d.reason = urgent_reason;
      s_last_urgent = d.urgent;
      s_last_urgent_ms = now;
    }
  } else {
    s_last_urgent = 0;  // the next urgency starts at once
    if (unannounced_sides != 0) {
      const bool recent = s_adv_once && (now - s_last_adv_ms) < cfg::ADVISORY_MIN_GAP_MS;
      if (recent || gap_ok) {
        for (Vehicle &v : s_veh) {
          if (fresh(v, now) && v.level == LEVEL_ADVISORY) {
            v.announced = true;  // one alert per vehicle; a car right behind another rides on its alert
          }
        }
      }
      if (!recent && gap_ok) {
        d.command = unannounced_sides;
        d.level = LEVEL_ADVISORY;
        d.reason = REASON_NEW_CAR;
        s_adv_once = true;
        s_last_adv_ms = now;
      }
    }
  }
  if (d.command != 0) {
    s_sent_once = true;
    s_last_sent_ms = now;
  }
  return d;
}

uint8_t vehicle_count() {
  uint8_t n = 0;
  for (const Vehicle &v : s_veh) {
    n += v.used ? 1 : 0;
  }
  return n;
}

bool vehicle_at(uint8_t i, VehicleInfo *out) {
  for (const Vehicle &v : s_veh) {
    if (!v.used) {
      continue;
    }
    if (i-- != 0) {
      continue;
    }
    out->id = v.id;
    out->points = v.points;
    out->fresh = v.is_fresh;
    out->level = v.level;
    out->side = v.side;
    out->dist_m = (uint16_t)(v.dist_cm / 100);
    out->closing_kmh_x10 = v.closing_kmh_x10;
    out->speed_kmh_x100 = v.speed_kmh_x100;
    out->angle_deg_x100 = v.angle_deg_x100;
    out->ttc_ms = v.ttc_ms;
    out->mean_y_cm = (int32_t)lroundf(v.mean_y_cm);
    const float se = stderr_cm(v);
    out->stderr_cm = (se > 65535.0f) ? 65535 : (uint16_t)se;
    out->samples = v.samples;
    return true;
  }
  return false;
}

}  // namespace radar_track
