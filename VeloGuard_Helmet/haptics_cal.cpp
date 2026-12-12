// =============================================================================
// haptics_cal.cpp - DRV2605L auto-calibration, run on request from the console
//
// Purpose : calibrate one driver with its motor mounted in the helmet, print
//           the results in a form that pastes straight into config.h.
// Owns    : the calibration state machine (one calibration at a time).
// Depends : config.h, log.h, drv2605l.h, drv2605l_regs.h, haptic_patterns.h.
// Failure : DIAG_RESULT = 1 or a timeout ends with CAL_FAILED; the haptics
//           task then re-writes the stored configuration. Results are only
//           ever kept in RAM (until reset) and printed: never automatic at
//           boot, never written to the one-time memory.
//
// Steps (DRV2605L datasheet 8.5.6 "Auto Calibration Procedure"):
//   the inputs (step 3) are already set by drv2605l::configure() from config.h;
//   MODE = 7 (step 2), GO = 1 (step 4), wait for GO to clear, check
//   DIAG_RESULT (step 5), read A_CAL_COMP, A_CAL_BEMF, BEMF_GAIN.
// Then a short test buzz: LRA_PERIOD (0x22) and VBAT (0x21) are only valid
// while a waveform plays (8.6.27, 8.6.28), so they are read mid-buzz.
// =============================================================================
#include "haptics_internal.h"
#include "haptic_patterns.h"
#include "drv2605l_regs.h"
#include "config.h"
#include "log.h"

#if FEATURE_HAPTICS  // whole file: nothing to build without the haptics module

namespace haptics {
namespace cal {

namespace R = drv2605l_regs;
static const char *TAG = "cal";

enum Step : uint8_t { ST_IDLE = 0, ST_CALIBRATING, ST_BUZZ, ST_BUZZ_END };

static Step s_step = ST_IDLE;
static const drv2605l::Drv *s_drv = nullptr;
static uint8_t s_motor = 0;
static uint32_t s_step_ms = 0;
static uint8_t s_comp = 0, s_bemf = 0, s_gain = 0, s_period = 0, s_vbat = 0;
static bool s_passed = false;

bool active() {
  return s_step != ST_IDLE;
}

void abort() {
  if (s_step != ST_IDLE) {
    LOGW(TAG, "calibration aborted: drivers no longer allowed on");
  }
  s_step = ST_IDLE;
}

bool start(const drv2605l::Drv &d, uint8_t motor, uint32_t now_ms) {
  s_drv = &d;
  s_motor = motor;
  LOGI(TAG, "%s: auto-calibration started (motor must be mounted; takes about 1.2 s)", d.name);
  if (!drv2605l::write_reg(d, R::MODE, R::MODE_AUTO_CALIBRATION) || !drv2605l::go(d)) {
    return false;
  }
  s_step = ST_CALIBRATING;
  s_step_ms = now_ms;
  return true;
}

static Result fail(const char *why) {
  LOGE(TAG, "%s: calibration FAILED: %s. Stored config.h values are re-applied.", s_drv->name, why);
  (void)drv2605l::standby(*s_drv);
  s_step = ST_IDLE;
  return CAL_FAILED;
}

static void print_results() {
  const drv2605l::Drv &d = *s_drv;
  const uint32_t period_us = (uint32_t)s_period * R::LRA_PERIOD_NS_PER_BIT / 1000;
  const uint32_t vdd_mv = (uint32_t)s_vbat * 5600 / 255;  // 8.6.27: VDD = VBAT x 5.6 V / 255
  LOGI(TAG, "%s: PASS  A_CAL_COMP 0x%02X  A_CAL_BEMF 0x%02X  BEMF_GAIN %u", d.name, s_comp, s_bemf, s_gain);
  LOGI(TAG, "%s: LRA_PERIOD 0x%02X = %lu us (%lu Hz), VDD %lu mV during the buzz", d.name, s_period,
       (unsigned long)period_us, (unsigned long)(period_us ? 1000000UL / period_us : 0), (unsigned long)vdd_mv);
  if (period_us < 4500 || period_us > 5500) {
    LOGW(TAG, "%s: period is not near 5 ms (200 Hz motor): check the motor is mounted and connected", d.name);
  }
  LOGI(TAG, "Paste into config.h (active now until reset):");
  LOGI(TAG, "constexpr DrvCal CAL_%s = {true, 0x%02X, 0x%02X, %u, false};", s_motor == 0 ? "RIGHT" : "LEFT", s_comp,
       s_bemf, s_gain);
}

Result poll(uint32_t now_ms) {
  if (s_step == ST_IDLE) {
    return CAL_IDLE;
  }
  const drv2605l::Drv &d = *s_drv;
  const uint32_t elapsed = now_ms - s_step_ms;
  bool busy = false;
  switch (s_step) {
    case ST_CALIBRATING: {
      if (!drv2605l::is_busy(d, &busy)) {
        return fail("GO read failed");
      }
      if (busy) {
        return (elapsed > cfg::CAL_TIMEOUT_MS) ? fail("GO did not clear") : CAL_RUNNING;
      }
      uint8_t status = 0, fb = 0;
      // DIAG_RESULT is valid once GO has cleared and clears on read (8.6.1).
      if (!drv2605l::read_reg(d, R::STATUS, &status) || !drv2605l::read_reg(d, R::A_CAL_COMP, &s_comp)
          || !drv2605l::read_reg(d, R::A_CAL_BEMF, &s_bemf) || !drv2605l::read_reg(d, R::FEEDBACK_CTRL, &fb)) {
        return fail("reading results failed");
      }
      s_gain = fb & R::FB_BEMF_GAIN_MASK;
      if (status & R::STATUS_DIAG_RESULT) {
        LOGW(TAG, "%s: DIAG_RESULT = 1 (A_CAL_COMP 0x%02X A_CAL_BEMF 0x%02X BEMF_GAIN %u)", d.name, s_comp, s_bemf,
             s_gain);
        return fail("did not converge (check motor, mounting, RATED_VOLTAGE/OD_CLAMP)");
      }
      const uint8_t seq[8] = {haptic_patterns::EFF_BUZZ1_100};
      if (!drv2605l::ready(d) || !drv2605l::load_sequence(d, seq) || !drv2605l::go(d)) {
        return fail("test buzz failed");
      }
      s_passed = true;
      s_step = ST_BUZZ;
      s_step_ms = now_ms;
      return CAL_RUNNING;
    }
    case ST_BUZZ:
      if (elapsed < cfg::CAL_TEST_BUZZ_READ_MS) {
        return CAL_RUNNING;
      }
      if (!drv2605l::read_reg(d, R::LRA_PERIOD, &s_period) || !drv2605l::read_reg(d, R::VBAT, &s_vbat)) {
        return fail("reading LRA_PERIOD failed");
      }
      s_step = ST_BUZZ_END;
      s_step_ms = now_ms;
      return CAL_RUNNING;
    case ST_BUZZ_END:
      if (!drv2605l::is_busy(d, &busy)) {
        return fail("GO read failed");
      }
      if (busy && elapsed < cfg::PATTERN_TIMEOUT_MS) {
        return CAL_RUNNING;
      }
      (void)drv2605l::standby(d);
      print_results();
      s_step = ST_IDLE;
      return s_passed ? CAL_PASSED : CAL_FAILED;
    default:
      s_step = ST_IDLE;
      return CAL_IDLE;
  }
}

}  // namespace cal
}  // namespace haptics

#endif  // FEATURE_HAPTICS
