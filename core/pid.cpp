// SPDX-License-Identifier: MIT
#include "core/pid.h"

#include "core/codec.h"
#include "core/fixed.h"

namespace omnignc::core {

namespace {

[[nodiscard]] constexpr int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

[[nodiscard]] constexpr int32_t s32_div_u32_nonzero(int32_t num, uint32_t den) {
  if (num >= 0) {
    return static_cast<int32_t>(u32_div_nonzero(static_cast<uint32_t>(num), den));
  }
  const uint32_t mag = static_cast<uint32_t>(-static_cast<int64_t>(num));
  return -static_cast<int32_t>(u32_div_nonzero(mag, den));
}

}  // namespace

void pid_axis_init(PidAxisState& st, int16_t initial_trim) {
  st.iterm_q10 = 0;
  st.trim_q10 = static_cast<int32_t>(initial_trim) * 1024;
  st.prev_gyro = 0;
  st.prev_setpoint = 0;
  st.last_p = 0;
  st.last_i = 0;
  st.last_d = 0;
  st.last_ff = 0;
  st.seeded = 0u;
}

void pid_axis_notify_mode_change(PidAxisState& st) { st.seeded = 0u; }

int16_t pid_axis_step(PidAxisState& st,
                      const PidAxisConfig& cfg,
                      int32_t setpoint,
                      int32_t gyro_meas,
                      uint32_t dt_us,
                      AirframeClass airframe,
                      uint8_t low_throttle_zero_iterm) {
  const uint32_t cdt_us = pid_clamp_dt_us(dt_us);
  const int32_t sp = clamp_i32(setpoint, -16000, 16000);
  const int32_t gm = clamp_i32(gyro_meas, -16000, 16000);
  const int32_t out_lim = (cfg.out_limit > 0) ? static_cast<int32_t>(cfg.out_limit) : 1000;
  const int32_t ilim_q10 =
      ((cfg.iterm_limit > 0) ? static_cast<int32_t>(cfg.iterm_limit) : out_lim) * 1024;

  if (st.seeded == 0u) {
    st.prev_gyro = gm;
    st.prev_setpoint = sp;
    st.seeded = 1u;
  }

  const int32_t err = clamp_i32(sp - gm, -32000, 32000);

  // Proportional term (int32_t intermediate math: max 32000 * 32767 = 1.048e9 < INT32_MAX)
  const int32_t p_term = (static_cast<int32_t>(cfg.kp_q10) * err) >> 10;

  // Split Feed-Forward: kf_rate (FW proportional) + kf_boost (Quad setpoint derivative)
  const int32_t ff_rate = (static_cast<int32_t>(cfg.kf_rate_q10) * sp) >> 10;
  const int32_t dsp = sp - st.prev_setpoint;
  const int32_t dsp_rate = s32_div_u32_nonzero(dsp * 2000, cdt_us);
  const int32_t ff_boost =
      (static_cast<int32_t>(cfg.kf_boost_q10) * clamp_i32(dsp_rate, -32000, 32000)) >> 10;
  const int32_t ff_term = clamp_i32(ff_rate + ff_boost, -out_lim, out_lim);

  // D-term strictly on gyro measurement (zero setpoint kick)
  const int32_t dgyro = gm - st.prev_gyro;
  const int32_t dgyro_rate = s32_div_u32_nonzero(dgyro * 2000, cdt_us);
  const int32_t d_term =
      -((static_cast<int32_t>(cfg.kd_q10) * clamp_i32(dgyro_rate, -32000, 32000)) >> 10);

  st.prev_gyro = gm;
  st.prev_setpoint = sp;

  // Low-throttle I-term reset is strictly disabled on FixedWing.
  if ((low_throttle_zero_iterm != 0u) && (airframe != AirframeClass::FixedWing)) {
    st.iterm_q10 = 0;
  } else {
    // Fixed-wing I-term relax: smoothly decay opposing dynamic I-term while preserving trim_q10.
    if ((airframe == AirframeClass::FixedWing) && (cfg.relax_thresh > 0)) {
      const bool opposing_pos = (sp > cfg.relax_thresh) && (st.iterm_q10 < 0);
      const bool opposing_neg = (sp < -cfg.relax_thresh) && (st.iterm_q10 > 0);
      if (opposing_pos || opposing_neg) {
        st.iterm_q10 -= (st.iterm_q10 >> 3);
      }
    }

    const int32_t cur_i = (st.trim_q10 + st.iterm_q10) >> 10;
    const int32_t pre_unsat = ff_term + p_term + cur_i + d_term;
    const bool sat_pos_windup = (pre_unsat >= out_lim) && (err > 0);
    const bool sat_neg_windup = (pre_unsat <= -out_lim) && (err < 0);
    if (!sat_pos_windup && !sat_neg_windup) {
      // Scale by dt_us / 1000 so ki_q10 integrates consistently across loop rates.
      const int32_t err_dt = s32_div_u32_nonzero(err * static_cast<int32_t>(cdt_us), 2000u);
      const int32_t di_q10 = (static_cast<int32_t>(cfg.ki_q10) * clamp_i32(err_dt, -32000, 32000)) >> 4;
      st.iterm_q10 = clamp_i32(st.iterm_q10 + di_q10, -ilim_q10, ilim_q10);
    }
  }

  const int32_t i_term = clamp_i32((st.trim_q10 + st.iterm_q10) >> 10, -out_lim, out_lim);
  const int32_t total = clamp_i32(ff_term + p_term + i_term + d_term, -out_lim, out_lim);

  st.last_p = static_cast<int16_t>(clamp_i32(p_term, -out_lim, out_lim));
  st.last_i = static_cast<int16_t>(i_term);
  st.last_d = static_cast<int16_t>(clamp_i32(d_term, -out_lim, out_lim));
  st.last_ff = static_cast<int16_t>(ff_term);

  return static_cast<int16_t>(total);
}

#if !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

namespace {

[[nodiscard]] float clamp_pid_f(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

}  // namespace

void pid_axis_float_init(PidAxisStateFloat& st, float initial_trim) {
  st.iterm = 0.0f;
  st.trim = initial_trim;
  st.prev_gyro = 0.0f;
  st.prev_setpoint = 0.0f;
  st.seeded = 0u;
}

void pid_axis_float_notify_mode_change(PidAxisStateFloat& st) { st.seeded = 0u; }

float pid_axis_float_step(PidAxisStateFloat& st,
                          const PidAxisConfigFloat& cfg,
                          float setpoint,
                          float gyro_meas,
                          uint32_t dt_us,
                          AirframeClass airframe,
                          uint8_t low_throttle_zero_iterm) {
  if (!is_finite_bits(setpoint) || !is_finite_bits(gyro_meas)) {
    return 0.0f;
  }
  const uint32_t cdt_us = pid_clamp_dt_us(dt_us);
  const float dt_ratio = static_cast<float>(cdt_us) * (1.0f / 2000.0f);
  const float inv_dt_ratio = 2000.0f / static_cast<float>(cdt_us);

  const float out_lim = (cfg.out_limit > 0.0f) ? cfg.out_limit : 1000.0f;
  const float ilim = (cfg.iterm_limit > 0.0f) ? cfg.iterm_limit : out_lim;

  if (st.seeded == 0u) {
    st.prev_gyro = gyro_meas;
    st.prev_setpoint = setpoint;
    st.seeded = 1u;
  }

  const float err = setpoint - gyro_meas;
  const float p_term = cfg.kp * err;
  const float ff_term =
      clamp_pid_f(cfg.kf_rate * setpoint + cfg.kf_boost * (setpoint - st.prev_setpoint) * inv_dt_ratio,
                  -out_lim,
                  out_lim);
  const float d_term = -cfg.kd * (gyro_meas - st.prev_gyro) * inv_dt_ratio;

  st.prev_gyro = gyro_meas;
  st.prev_setpoint = setpoint;

  if ((low_throttle_zero_iterm != 0u) && (airframe != AirframeClass::FixedWing)) {
    st.iterm = 0.0f;
  } else {
    if ((airframe == AirframeClass::FixedWing) && (cfg.relax_thresh > 0.0f)) {
      const bool opp_pos = (setpoint > cfg.relax_thresh) && (st.iterm < 0.0f);
      const bool opp_neg = (setpoint < -cfg.relax_thresh) && (st.iterm > 0.0f);
      if (opp_pos || opp_neg) {
        st.iterm *= 0.875f;
      }
    }
    const float pre_unsat = ff_term + p_term + (st.trim + st.iterm) + d_term;
    const bool sat_pos = (pre_unsat >= out_lim) && (err > 0.0f);
    const bool sat_neg = (pre_unsat <= -out_lim) && (err < 0.0f);
    if (!sat_pos && !sat_neg) {
      st.iterm = clamp_pid_f(st.iterm + (cfg.ki * err * dt_ratio * 0.0625f), -ilim, ilim);
    }
  }

  const float i_term = clamp_pid_f(st.trim + st.iterm, -out_lim, out_lim);
  return clamp_pid_f(ff_term + p_term + i_term + d_term, -out_lim, out_lim);
}

#endif  // !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

}  // namespace omnignc::core
