// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

#include <etl/type_traits.h>

namespace omnignc::core {

enum class AirframeClass : uint8_t {
  FixedWing = 0,
  Multirotor = 1,
  Surface = 2
};

struct PidAxisConfig {
  int16_t kp_q10;
  int16_t ki_q10;
  int16_t kd_q10;
  int16_t kf_rate_q10;   // Fixed-wing proportional stick feed-forward
  int16_t kf_boost_q10;  // Multirotor stick-derivative boost feed-forward
  int16_t iterm_limit;   // Max |I| contribution in normalized [-1000..1000] units
  int16_t out_limit;     // Max |PID| output in normalized [-1000..1000] units
  int16_t relax_thresh;  // Setpoint threshold for FW opposing I-term relax (0 = off)
};

struct PidAxisState {
  int32_t iterm_q10;     // Dynamic integral accumulator in Q10 output units
  int32_t trim_q10;      // Preserved fixed-wing trim baseline in Q10 output units
  int32_t prev_gyro;
  int32_t prev_setpoint;
  int16_t last_p;
  int16_t last_i;
  int16_t last_d;
  int16_t last_ff;
  uint8_t seeded;
};

static_assert(etl::is_trivially_default_constructible<PidAxisConfig>::value,
              "PidAxisConfig must be trivially default constructible");
static_assert(etl::is_trivially_default_constructible<PidAxisState>::value,
              "PidAxisState must be trivially default constructible");

[[nodiscard]] constexpr uint32_t pid_clamp_dt_us(uint32_t dt_us) {
  if (dt_us < 100u) {
    return 100u;
  }
  if (dt_us > 20000u) {
    return 20000u;
  }
  return dt_us;
}

void pid_axis_init(PidAxisState& st, int16_t initial_trim = 0);

void pid_axis_notify_mode_change(PidAxisState& st);

[[nodiscard]] int16_t pid_axis_step(PidAxisState& st,
                                    const PidAxisConfig& cfg,
                                    int32_t setpoint,
                                    int32_t gyro_meas,
                                    uint32_t dt_us,
                                    AirframeClass airframe,
                                    uint8_t low_throttle_zero_iterm);

#if !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

struct PidAxisConfigFloat {
  float kp;
  float ki;
  float kd;
  float kf_rate;
  float kf_boost;
  float iterm_limit;
  float out_limit;
  float relax_thresh;
};

struct PidAxisStateFloat {
  float iterm;
  float trim;
  float prev_gyro;
  float prev_setpoint;
  uint8_t seeded;
};

static_assert(etl::is_trivially_default_constructible<PidAxisStateFloat>::value,
              "PidAxisStateFloat must be trivially default constructible");

void pid_axis_float_init(PidAxisStateFloat& st, float initial_trim = 0.0f);

void pid_axis_float_notify_mode_change(PidAxisStateFloat& st);

[[nodiscard]] float pid_axis_float_step(PidAxisStateFloat& st,
                                        const PidAxisConfigFloat& cfg,
                                        float setpoint,
                                        float gyro_meas,
                                        uint32_t dt_us,
                                        AirframeClass airframe,
                                        uint8_t low_throttle_zero_iterm);

#endif  // !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

}  // namespace omnignc::core
