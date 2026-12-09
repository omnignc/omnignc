// SPDX-License-Identifier: MIT
#include <doctest/doctest.h>

#include <cmath>
#include <limits.h>
#include <stdint.h>

#include "core/pid.h"

using namespace omnignc::core;

namespace {

float make_nan_pid() {
  float f = 0.0f;
  const uint32_t bits = 0x7FC00001u;
  __builtin_memcpy(&f, &bits, sizeof(f));
  return f;
}

}  // namespace

TEST_CASE("pid: T1-PID-01 dt_us clamp, split kf_rate vs kf_boost, and D-on-measurement seeding") {
  CHECK(pid_clamp_dt_us(0u) == 100u);
  CHECK(pid_clamp_dt_us(99u) == 100u);
  CHECK(pid_clamp_dt_us(100u) == 100u);
  CHECK(pid_clamp_dt_us(2000u) == 2000u);
  CHECK(pid_clamp_dt_us(20000u) == 20000u);
  CHECK(pid_clamp_dt_us(99999u) == 20000u);

  // Split FF: FixedWing kf_rate is proportional to stick setpoint; Quad kf_boost differentiates stick
  PidAxisConfig fw_cfg{};
  fw_cfg.kp_q10 = 0;
  fw_cfg.ki_q10 = 0;
  fw_cfg.kd_q10 = 1024;       // 1.0 D gain
  fw_cfg.kf_rate_q10 = 512;   // 0.5 proportional FF
  fw_cfg.kf_boost_q10 = 0;
  fw_cfg.iterm_limit = 400;
  fw_cfg.out_limit = 1000;
  fw_cfg.relax_thresh = 100;

  PidAxisState st{};
  pid_axis_init(st, 0);

  // Cold entry with non-zero setpoint=400 and gyro=150: seeded on entry -> zero D-kick!
  const int16_t out0 = pid_axis_step(st, fw_cfg, 400, 150, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.last_d == 0);
  CHECK(st.last_ff == 200);
  CHECK(out0 == 200);

  // Huge step change in setpoint (400 -> -800) with constant gyro=150 -> D-term MUST stay 0!
  const int16_t out1 = pid_axis_step(st, fw_cfg, -800, 150, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.last_d == 0);
  CHECK(st.last_ff == -400);
  CHECK(out1 == -400);

  // Gyro measurement change (150 -> 250) produces opposing negative D-term (-100)
  (void)pid_axis_step(st, fw_cfg, 0, 250, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.last_d == -100);

  // Mode change notification reseeds prev_gyro & prev_setpoint on next step (zero spike!)
  pid_axis_notify_mode_change(st);
  (void)pid_axis_step(st, fw_cfg, 600, -500, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.last_d == 0);

  // Multirotor kf_boost responds only to setpoint derivative, decays to 0 on steady setpoint
  PidAxisConfig quad_cfg{};
  quad_cfg.kd_q10 = 0;
  quad_cfg.kf_rate_q10 = 0;
  quad_cfg.kf_boost_q10 = 512;  // 0.5 derivative boost
  quad_cfg.out_limit = 0;       // 0 defaults to 1000
  quad_cfg.iterm_limit = 0;     // 0 defaults to out_limit

  PidAxisState qst{};
  pid_axis_init(qst, 0);
  (void)pid_axis_step(qst, quad_cfg, 0, 0, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(qst.last_ff == 0);

  // Step setpoint 0 -> 300 at dt=2000 us -> ff_boost = +150
  (void)pid_axis_step(qst, quad_cfg, 300, 0, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(qst.last_ff == 150);

  // Hold setpoint 300 -> ff_boost returns to 0
  (void)pid_axis_step(qst, quad_cfg, 300, 0, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(qst.last_ff == 0);
}

TEST_CASE("pid: T1-PID-01 conditional anti-windup, FW low-throttle immunity, FW I-term relax, overflow") {
  PidAxisConfig cfg{};
  cfg.kp_q10 = 2048;      // 2.0
  cfg.ki_q10 = 1024;      // 1.0
  cfg.kd_q10 = 0;
  cfg.kf_rate_q10 = 0;
  cfg.kf_boost_q10 = 0;
  cfg.iterm_limit = 500;
  cfg.out_limit = 1000;
  cfg.relax_thresh = 100;

  // 1. Conditional anti-windup: saturated positive output freezes positive windup, allows unwind
  PidAxisState st{};
  pid_axis_init(st, 0);
  // Moderate error=200 (P=400 < 1000) integrates I-term up
  for (int i = 0; i < 10; ++i) {
    (void)pid_axis_step(st, cfg, 200, 0, 2000u, AirframeClass::Multirotor, 0u);
  }
  const int32_t i_mid = st.iterm_q10;
  CHECK(i_mid > 0);

  // Saturated positive error=800 (P=1600 >= 1000, err > 0) MUST freeze positive integration
  (void)pid_axis_step(st, cfg, 800, 0, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(st.iterm_q10 == i_mid);

  // Negative error=-50 while pre_unsat could still be high unwinds I-term immediately
  (void)pid_axis_step(st, cfg, -50, 0, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(st.iterm_q10 < i_mid);

  // Negative saturation freezes negative windup and allows positive unwind while still saturated
  pid_axis_init(st, 0);
  for (int i = 0; i < 10; ++i) {
    (void)pid_axis_step(st, cfg, -200, 0, 2000u, AirframeClass::Multirotor, 0u);
  }
  const int32_t i_neg = st.iterm_q10;
  CHECK(i_neg < 0);
  (void)pid_axis_step(st, cfg, -800, 0, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(st.iterm_q10 == i_neg);

  // Unwind while pre_unsat is STILL saturated (>= out_lim with err < 0, and <= -out_lim with err > 0)
  PidAxisState sat_unwind{};
  pid_axis_init(sat_unwind, 1200);
  (void)pid_axis_step(sat_unwind, cfg, -50, 0, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(sat_unwind.iterm_q10 < 0);

  pid_axis_init(sat_unwind, -1200);
  (void)pid_axis_step(sat_unwind, cfg, 50, 0, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(sat_unwind.iterm_q10 > 0);

  // 2. low_throttle_zero_iterm resets I on Multirotor/Surface, but NEVER on FixedWing!
  (void)pid_axis_step(st, cfg, 0, 0, 2000u, AirframeClass::Multirotor, 1u);
  CHECK(st.iterm_q10 == 0);

  PidAxisState fw_st{};
  pid_axis_init(fw_st, 120);  // 120 elevator trim baseline
  for (int i = 0; i < 15; ++i) {
    (void)pid_axis_step(fw_st, cfg, 150, 0, 2000u, AirframeClass::FixedWing, 1u);
  }
  const int32_t fw_i_pos = fw_st.iterm_q10;
  CHECK(fw_i_pos > 0);
  CHECK(fw_st.trim_q10 == 120 * 1024);

  // Opposing stick reversal (sp = -200 < -relax_thresh while iterm_q10 > 0) decays iterm_q10
  // smoothly while preserving trim_q10!
  PidAxisConfig relax_only = cfg;
  relax_only.ki_q10 = 0;
  (void)pid_axis_step(fw_st, relax_only, -200, -200, 2000u, AirframeClass::FixedWing, 1u);
  CHECK(fw_st.iterm_q10 < fw_i_pos);
  CHECK(fw_st.iterm_q10 > 0);
  CHECK(fw_st.trim_q10 == 120 * 1024);

  // Opposite sign relax: negative dynamic iterm_q10 with positive stick > relax_thresh
  fw_st.iterm_q10 = -80000;
  (void)pid_axis_step(fw_st, relax_only, 200, 200, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(fw_st.iterm_q10 > -80000);
  CHECK(fw_st.iterm_q10 < 0);
  CHECK(fw_st.trim_q10 == 120 * 1024);

  // 3. Extreme INT_MAX / INT_MIN inputs never overflow int32_t under UBSan
  PidAxisConfig max_cfg{32767, 32767, 32767, 32767, 32767, 1000, 1000, 0};
  PidAxisState ext_st{};
  pid_axis_init(ext_st, 0);
  CHECK(pid_axis_step(ext_st, max_cfg, INT_MAX, INT_MIN, 1u, AirframeClass::FixedWing, 0u) == 1000);
  CHECK(pid_axis_step(ext_st, max_cfg, INT_MIN, INT_MAX, 999999u, AirframeClass::FixedWing, 0u) ==
        -1000);
}

TEST_CASE("pid: float backend parity, anti-windup, FW relax, mode seed, and NaN guard") {
  const float qnan = make_nan_pid();
  PidAxisConfigFloat cfg{2.0f, 1.0f, 1.0f, 0.5f, 0.5f, 500.0f, 1000.0f, 100.0f};
  PidAxisStateFloat st{};
  pid_axis_float_init(st, 50.0f);

  CHECK(pid_axis_float_step(st, cfg, qnan, 0.0f, 2000u, AirframeClass::FixedWing, 0u) == 0.0f);
  CHECK(pid_axis_float_step(st, cfg, 0.0f, qnan, 2000u, AirframeClass::FixedWing, 0u) == 0.0f);

  // Seeded first step + mode re-seed
  const float u0 = pid_axis_float_step(st, cfg, 200.0f, 200.0f, 2000u, AirframeClass::FixedWing, 1u);
  CHECK(u0 == doctest::Approx(150.0f));  // ff=100 + trim=50, d=0

  pid_axis_float_notify_mode_change(st);
  (void)pid_axis_float_step(st, cfg, 150.0f, 0.0f, 2000u, AirframeClass::FixedWing, 1u);
  CHECK(st.iterm > 0.0f);

  // Opposing stick relax (both directions + same-sign negative stick non-decay)
  const float prev_pos = st.iterm;
  PidAxisConfigFloat relax_cfg = cfg;
  relax_cfg.ki = 0.0f;
  (void)pid_axis_float_step(st, relax_cfg, -200.0f, -200.0f, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.iterm < prev_pos);

  st.iterm = -100.0f;
  (void)pid_axis_float_step(st, relax_cfg, -200.0f, -200.0f, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.iterm == doctest::Approx(-100.0f));
  (void)pid_axis_float_step(st, relax_cfg, 200.0f, 200.0f, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.iterm > -100.0f);

  // FixedWing with relax_thresh == 0 + saturated unwind in both positive and negative directions
  PidAxisConfigFloat def_cfg{2.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  pid_axis_float_init(st, 1200.0f);
  (void)pid_axis_float_step(st, def_cfg, -50.0f, 0.0f, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.iterm < 0.0f);

  pid_axis_float_init(st, -1200.0f);
  (void)pid_axis_float_step(st, def_cfg, 50.0f, 0.0f, 2000u, AirframeClass::FixedWing, 0u);
  CHECK(st.iterm > 0.0f);

  pid_axis_float_init(st, 0.0f);
  (void)pid_axis_float_step(st, def_cfg, 800.0f, 0.0f, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(st.iterm == 0.0f);
  (void)pid_axis_float_step(st, def_cfg, -800.0f, 0.0f, 2000u, AirframeClass::Multirotor, 0u);
  CHECK(st.iterm == 0.0f);
  st.iterm = 120.0f;
  (void)pid_axis_float_step(st, def_cfg, 0.0f, 0.0f, 2000u, AirframeClass::Multirotor, 1u);
  CHECK(st.iterm == 0.0f);
}
