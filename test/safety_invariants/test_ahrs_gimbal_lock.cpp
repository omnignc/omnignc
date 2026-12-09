// SPDX-License-Identifier: MIT
#include <doctest/doctest.h>

#include <cmath>
#include <limits.h>
#include <stdint.h>

#include "core/ahrs.h"
#include "core/codec.h"

using namespace omnignc::core;

namespace {

constexpr float kPi = 3.14159265358979f;

Quatf quat_from_euler_flu(float roll_deg, float pitch_deg, float yaw_deg) {
  const float hr = (roll_deg * kPi / 180.0f) * 0.5f;
  const float hp = (pitch_deg * kPi / 180.0f) * 0.5f;
  const float hy = (yaw_deg * kPi / 180.0f) * 0.5f;

  const float cr = std::cos(hr);
  const float sr = std::sin(hr);
  const float cp = std::cos(hp);
  const float sp = std::sin(hp);
  const float cy = std::cos(hy);
  const float sy = std::sin(hy);

  return Quatf{
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
  };
}

QuatQ14 to_q14(const Quatf& q) {
  return QuatQ14{
      static_cast<int16_t>(std::lround(q.w * 16384.0f)),
      static_cast<int16_t>(std::lround(q.x * 16384.0f)),
      static_cast<int16_t>(std::lround(q.y * 16384.0f)),
      static_cast<int16_t>(std::lround(q.z * 16384.0f)),
  };
}

Vec3Q14 vec_to_q14(const Vec3f& v) {
  return Vec3Q14{
      static_cast<int16_t>(std::lround(v.x * 16384.0f)),
      static_cast<int16_t>(std::lround(v.y * 16384.0f)),
      static_cast<int16_t>(std::lround(v.z * 16384.0f)),
  };
}

float make_bits(uint32_t bits) {
  float f = 0.0f;
  __builtin_memcpy(&f, &bits, sizeof(f));
  return f;
}

}  // namespace

TEST_CASE("safety: T1-AHRS-01 8x8 attitude matrix across +-90 pitch, +-180 roll, antipodal -q") {
  struct AttitudePose {
    float roll_deg;
    float pitch_deg;
  };
  const AttitudePose poses[8] = {
      {0.0f, 0.0f},
      {45.0f, 30.0f},
      {-60.0f, -45.0f},
      {0.0f, 90.0f},    // +90 deg vertical nose-down gimbal lock pole
      {0.0f, -90.0f},   // -90 deg vertical nose-up gimbal lock pole
      {180.0f, 0.0f},   // +180 deg inverted roll
      {-180.0f, 0.0f},  // -180 deg inverted roll
      {135.0f, -35.0f}, // inverted banked pose
  };

  for (size_t s_idx = 0u; s_idx < 8u; ++s_idx) {
    for (size_t t_idx = 0u; t_idx < 8u; ++t_idx) {
      const Quatf q_start = quat_from_euler_flu(poses[s_idx].roll_deg, poses[s_idx].pitch_deg, 15.0f);
      const Quatf q_target = quat_from_euler_flu(poses[t_idx].roll_deg, poses[t_idx].pitch_deg, 0.0f);
      const Vec3f target_f = quat_to_earth_up_f(q_target);
      const Vec3Q14 target_q14 = vec_to_q14(target_f);

      // Antipodal -q invariance check on both float and Q14
      const Quatf neg_q_start{-q_start.w, -q_start.x, -q_start.y, -q_start.z};
      const Vec3f u_pos = quat_to_earth_up_f(q_start);
      const Vec3f u_neg = quat_to_earth_up_f(neg_q_start);
      CHECK(u_pos.x == doctest::Approx(u_neg.x).epsilon(1e-6));
      CHECK(u_pos.y == doctest::Approx(u_neg.y).epsilon(1e-6));
      CHECK(u_pos.z == doctest::Approx(u_neg.z).epsilon(1e-6));

      const QuatQ14 q14_pos = to_q14(q_start);
      const QuatQ14 q14_neg{static_cast<int16_t>(-q14_pos.w),
                            static_cast<int16_t>(-q14_pos.x),
                            static_cast<int16_t>(-q14_pos.y),
                            static_cast<int16_t>(-q14_pos.z)};
      const Vec3Q14 u14_pos = quat_to_earth_up_q14(q14_pos);
      const Vec3Q14 u14_neg = quat_to_earth_up_q14(q14_neg);
      CHECK(u14_pos.x == u14_neg.x);
      CHECK(u14_pos.y == u14_neg.y);
      CHECK(u14_pos.z == u14_neg.z);

      // Drive closed-loop proportional attitude convergence via ahrs_angle_error_f
      AhrsStateFloat af{};
      ahrs_float_init(af, 0.0f, 0.0f, 0u);
      af.q = q_start;
      af.earth_up_b = quat_to_earth_up_f(af.q);

      for (int step = 0; step < 300; ++step) {
        if (step == 50) {
          // Mid-flight antipodal -q sign flip injection must cause zero discontinuity
          af.q = Quatf{-af.q.w, -af.q.x, -af.q.y, -af.q.z};
        }
        const Vec3f err = ahrs_angle_error_f(af.earth_up_b, target_f);
        CHECK(is_finite_bits(err.x));
        CHECK(is_finite_bits(err.y));
        CHECK(is_finite_bits(err.z));
        const float cmd_gyro[3] = {err.x * 6.0f, err.y * 6.0f, err.z * 6.0f};
        const float zero_acc[3] = {0.0f, 0.0f, 0.0f};
        REQUIRE(ahrs_float_update(af, cmd_gyro, zero_acc, 0.0f, 5000u));
      }

      const float dot_final = af.earth_up_b.x * target_f.x + af.earth_up_b.y * target_f.y +
                              af.earth_up_b.z * target_f.z;
      CHECK(dot_final > 0.995f);

      const float q_norm =
          sqrt_pos_f(af.q.w * af.q.w + af.q.x * af.q.x + af.q.y * af.q.y + af.q.z * af.q.z);
      CHECK(q_norm == doctest::Approx(1.0f).epsilon(1e-4));

      // Also verify Q14 closed-loop convergence across the entire 8x8 matrix (including +-90 & 180)
      AhrsStateQ14 aq{};
      ahrs_q14_init(aq, 0, 0, 0u);
      ahrs_q14_set_quat(aq, q14_pos);
      for (int step = 0; step < 300; ++step) {
        if (step == 50) {
          aq.q_q24[0] = -aq.q_q24[0];
          aq.q_q24[1] = -aq.q_q24[1];
          aq.q_q24[2] = -aq.q_q24[2];
          aq.q_q24[3] = -aq.q_q24[3];
        }
        const Vec3Q14 err14 = ahrs_angle_error_q14(aq.earth_up_b, target_q14);
        const int32_t cmd14[3] = {
            (static_cast<int32_t>(err14.x) * 6000) >> 14,
            (static_cast<int32_t>(err14.y) * 6000) >> 14,
            (static_cast<int32_t>(err14.z) * 6000) >> 14,
        };
        const int32_t zero_acc14[3] = {0, 0, 0};
        REQUIRE(ahrs_q14_update(aq, cmd14, zero_acc14, 0u, 5000u));
      }
      const int32_t dot14 = (static_cast<int32_t>(aq.earth_up_b.x) * target_q14.x +
                             static_cast<int32_t>(aq.earth_up_b.y) * target_q14.y +
                             static_cast<int32_t>(aq.earth_up_b.z) * target_q14.z) >>
                            14;
      CHECK(dot14 > 16000);
    }
  }
}

TEST_CASE("safety: T1-AHRS-01 degenerate, NaN, Inf, zero-norm, and overflow input guards") {
  CHECK(sqrt_pos_f(-1.0f) == 0.0f);
  CHECK(sqrt_pos_f(0.0f) == 0.0f);
  CHECK(sqrt_pos_f(4.0f) == doctest::Approx(2.0f));

  // Antipodal degenerate error fallbacks (negative target.z and zero target vector)
  const Vec3f err_neg_tz = ahrs_angle_error_f(Vec3f{0.0f, 0.0f, 1.0f}, Vec3f{0.0f, 0.0f, -1.0f});
  CHECK(std::fabs(err_neg_tz.x) == doctest::Approx(1.0f));

  const Vec3Q14 err14_neg_tz =
      ahrs_angle_error_q14(Vec3Q14{0, 0, 16384}, Vec3Q14{0, 0, -16384});
  CHECK(err14_neg_tz.x == 16384);

  const Vec3Q14 err14_tiny = ahrs_angle_error_q14(Vec3Q14{16384, 0, 0}, Vec3Q14{-1, 0, 0});
  CHECK(err14_tiny.y == -16384);

  const Vec3Q14 err14_zero_t = ahrs_angle_error_q14(Vec3Q14{16384, 0, 0}, Vec3Q14{0, 0, 0});
  CHECK(err14_zero_t.x == 0);

  // Sub-threshold antipodal vector where dot < 0 yet rx=ry=rz=0 triggers rnorm == 0 fallback
  const Vec3Q14 err14_deg = ahrs_angle_error_q14(Vec3Q14{0, 16384, 0}, Vec3Q14{0, -16384, 0});
  CHECK(err14_deg.x == 16384);

  // Degenerate sub-unit antipodal vectors triggering rnorm == 0 fallback in float
  const Vec3f err_deg_f = ahrs_angle_error_f(Vec3f{0.0f, 1.0f, 0.0f}, Vec3f{0.0f, -1.0f, 0.0f});
  CHECK(err_deg_f.x == doctest::Approx(1.0f));

  // Float NaN / Inf / dt==0 / zero-norm quaternion / huge dt / overflow clamp
  AhrsStateFloat af{};
  ahrs_float_init(af);
  const float qnan = make_bits(0x7FC00001u);
  const float pinf = make_bits(0x7F800000u);
  const float ok3[3] = {0.0f, 0.0f, 1.0f};
  const float zero3[3] = {0.0f, 0.0f, 0.0f};

  CHECK_FALSE(ahrs_float_update(af, zero3, ok3, 0.0f, 0u));

  const float bad_g[3] = {qnan, 0.0f, 0.0f};
  const float bad_a[3] = {0.0f, pinf, 1.0f};
  CHECK_FALSE(ahrs_float_update(af, bad_g, ok3, 0.0f, 2000u));
  CHECK_FALSE(ahrs_float_update(af, zero3, bad_a, 0.0f, 2000u));
  CHECK_FALSE(ahrs_float_update(af, zero3, ok3, qnan, 2000u));

  // Zero-norm quaternion self-heals to identity, huge gyro/accel/dt clamp cleanly
  af.q = Quatf{0.0f, 0.0f, 0.0f, 0.0f};
  const float huge_g[3] = {500.0f, -500.0f, 500.0f};
  const float huge_a[3] = {50.0f, -50.0f, 50.0f};
  CHECK(ahrs_float_update(af, huge_g, huge_a, 0.0f, 100000u));
  CHECK(is_finite_bits(af.q.w));

  // Q14 dt==0, zero-norm quaternion, INT32_MAX/MIN overflow, huge dt
  AhrsStateQ14 aq{};
  ahrs_q14_init(aq);
  const int32_t g0[3] = {0, 0, 0};
  const int32_t a1g[3] = {0, 0, 1000};
  CHECK_FALSE(ahrs_q14_update(aq, g0, a1g, 0u, 0u));

  aq.q_q24[0] = 0;
  aq.q_q24[1] = 0;
  aq.q_q24[2] = 0;
  aq.q_q24[3] = 0;
  const int32_t huge_g14[3] = {INT_MAX, INT_MIN, INT_MAX};
  const int32_t huge_a14[3] = {INT_MAX, INT_MIN, INT_MAX};
  CHECK(ahrs_q14_update(aq, huge_g14, huge_a14, 0u, 100000u));
  const uint32_t q14_norm = isqrt_u64(static_cast<uint64_t>(aq.q.w * aq.q.w) +
                                      static_cast<uint64_t>(aq.q.x * aq.q.x) +
                                      static_cast<uint64_t>(aq.q.y * aq.q.y) +
                                      static_cast<uint64_t>(aq.q.z * aq.q.z));
  CHECK(q14_norm >= 16300u);
  CHECK(q14_norm <= 16450u);
}
