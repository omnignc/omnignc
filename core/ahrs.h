// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <etl/type_traits.h>

namespace omnignc::core {

inline constexpr int16_t kQ14One = 16384;
inline constexpr int32_t kQ24One = 16777216;

struct Vec3Q14 {
  int16_t x;
  int16_t y;
  int16_t z;
};

struct QuatQ14 {
  int16_t w;
  int16_t x;
  int16_t y;
  int16_t z;
};

struct AhrsStateQ14 {
  int32_t q_q24[4];
  QuatQ14 q;
  Vec3Q14 earth_up_b;
  int32_t bias_urad_s[3];
  int16_t kp_q10;
  int16_t ki_q10;
  uint8_t fixed_wing_centrifugal;
  uint8_t ki_active;
};

static_assert(etl::is_trivially_default_constructible<AhrsStateQ14>::value,
              "AhrsStateQ14 must be trivially default constructible");

// Constant-shift non-restoring integer sqrt (exact floor(sqrt(x)), 0 variable shifts).
[[nodiscard]] constexpr uint32_t isqrt_u64(uint64_t x) {
  uint64_t rem = 0ull;
  uint64_t root = 0ull;
  for (uint8_t i = 0u; i < 32u; ++i) {
    root <<= 1u;
    rem = (rem << 2u) | (x >> 62u);
    x <<= 2u;
    const uint64_t cand = (root << 1u) | 1ull;
    if (rem >= cand) {
      rem -= cand;
      root |= 1ull;
    }
  }
  return static_cast<uint32_t>(root);
}

void ahrs_q14_init(AhrsStateQ14& st,
                   int16_t kp_q10 = 2048,
                   int16_t ki_q10 = 51,
                   uint8_t fw_centrifugal = 1u);

void ahrs_q14_set_quat(AhrsStateQ14& st, const QuatQ14& q);

[[nodiscard]] Vec3Q14 quat_to_earth_up_q14(const QuatQ14& q);

[[nodiscard]] uint16_t ahrs_g_taper_q14(uint32_t accel_norm_mg, uint8_t& out_ki_active);

[[nodiscard]] bool ahrs_q14_update(AhrsStateQ14& st,
                                   const int32_t gyro_mrad_s[3],
                                   const int32_t accel_mg[3],
                                   uint16_t v_est_cms,
                                   uint32_t dt_us);

[[nodiscard]] Vec3Q14 ahrs_angle_error_q14(const Vec3Q14& current_u_b, const Vec3Q14& target_t_b);

#if !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

struct Vec3f {
  float x;
  float y;
  float z;
};

struct Quatf {
  float w;
  float x;
  float y;
  float z;
};

struct AhrsStateFloat {
  Quatf q;
  Vec3f earth_up_b;
  float bias_rad_s[3];
  float kp;
  float ki;
  uint8_t fixed_wing_centrifugal;
  uint8_t ki_active;
};

static_assert(etl::is_trivially_default_constructible<AhrsStateFloat>::value,
              "AhrsStateFloat must be trivially default constructible");

[[nodiscard]] float sqrt_pos_f(float x);

void ahrs_float_init(AhrsStateFloat& st,
                     float kp = 2.0f,
                     float ki = 0.05f,
                     uint8_t fw_centrifugal = 1u);

[[nodiscard]] Vec3f quat_to_earth_up_f(const Quatf& q);

[[nodiscard]] float ahrs_g_taper_f(float accel_norm_g, uint8_t& out_ki_active);

[[nodiscard]] bool ahrs_float_update(AhrsStateFloat& st,
                                     const float gyro_rad_s[3],
                                     const float accel_g[3],
                                     float v_est_mps,
                                     uint32_t dt_us);

[[nodiscard]] Vec3f ahrs_angle_error_f(const Vec3f& current_u_b, const Vec3f& target_t_b);

#endif  // !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

}  // namespace omnignc::core
