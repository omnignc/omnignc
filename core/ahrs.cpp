// SPDX-License-Identifier: MIT
#include "core/ahrs.h"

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

[[nodiscard]] constexpr uint32_t abs_i32_to_u32(int32_t v) {
  return (v >= 0) ? static_cast<uint32_t>(v) : static_cast<uint32_t>(-static_cast<int64_t>(v));
}

[[nodiscard]] constexpr int32_t s64_div_u32_nonzero(int64_t num, uint32_t den) {
  if (num >= 0) {
    return static_cast<int32_t>(u64_div_nonzero(static_cast<uint64_t>(num), den));
  }
  const uint64_t mag = static_cast<uint64_t>(-num);
  return -static_cast<int32_t>(u64_div_nonzero(mag, den));
}

void sync_q14_from_q24(AhrsStateQ14& st) {
  st.q.w = static_cast<int16_t>(clamp_i32((st.q_q24[0] + 512) >> 10, -kQ14One, kQ14One));
  st.q.x = static_cast<int16_t>(clamp_i32((st.q_q24[1] + 512) >> 10, -kQ14One, kQ14One));
  st.q.y = static_cast<int16_t>(clamp_i32((st.q_q24[2] + 512) >> 10, -kQ14One, kQ14One));
  st.q.z = static_cast<int16_t>(clamp_i32((st.q_q24[3] + 512) >> 10, -kQ14One, kQ14One));
  st.earth_up_b = quat_to_earth_up_q14(st.q);
}

void normalize_q24(int32_t q24[4]) {
  uint64_t sum_sq = 0ull;
  for (size_t i = 0u; i < 4u; ++i) {
    const int64_t c = q24[i];
    sum_sq += static_cast<uint64_t>(c * c);
  }
  const uint32_t norm = isqrt_u64(sum_sq);
  if (norm == 0u) {
    q24[0] = kQ24One;
    q24[1] = 0;
    q24[2] = 0;
    q24[3] = 0;
    return;
  }
  for (size_t i = 0u; i < 4u; ++i) {
    q24[i] = clamp_i32(s64_div_u32_nonzero(static_cast<int64_t>(q24[i]) * kQ24One, norm),
                       -kQ24One,
                       kQ24One);
  }
}

}  // namespace

void ahrs_q14_init(AhrsStateQ14& st, int16_t kp_q10, int16_t ki_q10, uint8_t fw_centrifugal) {
  st.q_q24[0] = kQ24One;
  st.q_q24[1] = 0;
  st.q_q24[2] = 0;
  st.q_q24[3] = 0;
  st.q = QuatQ14{kQ14One, 0, 0, 0};
  st.earth_up_b = Vec3Q14{0, 0, kQ14One};
  for (size_t i = 0u; i < 3u; ++i) {
    st.bias_urad_s[i] = 0;
  }
  st.kp_q10 = kp_q10;
  st.ki_q10 = ki_q10;
  st.fixed_wing_centrifugal = fw_centrifugal;
  st.ki_active = 0u;
}

void ahrs_q14_set_quat(AhrsStateQ14& st, const QuatQ14& q) {
  st.q_q24[0] = static_cast<int32_t>(q.w) * 1024;
  st.q_q24[1] = static_cast<int32_t>(q.x) * 1024;
  st.q_q24[2] = static_cast<int32_t>(q.y) * 1024;
  st.q_q24[3] = static_cast<int32_t>(q.z) * 1024;
  normalize_q24(st.q_q24);
  sync_q14_from_q24(st);
}

Vec3Q14 quat_to_earth_up_q14(const QuatQ14& q) {
  const int32_t qw = q.w;
  const int32_t qx = q.x;
  const int32_t qy = q.y;
  const int32_t qz = q.z;

  const int32_t ux = ((qx * qz - qw * qy) * 2) >> 14;
  const int32_t uy = ((qy * qz + qw * qx) * 2) >> 14;
  const int32_t uz = (qw * qw - qx * qx - qy * qy + qz * qz) >> 14;

  return Vec3Q14{
      static_cast<int16_t>(clamp_i32(ux, -kQ14One, kQ14One)),
      static_cast<int16_t>(clamp_i32(uy, -kQ14One, kQ14One)),
      static_cast<int16_t>(clamp_i32(uz, -kQ14One, kQ14One)),
  };
}

uint16_t ahrs_g_taper_q14(uint32_t accel_norm_mg, uint8_t& out_ki_active) {
  const uint32_t dev_mg =
      (accel_norm_mg >= 1000u) ? (accel_norm_mg - 1000u) : (1000u - accel_norm_mg);
  out_ki_active = (dev_mg <= 150u) ? 1u : 0u;
  if (dev_mg >= 300u) {
    return 0u;
  }
  return static_cast<uint16_t>(u32_div_nonzero((300u - dev_mg) * 16384u, 300u));
}

bool ahrs_q14_update(AhrsStateQ14& st,
                     const int32_t gyro_mrad_s[3],
                     const int32_t accel_mg[3],
                     uint16_t v_est_cms,
                     uint32_t dt_us) {
  if (dt_us == 0u) {
    st.ki_active = 0u;
    return false;
  }
  const uint32_t clamped_dt_us = (dt_us > 50000u) ? 50000u : dt_us;

  // Bound raw inputs against overflow/saturation faults.
  const int32_t gx = clamp_i32(gyro_mrad_s[0], -35000, 35000);
  const int32_t gy = clamp_i32(gyro_mrad_s[1], -35000, 35000);
  const int32_t gz = clamp_i32(gyro_mrad_s[2], -35000, 35000);

  int32_t ax = clamp_i32(accel_mg[0], -16000, 16000);
  int32_t ay = clamp_i32(accel_mg[1], -16000, 16000);
  int32_t az = clamp_i32(accel_mg[2], -16000, 16000);

  // Subtract fixed-wing centrifugal acceleration: (omega_b x [V_est, 0, 0]) / g0
  if ((st.fixed_wing_centrifugal != 0u) && (v_est_cms > 0u)) {
    const int32_t cent_y_mg =
        static_cast<int32_t>((static_cast<int64_t>(gz) * v_est_cms * 1069ll) >> 20);
    const int32_t cent_z_mg =
        static_cast<int32_t>((static_cast<int64_t>(-gy) * v_est_cms * 1069ll) >> 20);
    ay -= cent_y_mg;
    az -= cent_z_mg;
  }

  normalize_q24(st.q_q24);
  sync_q14_from_q24(st);

  const uint64_t acc_sq = static_cast<uint64_t>(static_cast<int64_t>(ax) * ax) +
                          static_cast<uint64_t>(static_cast<int64_t>(ay) * ay) +
                          static_cast<uint64_t>(static_cast<int64_t>(az) * az);
  const uint32_t acc_norm_mg = isqrt_u64(acc_sq);

  int32_t corr_mrad_s[3] = {0, 0, 0};
  if (acc_norm_mg > 0u) {
    const uint16_t w_q14 = ahrs_g_taper_q14(acc_norm_mg, st.ki_active);
    if (w_q14 > 0u) {
      const int32_t ax_q14 = s64_div_u32_nonzero(static_cast<int64_t>(ax) * kQ14One, acc_norm_mg);
      const int32_t ay_q14 = s64_div_u32_nonzero(static_cast<int64_t>(ay) * kQ14One, acc_norm_mg);
      const int32_t az_q14 = s64_div_u32_nonzero(static_cast<int64_t>(az) * kQ14One, acc_norm_mg);

      const int32_t ux = st.earth_up_b.x;
      const int32_t uy = st.earth_up_b.y;
      const int32_t uz = st.earth_up_b.z;

      // Mahony error e = a_hat x u_b in Q14
      const int32_t ex_q14 = (ay_q14 * uz - az_q14 * uy) >> 14;
      const int32_t ey_q14 = (az_q14 * ux - ax_q14 * uz) >> 14;
      const int32_t ez_q14 = (ax_q14 * uy - ay_q14 * ux) >> 14;

      const int32_t ew_q14[3] = {
          static_cast<int32_t>((static_cast<int64_t>(ex_q14) * w_q14) >> 14),
          static_cast<int32_t>((static_cast<int64_t>(ey_q14) * w_q14) >> 14),
          static_cast<int32_t>((static_cast<int64_t>(ez_q14) * w_q14) >> 14),
      };

      if (st.ki_active != 0u) {
        for (size_t i = 0u; i < 3u; ++i) {
          // Exact: 1e6 [urad/rad] * (ki_q10 / 2^10) * (ew_q14 / 2^14) * (dt_us / 1e6) == >> 24
          const int64_t dbias_urad =
              (static_cast<int64_t>(st.ki_q10) * ew_q14[i] * clamped_dt_us) >> 24;
          st.bias_urad_s[i] =
              clamp_i32(st.bias_urad_s[i] + static_cast<int32_t>(dbias_urad), -350000, 350000);
        }
      }

      for (size_t i = 0u; i < 3u; ++i) {
        corr_mrad_s[i] =
            static_cast<int32_t>((static_cast<int64_t>(st.kp_q10) * ew_q14[i] * 1000ll) >> 24);
      }
    }
  } else {
    st.ki_active = 0u;
  }

  const int32_t wx = gx + (st.bias_urad_s[0] >> 10) + corr_mrad_s[0];
  const int32_t wy = gy + (st.bias_urad_s[1] >> 10) + corr_mrad_s[1];
  const int32_t wz = gz + (st.bias_urad_s[2] >> 10) + corr_mrad_s[2];

  // Half-angle increments in Q24: 0.5 * (w_mrad_s / 1e3) * (dt_us / 1e6) * 2^24 ~= * 8796 >> 20
  const int64_t hdx = (static_cast<int64_t>(wx) * clamped_dt_us * 8796ll) >> 20;
  const int64_t hdy = (static_cast<int64_t>(wy) * clamped_dt_us * 8796ll) >> 20;
  const int64_t hdz = (static_cast<int64_t>(wz) * clamped_dt_us * 8796ll) >> 20;

  const int64_t qw = st.q_q24[0];
  const int64_t qx = st.q_q24[1];
  const int64_t qy = st.q_q24[2];
  const int64_t qz = st.q_q24[3];

  st.q_q24[0] = clamp_i32(static_cast<int32_t>(qw + ((-qx * hdx - qy * hdy - qz * hdz) >> 24)),
                          -33000000,
                          33000000);
  st.q_q24[1] = clamp_i32(static_cast<int32_t>(qx + ((qw * hdx + qy * hdz - qz * hdy) >> 24)),
                          -33000000,
                          33000000);
  st.q_q24[2] = clamp_i32(static_cast<int32_t>(qy + ((qw * hdy - qx * hdz + qz * hdx) >> 24)),
                          -33000000,
                          33000000);
  st.q_q24[3] = clamp_i32(static_cast<int32_t>(qz + ((qw * hdz + qx * hdy - qy * hdx) >> 24)),
                          -33000000,
                          33000000);

  normalize_q24(st.q_q24);
  sync_q14_from_q24(st);
  return true;
}

Vec3Q14 ahrs_angle_error_q14(const Vec3Q14& current_u_b, const Vec3Q14& target_t_b) {
  const int32_t ux = current_u_b.x;
  const int32_t uy = current_u_b.y;
  const int32_t uz = current_u_b.z;
  const int32_t tx = target_t_b.x;
  const int32_t ty = target_t_b.y;
  const int32_t tz = target_t_b.z;

  // Cross-product control error: e = t_b x u_b (zero Euler subtraction)
  int32_t ex = (ty * uz - tz * uy) >> 14;
  int32_t ey = (tz * ux - tx * uz) >> 14;
  int32_t ez = (tx * uy - ty * ux) >> 14;

  const int32_t dot = (tx * ux + ty * uy + tz * uz) >> 14;
  if (dot < 0) {
    const uint64_t esq = static_cast<uint64_t>(ex * ex) + static_cast<uint64_t>(ey * ey) +
                         static_cast<uint64_t>(ez * ez);
    const uint32_t enorm = isqrt_u64(esq);
    if (enorm > 64u) {
      ex = s64_div_u32_nonzero(static_cast<int64_t>(ex) * kQ14One, enorm);
      ey = s64_div_u32_nonzero(static_cast<int64_t>(ey) * kQ14One, enorm);
      ez = s64_div_u32_nonzero(static_cast<int64_t>(ez) * kQ14One, enorm);
    } else {
      // Exact 180-deg antipodal inversion: pick deterministic orthogonal axis to target_t_b.
      int32_t rx = 0;
      int32_t ry = 0;
      int32_t rz = 0;
      if (abs_i32_to_u32(tz) >= abs_i32_to_u32(tx)) {
        rx = (tz >= 0) ? tz : -tz;
        rz = (tz >= 0) ? -tx : tx;
      } else {
        rx = -ty;
        ry = tx;
      }
      const uint32_t rnorm = isqrt_u64(static_cast<uint64_t>(rx * rx) +
                                       static_cast<uint64_t>(ry * ry) +
                                       static_cast<uint64_t>(rz * rz));
      if (rnorm > 0u) {
        ex = s64_div_u32_nonzero(static_cast<int64_t>(rx) * kQ14One, rnorm);
        ey = s64_div_u32_nonzero(static_cast<int64_t>(ry) * kQ14One, rnorm);
        ez = s64_div_u32_nonzero(static_cast<int64_t>(rz) * kQ14One, rnorm);
      } else {
        ex = kQ14One;
      }
    }
  }

  return Vec3Q14{
      static_cast<int16_t>(clamp_i32(ex, -kQ14One, kQ14One)),
      static_cast<int16_t>(clamp_i32(ey, -kQ14One, kQ14One)),
      static_cast<int16_t>(clamp_i32(ez, -kQ14One, kQ14One)),
  };
}

#if !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

namespace {

[[nodiscard]] float clamp_f(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

[[nodiscard]] float abs_f(float v) { return (v >= 0.0f) ? v : -v; }

void normalize_quat_f(Quatf& q) {
  const float sum_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  const float norm = sqrt_pos_f(sum_sq);
  if (norm <= 1e-6f) {
    q = Quatf{1.0f, 0.0f, 0.0f, 0.0f};
    return;
  }
  const float inv = 1.0f / norm;
  q.w *= inv;
  q.x *= inv;
  q.y *= inv;
  q.z *= inv;
}

}  // namespace

float sqrt_pos_f(float x) {
  if (x <= 0.0f) {
    return 0.0f;
  }
  uint32_t bits = 0u;
  __builtin_memcpy(&bits, &x, sizeof(bits));
  bits = 0x1FBD1DF5u + (bits >> 1u);
  float y = 0.0f;
  __builtin_memcpy(&y, &bits, sizeof(y));
  y = 0.5f * (y + (x / y));
  y = 0.5f * (y + (x / y));
  y = 0.5f * (y + (x / y));
  y = 0.5f * (y + (x / y));
  return y;
}

void ahrs_float_init(AhrsStateFloat& st, float kp, float ki, uint8_t fw_centrifugal) {
  st.q = Quatf{1.0f, 0.0f, 0.0f, 0.0f};
  st.earth_up_b = Vec3f{0.0f, 0.0f, 1.0f};
  for (size_t i = 0u; i < 3u; ++i) {
    st.bias_rad_s[i] = 0.0f;
  }
  st.kp = kp;
  st.ki = ki;
  st.fixed_wing_centrifugal = fw_centrifugal;
  st.ki_active = 0u;
}

Vec3f quat_to_earth_up_f(const Quatf& q) {
  return Vec3f{
      2.0f * (q.x * q.z - q.w * q.y),
      2.0f * (q.y * q.z + q.w * q.x),
      q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z,
  };
}

float ahrs_g_taper_f(float accel_norm_g, uint8_t& out_ki_active) {
  const float dev = abs_f(accel_norm_g - 1.0f);
  out_ki_active = (dev <= 0.15f) ? 1u : 0u;
  if (dev >= 0.30f) {
    return 0.0f;
  }
  return (0.30f - dev) / 0.30f;
}

bool ahrs_float_update(AhrsStateFloat& st,
                       const float gyro_rad_s[3],
                       const float accel_g[3],
                       float v_est_mps,
                       uint32_t dt_us) {
  if (dt_us == 0u) {
    st.ki_active = 0u;
    return false;
  }
  for (size_t i = 0u; i < 3u; ++i) {
    if (!is_finite_bits(gyro_rad_s[i]) || !is_finite_bits(accel_g[i])) {
      st.ki_active = 0u;
      return false;
    }
  }
  if (!is_finite_bits(v_est_mps)) {
    st.ki_active = 0u;
    return false;
  }

  const uint32_t clamped_dt_us = (dt_us > 50000u) ? 50000u : dt_us;
  const float dt_s = static_cast<float>(clamped_dt_us) * 1e-6f;

  const float gx = clamp_f(gyro_rad_s[0], -35.0f, 35.0f);
  const float gy = clamp_f(gyro_rad_s[1], -35.0f, 35.0f);
  const float gz = clamp_f(gyro_rad_s[2], -35.0f, 35.0f);

  float ax = clamp_f(accel_g[0], -16.0f, 16.0f);
  float ay = clamp_f(accel_g[1], -16.0f, 16.0f);
  float az = clamp_f(accel_g[2], -16.0f, 16.0f);

  if ((st.fixed_wing_centrifugal != 0u) && (v_est_mps > 0.0f)) {
    constexpr float kInvG0 = 1.0f / 9.80665f;
    ay -= (gz * v_est_mps) * kInvG0;
    az -= (-gy * v_est_mps) * kInvG0;
  }

  normalize_quat_f(st.q);
  st.earth_up_b = quat_to_earth_up_f(st.q);

  const float acc_norm = sqrt_pos_f(ax * ax + ay * ay + az * az);
  float corr_rad_s[3] = {0.0f, 0.0f, 0.0f};

  if (acc_norm > 1e-4f) {
    const float w_g = ahrs_g_taper_f(acc_norm, st.ki_active);
    if (w_g > 0.0f) {
      const float inv_a = 1.0f / acc_norm;
      const float ax_n = ax * inv_a;
      const float ay_n = ay * inv_a;
      const float az_n = az * inv_a;

      const float ex = (ay_n * st.earth_up_b.z - az_n * st.earth_up_b.y) * w_g;
      const float ey = (az_n * st.earth_up_b.x - ax_n * st.earth_up_b.z) * w_g;
      const float ez = (ax_n * st.earth_up_b.y - ay_n * st.earth_up_b.x) * w_g;
      const float ew[3] = {ex, ey, ez};

      if (st.ki_active != 0u) {
        for (size_t i = 0u; i < 3u; ++i) {
          st.bias_rad_s[i] = clamp_f(st.bias_rad_s[i] + st.ki * ew[i] * dt_s, -0.35f, 0.35f);
        }
      }
      for (size_t i = 0u; i < 3u; ++i) {
        corr_rad_s[i] = st.kp * ew[i];
      }
    }
  } else {
    st.ki_active = 0u;
  }

  const float wx = gx + st.bias_rad_s[0] + corr_rad_s[0];
  const float wy = gy + st.bias_rad_s[1] + corr_rad_s[1];
  const float wz = gz + st.bias_rad_s[2] + corr_rad_s[2];

  const float hdx = 0.5f * wx * dt_s;
  const float hdy = 0.5f * wy * dt_s;
  const float hdz = 0.5f * wz * dt_s;

  const float qw = st.q.w;
  const float qx = st.q.x;
  const float qy = st.q.y;
  const float qz = st.q.z;

  st.q.w = qw + (-qx * hdx - qy * hdy - qz * hdz);
  st.q.x = qx + (qw * hdx + qy * hdz - qz * hdy);
  st.q.y = qy + (qw * hdy - qx * hdz + qz * hdx);
  st.q.z = qz + (qw * hdz + qx * hdy - qy * hdx);

  normalize_quat_f(st.q);
  st.earth_up_b = quat_to_earth_up_f(st.q);
  return true;
}

Vec3f ahrs_angle_error_f(const Vec3f& current_u_b, const Vec3f& target_t_b) {
  float ex = target_t_b.y * current_u_b.z - target_t_b.z * current_u_b.y;
  float ey = target_t_b.z * current_u_b.x - target_t_b.x * current_u_b.z;
  float ez = target_t_b.x * current_u_b.y - target_t_b.y * current_u_b.x;

  const float dot =
      target_t_b.x * current_u_b.x + target_t_b.y * current_u_b.y + target_t_b.z * current_u_b.z;
  if (dot < 0.0f) {
    const float enorm = sqrt_pos_f(ex * ex + ey * ey + ez * ez);
    if (enorm > 1e-4f) {
      const float inv = 1.0f / enorm;
      ex *= inv;
      ey *= inv;
      ez *= inv;
    } else {
      float rx = 0.0f;
      float ry = 0.0f;
      float rz = 0.0f;
      if (abs_f(target_t_b.z) >= abs_f(target_t_b.x)) {
        rx = (target_t_b.z >= 0.0f) ? target_t_b.z : -target_t_b.z;
        rz = (target_t_b.z >= 0.0f) ? -target_t_b.x : target_t_b.x;
      } else {
        rx = -target_t_b.y;
        ry = target_t_b.x;
      }
      const float rnorm = sqrt_pos_f(rx * rx + ry * ry + rz * rz);
      if (rnorm > 1e-6f) {
        const float inv = 1.0f / rnorm;
        ex = rx * inv;
        ey = ry * inv;
        ez = rz * inv;
      } else {
        ex = 1.0f;
      }
    }
  }
  return Vec3f{clamp_f(ex, -1.0f, 1.0f), clamp_f(ey, -1.0f, 1.0f), clamp_f(ez, -1.0f, 1.0f)};
}

#endif  // !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

}  // namespace omnignc::core
