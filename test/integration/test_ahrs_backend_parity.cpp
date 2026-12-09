// SPDX-License-Identifier: MIT
#include <doctest/doctest.h>

#include <cmath>
#include <stdint.h>

#include "core/ahrs.h"

using namespace omnignc::core;

namespace {

constexpr float kPi = 3.14159265358979f;

float earth_up_diff_deg(const Vec3f& uf, const Vec3Q14& u14) {
  const float x14 = static_cast<float>(u14.x) / 16384.0f;
  const float y14 = static_cast<float>(u14.y) / 16384.0f;
  const float z14 = static_cast<float>(u14.z) / 16384.0f;
  const float n14 = std::sqrt(x14 * x14 + y14 * y14 + z14 * z14);
  const float nf = std::sqrt(uf.x * uf.x + uf.y * uf.y + uf.z * uf.z);
  float dot = (uf.x * x14 + uf.y * y14 + uf.z * z14) / (nf * n14);
  if (dot > 1.0f) {
    dot = 1.0f;
  }
  if (dot < -1.0f) {
    dot = -1.0f;
  }
  return std::acos(dot) * (180.0f / kPi);
}

}  // namespace

TEST_CASE("integration: T1-AHRS-03 Q14 integer vs Float Mahony parity <= 2.0 deg RMS") {
  AhrsStateFloat af{};
  ahrs_float_init(af, 2.0f, 0.05f, 1u);

  AhrsStateQ14 aq{};
  ahrs_q14_init(aq, 2048, 51, 1u);

  constexpr uint32_t kDtUs = 2000u;  // 500 Hz
  constexpr int kTotalSteps = 4000;  // 8.0 s dynamic maneuver sequence

  double sq_err_sum = 0.0;

  for (int k = 0; k < kTotalSteps; ++k) {
    const float t = static_cast<float>(k) * 0.002f;
    float gyro_f[3] = {0.0f, 0.0f, 0.0f};
    float accel_f[3] = {0.0f, 0.0f, 1.0f};
    float v_mps = 14.0f;

    if (k < 500) {
      // Phase A: static level settle
    } else if (k < 1500) {
      // Phase B: roll/pitch step-tilt and hold
      const float roll_rate = (k < 750) ? 0.8f : 0.0f;
      const float pitch_rate = (k < 750) ? -0.3f : 0.0f;
      gyro_f[0] = roll_rate;
      gyro_f[1] = pitch_rate;
      accel_f[0] = std::sin(0.075f);
      accel_f[1] = std::sin(0.20f);
      accel_f[2] = std::sqrt(1.0f - accel_f[0] * accel_f[0] - accel_f[1] * accel_f[1]);
    } else {
      // Phase C: dynamic sinusoidal S-turns with centrifugal load
      gyro_f[0] = 0.9f * std::sin(2.5f * t);
      gyro_f[1] = 0.45f * std::cos(1.8f * t);
      gyro_f[2] = -0.35f * std::sin(1.2f * t);
      // True gravity from af + centrifugal accel so both see realistic flight IMU data
      accel_f[0] = af.earth_up_b.x;
      accel_f[1] = af.earth_up_b.y + (gyro_f[2] * v_mps) / 9.80665f;
      accel_f[2] = af.earth_up_b.z + (-gyro_f[1] * v_mps) / 9.80665f;
    }

    const int32_t gyro_mrad[3] = {
        static_cast<int32_t>(std::lround(gyro_f[0] * 1000.0f)),
        static_cast<int32_t>(std::lround(gyro_f[1] * 1000.0f)),
        static_cast<int32_t>(std::lround(gyro_f[2] * 1000.0f)),
    };
    const int32_t accel_mg[3] = {
        static_cast<int32_t>(std::lround(accel_f[0] * 1000.0f)),
        static_cast<int32_t>(std::lround(accel_f[1] * 1000.0f)),
        static_cast<int32_t>(std::lround(accel_f[2] * 1000.0f)),
    };
    const uint16_t v_cms = static_cast<uint16_t>(std::lround(v_mps * 100.0f));

    REQUIRE(ahrs_float_update(af, gyro_f, accel_f, v_mps, kDtUs));
    REQUIRE(ahrs_q14_update(aq, gyro_mrad, accel_mg, v_cms, kDtUs));

    const float err_deg = earth_up_diff_deg(af.earth_up_b, aq.earth_up_b);
    sq_err_sum += static_cast<double>(err_deg) * static_cast<double>(err_deg);
  }

  const double rms_deg = std::sqrt(sq_err_sum / static_cast<double>(kTotalSteps));
  CHECK(rms_deg <= 2.0);

  // Matching axis signs at end of maneuver
  if (std::fabs(af.earth_up_b.x) > 0.05f) {
    CHECK((af.earth_up_b.x > 0.0f) == (aq.earth_up_b.x > 0));
  }
  if (std::fabs(af.earth_up_b.y) > 0.05f) {
    CHECK((af.earth_up_b.y > 0.0f) == (aq.earth_up_b.y > 0));
  }
  CHECK((af.earth_up_b.z > 0.0f) == (aq.earth_up_b.z > 0));
}
