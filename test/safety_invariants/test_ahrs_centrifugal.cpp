// SPDX-License-Identifier: MIT
#include <doctest/doctest.h>

#include <cmath>
#include <stdint.h>

#include "core/ahrs.h"

using namespace omnignc::core;

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kG0 = 9.80665f;

float angle_between_deg(const Vec3f& a, const Vec3f& b) {
  float dot = a.x * b.x + a.y * b.y + a.z * b.z;
  if (dot > 1.0f) {
    dot = 1.0f;
  }
  if (dot < -1.0f) {
    dot = -1.0f;
  }
  return std::acos(dot) * (180.0f / kPi);
}

}  // namespace

TEST_CASE("safety: T1-AHRS-02 fixed-wing centrifugal subtraction bounds 30s turn drift < 3 deg") {
  const float bank_angles_deg[2] = {25.0f, 40.0f};
  constexpr float kAirspeedMps = 15.0f;
  constexpr uint16_t kAirspeedCms = 1500u;
  constexpr uint32_t kDtUs = 2000u;  // 500 Hz
  constexpr int kSteps30s = 15000;   // 30.0 seconds

  for (size_t idx = 0u; idx < 2u; ++idx) {
    const float phi = bank_angles_deg[idx] * (kPi / 180.0f);
    const float sin_phi = std::sin(phi);
    const float cos_phi = std::cos(phi);
    const float tan_phi = std::tan(phi);

    // True Earth-Up in right-banked FLU frame: [0, +sin(phi), cos(phi)]
    const Vec3f true_u{0.0f, sin_phi, cos_phi};
    const Quatf q_bank{std::cos(phi * 0.5f), std::sin(phi * 0.5f), 0.0f, 0.0f};

    // Coordinated horizontal turn rate about Earth-Up: omega_b = -Omega * u_b
    const float omega_turn = (kG0 * tan_phi) / kAirspeedMps;
    const float gyro_f[3] = {0.0f, -omega_turn * sin_phi, -omega_turn * cos_phi};
    const int32_t gyro_mrad[3] = {
        0,
        static_cast<int32_t>(std::lround(gyro_f[1] * 1000.0f)),
        static_cast<int32_t>(std::lround(gyro_f[2] * 1000.0f)),
    };

    // Coordinated turn proper acceleration measured by accelerometer: [0, 0, 1/cos(phi)] g
    // (1.103g at 25 deg bank, 1.305g at 40 deg bank)
    const float load_g = 1.0f / cos_phi;
    const float accel_f[3] = {0.0f, 0.0f, load_g};
    const int32_t accel_mg[3] = {0, 0, static_cast<int32_t>(std::lround(load_g * 1000.0f))};

    AhrsStateFloat af{};
    ahrs_float_init(af, 2.0f, 0.05f, 1u);
    af.q = q_bank;
    af.earth_up_b = quat_to_earth_up_f(af.q);

    AhrsStateQ14 aq{};
    ahrs_q14_init(aq, 2048, 51, 1u);
    ahrs_q14_set_quat(aq,
                      QuatQ14{
                          static_cast<int16_t>(std::lround(q_bank.w * 16384.0f)),
                          static_cast<int16_t>(std::lround(q_bank.x * 16384.0f)),
                          0,
                          0,
                      });

    for (int step = 0; step < kSteps30s; ++step) {
      REQUIRE(ahrs_float_update(af, gyro_f, accel_f, kAirspeedMps, kDtUs));
      REQUIRE(ahrs_q14_update(aq, gyro_mrad, accel_mg, kAirspeedCms, kDtUs));
    }

    const float drift_float_deg = angle_between_deg(af.earth_up_b, true_u);
    const Vec3f u_q14_f{
        static_cast<float>(aq.earth_up_b.x) / 16384.0f,
        static_cast<float>(aq.earth_up_b.y) / 16384.0f,
        static_cast<float>(aq.earth_up_b.z) / 16384.0f,
    };
    const float drift_q14_deg = angle_between_deg(u_q14_f, true_u);

    CHECK(drift_float_deg < 3.0f);
    CHECK(drift_q14_deg < 3.0f);
  }
}

TEST_CASE("safety: T1-AHRS-02 smooth G-taper and Ki freeze outside [0.85g, 1.15g] + 4g throw") {
  uint8_t ki_on = 0u;
  CHECK(ahrs_g_taper_f(1.00f, ki_on) == doctest::Approx(1.0f));
  CHECK(ki_on == 1u);
  CHECK(ahrs_g_taper_f(0.86f, ki_on) > 0.5f);
  CHECK(ki_on == 1u);
  CHECK(ahrs_g_taper_f(1.14f, ki_on) > 0.5f);
  CHECK(ki_on == 1u);

  // Outside [0.85g, 1.15g]: smooth taper > 0 in [0.70, 0.85) / (1.15, 1.30), but Ki MUST freeze!
  const float w_outer = ahrs_g_taper_f(1.22f, ki_on);
  CHECK(w_outer > 0.0f);
  CHECK(w_outer < 0.5f);
  CHECK(ki_on == 0u);

  CHECK(ahrs_g_taper_f(0.78f, ki_on) > 0.0f);
  CHECK(ki_on == 0u);

  // At 4.0g hand-throw or 0.5g unload: weight == 0 and Ki == 0
  CHECK(ahrs_g_taper_f(4.0f, ki_on) == 0.0f);
  CHECK(ki_on == 0u);
  CHECK(ahrs_g_taper_f(0.5f, ki_on) == 0.0f);
  CHECK(ki_on == 0u);

  uint8_t ki14 = 0u;
  CHECK(ahrs_g_taper_q14(1000u, ki14) == 16384u);
  CHECK(ki14 == 1u);
  CHECK(ahrs_g_taper_q14(1220u, ki14) > 0u);
  CHECK(ki14 == 0u);
  CHECK(ahrs_g_taper_q14(780u, ki14) > 0u);
  CHECK(ki14 == 0u);
  CHECK(ahrs_g_taper_q14(4000u, ki14) == 0u);
  CHECK(ki14 == 0u);

  // Verify Ki bias updates at 1.0g, then remains strictly bit-identical outside [0.85g, 1.15g]
  AhrsStateFloat af{};
  ahrs_float_init(af, 2.0f, 0.5f, 1u);
  const float zero_g[3] = {0.0f, 0.0f, 0.0f};
  const float tilted_1g[3] = {0.0f, 0.25f, 0.968f};  // norm ~= 1.00g -> Ki active
  for (int i = 0; i < 50; ++i) {
    REQUIRE(ahrs_float_update(af, zero_g, tilted_1g, 0.0f, 2000u));
  }
  CHECK(af.ki_active == 1u);
  const float bias_before_f = af.bias_rad_s[0];
  CHECK(std::fabs(bias_before_f) > 0.0f);

  // 1.22g (in outer taper skirt) and 4.0g hand-throw surge must BOTH leave bias untouched!
  const float tilted_122g[3] = {0.0f, 0.30f, 1.182f};
  REQUIRE(ahrs_float_update(af, zero_g, tilted_122g, 15.0f, 2000u));
  CHECK(af.ki_active == 0u);
  CHECK(af.bias_rad_s[0] == bias_before_f);

  const float throw_4g[3] = {3.8f, 0.5f, 1.15f};
  for (int i = 0; i < 100; ++i) {
    REQUIRE(ahrs_float_update(af, zero_g, throw_4g, 12.0f, 2000u));
    CHECK(af.ki_active == 0u);
  }
  CHECK(af.bias_rad_s[0] == bias_before_f);

  // Same Ki freeze verification on Q14 integer backend (including bias saturation path)
  AhrsStateQ14 aq{};
  ahrs_q14_init(aq, 2048, 8192, 1u);
  const int32_t zero_g14[3] = {0, 0, 0};
  const int32_t tilted_1g14[3] = {0, 250, 968};
  for (int i = 0; i < 200; ++i) {
    REQUIRE(ahrs_q14_update(aq, zero_g14, tilted_1g14, 0u, 20000u));
  }
  CHECK(aq.ki_active == 1u);
  const int32_t bias_before_14 = aq.bias_urad_s[0];
  CHECK(bias_before_14 != 0);

  const int32_t tilted_122g14[3] = {0, 300, 1182};
  REQUIRE(ahrs_q14_update(aq, zero_g14, tilted_122g14, 1500u, 2000u));
  CHECK(aq.ki_active == 0u);
  CHECK(aq.bias_urad_s[0] == bias_before_14);

  const int32_t throw_4g14[3] = {3800, 500, 1150};
  for (int i = 0; i < 100; ++i) {
    REQUIRE(ahrs_q14_update(aq, zero_g14, throw_4g14, 1200u, 2000u));
    CHECK(aq.ki_active == 0u);
  }
  CHECK(aq.bias_urad_s[0] == bias_before_14);
}
