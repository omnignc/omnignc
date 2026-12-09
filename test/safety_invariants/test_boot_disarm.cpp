// SPDX-License-Identifier: MIT
#include <doctest/doctest.h>

#include <limits.h>
#include <stdint.h>

#include <etl/array.h>
#include <etl/span.h>

#include "core/codec.h"
#include "core/state.h"
#include "core/time.h"
#include "core/tracer.h"

using namespace omnignc::core;

TEST_CASE("safety: boot state is disarmed and motors remain zero under throttle") {
  FlightState st{};
  core_state_init(st);
  CHECK(st.armed == 0u);

  st.rc_thr = NormThrust{1000};
  st.rc_roll = NormAxis{500};
  st.rc_pitch = NormAxis{500};
  st.rc_yaw = NormAxis{1000};

  ImuSample imu{};
  imu.gyro_q15[0] = 10000;
  imu.gyro_q15[1] = -10000;
  imu.gyro_q15[2] = 10000;
  imu.accel_g[0] = 0.0f;
  imu.accel_g[1] = 0.0f;
  imu.accel_g[2] = 1.0f;

  ActuatorFrame out{};
  CHECK(core_fast_step(st, imu, 2000u, out));
  CHECK(out.ch[0] == 0);
  CHECK(out.ch[1] == 0);
  CHECK(st.out[0] == 0);
  CHECK(st.out[1] == 0);
}

TEST_CASE("safety: UINT32_MAX rollover does not underflow or wrap incorrectly") {
  const uint32_t t0 = UINT32_MAX - 9u;
  const uint32_t t1 = 5u;
  CHECK(elapsed_us(t1, t0) == 15u);
}

TEST_CASE("safety: NaN and Inf accel samples are rejected and zero all actuators") {
  FlightState st{};
  core_state_init(st);
  st.armed = 1u;
  st.rc_thr = NormThrust{900};

  float qnan = 0.0f;
  float pos_inf = 0.0f;
  float neg_inf = 0.0f;
  const uint32_t qnan_bits = 0x7FC00000u;
  const uint32_t pinf_bits = 0x7F800000u;
  const uint32_t ninf_bits = 0xFF800000u;
  __builtin_memcpy(&qnan, &qnan_bits, 4);
  __builtin_memcpy(&pos_inf, &pinf_bits, 4);
  __builtin_memcpy(&neg_inf, &ninf_bits, 4);

  ActuatorFrame out{};
  for (size_t axis = 0; axis < 3u; ++axis) {
    ImuSample bad{};
    bad.accel_g[0] = 0.0f;
    bad.accel_g[1] = 0.0f;
    bad.accel_g[2] = 1.0f;
    bad.accel_g[axis] = (axis == 0u) ? qnan : ((axis == 1u) ? pos_inf : neg_inf);

    CHECK_FALSE(core_fast_step(st, bad, 2000u, out));
    for (size_t ch = 0; ch < 5u; ++ch) {
      CHECK(out.ch[ch] == 0);
      CHECK(st.out[ch] == 0);
    }
  }
}

TEST_CASE("safety: MSP parser and builder bounds checks") {
  const uint8_t empty[1] = {0u};
  CHECK(parse_msp_v1(etl::span<const uint8_t>(empty, 0u)).error() == MspError::InvalidLength);

  const uint8_t max_len_trunc[6] = {'$', 'M', '<', 255u, 100u, 0u};
  CHECK(parse_msp_v1(etl::span<const uint8_t>(max_len_trunc, 6u)).error() ==
        MspError::TruncatedFrame);

  etl::array<uint8_t, 12> tx12{};
  CHECK(build_msp_ident(etl::span<uint8_t>(tx12.data(), tx12.size())) == 0u);
}
