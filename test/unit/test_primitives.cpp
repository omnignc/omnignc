// SPDX-License-Identifier: MIT
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include <etl/array.h>
#include <etl/span.h>

#include "core/codec.h"
#include "core/fixed.h"
#include "core/ring.h"
#include "core/state.h"
#include "core/time.h"
#include "core/tracer.h"
#include "core/units.h"
#include "hal/hal.h"

using namespace omnignc::core;

TEST_CASE("units: strong unit arithmetic, comparisons, and clamping") {
  constexpr Micros a{100u};
  constexpr Micros b{250u};
  constexpr Micros c{100u};

  CHECK((a + b).value() == 350u);
  CHECK((b - a).value() == 150u);
  CHECK(a == c);
  CHECK_FALSE(a == b);
  CHECK(a != b);
  CHECK(a < b);
  CHECK_FALSE(b < a);
  CHECK(a <= c);
  CHECK(a <= b);
  CHECK_FALSE(b <= a);
  CHECK(b > a);
  CHECK_FALSE(a > b);
  CHECK(b >= a);
  CHECK(c >= a);
  CHECK_FALSE(a >= b);

  CHECK(CentiDeg{-500}.value() == -500);
  CHECK(clamp_axis(-1500).value() == -1000);
  CHECK(clamp_axis(-1000).value() == -1000);
  CHECK(clamp_axis(0).value() == 0);
  CHECK(clamp_axis(1000).value() == 1000);
  CHECK(clamp_axis(1500).value() == 1000);

  CHECK(clamp_thrust(-50).value() == 0);
  CHECK(clamp_thrust(0).value() == 0);
  CHECK(clamp_thrust(500).value() == 500);
  CHECK(clamp_thrust(1000).value() == 1000);
  CHECK(clamp_thrust(1500).value() == 1000);
}

TEST_CASE("fixed: q10, q14, q15 multiplication") {
  CHECK(q10_mul(1024, 512) == 512);
  CHECK(q10_mul(-1024, 512) == -512);
  CHECK(q14_mul(16384, 8192) == 8192);
  CHECK(q14_mul(-16384, 4096) == -4096);
  CHECK(q15_mul(16384, 16384) == 8192);
  CHECK(q15_mul(-16384, 16384) == -8192);
  CHECK(q15_mul(0, 12345) == 0);
}

TEST_CASE("time: elapsed_us normal and wrap") {
  CHECK(elapsed_us(1500u, 500u) == 1000u);
  CHECK(elapsed_us(5u, 0xFFFFFFFAu) == 11u);
  CHECK(elapsed_us(0xFFFFFFFFu, 0xFFFFFFFFu) == 0u);
}

TEST_CASE("codec: endian helpers, crc8_dvbs2, and is_finite_bits") {
  uint8_t buf[8] = {};
  write_le16(&buf[0], 0xBEEFu);
  write_le32(&buf[2], 0x12345678u);
  CHECK(read_le16(&buf[0]) == 0xBEEFu);
  CHECK(read_le32(&buf[2]) == 0x12345678u);

  const uint8_t empty_arr[1] = {0u};
  CHECK(crc8_dvbs2(0xAAu, etl::span<const uint8_t>(empty_arr, 0u)) == 0xAAu);

  const uint8_t msg[3] = {0x00u, 0x80u, 0xD5u};
  const uint8_t c1 = crc8_dvbs2(0u, etl::span<const uint8_t>(msg, 3u));
  uint8_t c2 = crc8_dvbs2_byte(0u, 0x00u);
  c2 = crc8_dvbs2_byte(c2, 0x80u);
  c2 = crc8_dvbs2_byte(c2, 0xD5u);
  CHECK(c1 == c2);

  CHECK(is_finite_bits(0.0f));
  CHECK(is_finite_bits(-0.0f));
  CHECK(is_finite_bits(1.25f));
  CHECK(is_finite_bits(1e-40f));  // subnormal

  float pos_inf = 0.0f;
  float neg_inf = 0.0f;
  float qnan = 0.0f;
  const uint32_t pinf_bits = 0x7F800000u;
  const uint32_t ninf_bits = 0xFF800000u;
  const uint32_t qnan_bits = 0x7FC00001u;
  __builtin_memcpy(&pos_inf, &pinf_bits, 4);
  __builtin_memcpy(&neg_inf, &ninf_bits, 4);
  __builtin_memcpy(&qnan, &qnan_bits, 4);

  CHECK_FALSE(is_finite_bits(pos_inf));
  CHECK_FALSE(is_finite_bits(neg_inf));
  CHECK_FALSE(is_finite_bits(qnan));
}

TEST_CASE("ring: power-of-2 RingBuffer push, pop, full, empty, wrap") {
  RingBuffer<uint8_t, 4> rb{};
  rb.reset();
  CHECK(rb.empty());
  CHECK_FALSE(rb.full());
  CHECK(rb.size() == 0u);

  uint8_t val = 0u;
  CHECK_FALSE(rb.pop(val));

  CHECK(rb.push(10u));
  CHECK(rb.push(20u));
  CHECK(rb.push(30u));
  CHECK(rb.push(40u));
  CHECK(rb.full());
  CHECK_FALSE(rb.empty());
  CHECK(rb.size() == 4u);
  CHECK_FALSE(rb.push(50u));

  CHECK(rb.pop(val));
  CHECK(val == 10u);
  CHECK(rb.pop(val));
  CHECK(val == 20u);

  CHECK(rb.push(50u));
  CHECK(rb.push(60u));
  CHECK(rb.full());

  CHECK(rb.pop(val));
  CHECK(val == 30u);
  CHECK(rb.pop(val));
  CHECK(val == 40u);
  CHECK(rb.pop(val));
  CHECK(val == 50u);
  CHECK(rb.pop(val));
  CHECK(val == 60u);
  CHECK(rb.empty());
}

TEST_CASE("tracer: core_fast_step, parse_msp_v1, build_msp_ident, and native hal smoke") {
  hal_init();
  FlightState st{};
  core_state_init(st);
  CHECK(st.armed == 0u);

  ImuSample imu{};
  imu.accel_g[0] = 0.0f;
  imu.accel_g[1] = 0.0f;
  imu.accel_g[2] = 1.0f;
  imu.gyro_q15[0] = 800;
  imu.gyro_q15[1] = -800;
  imu.gyro_q15[2] = 400;

  ActuatorFrame out{};
  st.armed = 0u;
  st.rc_thr = NormThrust{800};
  st.rc_roll = NormAxis{300};
  st.rc_pitch = NormAxis{-200};
  st.rc_yaw = NormAxis{100};
  CHECK(core_fast_step(st, imu, 2000u, out));
  CHECK(out.count == 5u);
  CHECK(out.ch[0] == 0);
  CHECK(out.ch[1] == 0);

  st.armed = 1u;
  st.failsafe = 0u;
  CHECK(core_fast_step(st, imu, 2000u, out));
  CHECK(out.ch[0] > 0);
  CHECK(out.ch[1] > 0);

  st.failsafe = 1u;
  st.rc_yaw = NormAxis{800};
  CHECK(core_fast_step(st, imu, 2000u, out));
  CHECK(out.ch[0] == out.ch[1]);

  CHECK_FALSE(core_fast_step(st, imu, 0u, out));
  CHECK(out.ch[0] == 0);

  // MSP parser and builder
  const uint8_t short_pkt[5] = {'$', 'M', '<', 0, 100};
  CHECK(parse_msp_v1(short_pkt).error() == MspError::InvalidLength);

  const uint8_t bad_hdr0[6] = {'X', 'M', '<', 0, 100, 100};
  CHECK(parse_msp_v1(bad_hdr0).error() == MspError::InvalidHeader);

  const uint8_t bad_hdr1[6] = {'$', 'X', '<', 0, 100, 100};
  CHECK(parse_msp_v1(bad_hdr1).error() == MspError::InvalidHeader);

  const uint8_t bad_hdr2[6] = {'$', 'M', '>', 0, 100, 100};
  CHECK(parse_msp_v1(bad_hdr2).error() == MspError::InvalidHeader);

  const uint8_t trunc_pkt[6] = {'$', 'M', '<', 2, 100, 0};
  CHECK(parse_msp_v1(trunc_pkt).error() == MspError::TruncatedFrame);

  const uint8_t bad_ck[6] = {'$', 'M', '<', 0, 100, 101};
  CHECK(parse_msp_v1(bad_ck).error() == MspError::ChecksumMismatch);

  const uint8_t ok_pkt[6] = {'$', 'M', '<', 0, 100, 100};
  const auto res0 = parse_msp_v1(ok_pkt);
  REQUIRE(res0.has_value());
  CHECK(res0.value() == 100u);

  const uint8_t ok_payload[8] = {'$', 'M', '<', 2, 101, 0x0Au, 0x05u, static_cast<uint8_t>(2u ^ 101u ^ 0x0Au ^ 0x05u)};
  const auto res1 = parse_msp_v1(ok_payload);
  REQUIRE(res1.has_value());
  CHECK(res1.value() == 101u);

  etl::array<uint8_t, 8> too_small{};
  CHECK(build_msp_ident(etl::span<uint8_t>(too_small.data(), too_small.size())) == 0u);

  etl::array<uint8_t, 16> tx_buf{};
  const size_t n = build_msp_ident(etl::span<uint8_t>(tx_buf.data(), tx_buf.size()));
  CHECK(n == 13u);
  CHECK(tx_buf[0] == '$');
  CHECK(tx_buf[1] == 'M');
  CHECK(tx_buf[2] == '>');
  CHECK(tx_buf[3] == 7u);
  CHECK(tx_buf[4] == 100u);
}
