// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <etl/expected.h>
#include <etl/span.h>

#include "core/state.h"

namespace omnignc::core {

enum class MspError : uint8_t {
  InvalidLength = 0,
  InvalidHeader = 1,
  TruncatedFrame = 2,
  ChecksumMismatch = 3
};

struct ImuSample {
  int16_t gyro_q15[3];
  float accel_g[3];
};

struct ActuatorFrame {
  int16_t ch[5];
  uint8_t count;
};

void core_state_init(FlightState& st);
bool core_fast_step(FlightState& st, const ImuSample& imu, uint32_t dt_us, ActuatorFrame& out);
[[nodiscard]] etl::expected<uint8_t, MspError> parse_msp_v1(etl::span<const uint8_t> rx);
[[nodiscard]] size_t build_msp_ident(etl::span<uint8_t> tx);

}  // namespace omnignc::core
