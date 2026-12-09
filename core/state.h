// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

#include <etl/type_traits.h>

#include "core/ring.h"
#include "core/units.h"

namespace omnignc::core {

inline constexpr uint16_t kConfigMagic = 0x4F47u;
inline constexpr uint16_t kConfigVersion = 1u;

struct SlowToFastCmd {
  uint8_t armed;
  uint8_t failsafe;
  NormThrust thr;
  NormAxis roll;
  NormAxis pitch;
  NormAxis yaw;
};

struct FastToSlowTelem {
  int16_t gyro_q15[3];
  int16_t out[5];
  uint32_t last_dt_us;
};

struct Config {
  uint16_t magic;
  uint16_t version;
  uint16_t size_bytes;
  int16_t pid_kp_q10;
  int16_t motor_min_spin;
  uint16_t failsafe_hold_ms;
  uint8_t craft_type;
  uint8_t crc8;
};

static_assert(sizeof(Config) == 14u, "Config size must remain exact");
static_assert(etl::is_trivially_default_constructible<Config>::value,
              "Config must be trivially default constructible");

struct FlightState {
  uint8_t armed;
  uint8_t failsafe;
  int16_t gyro_q15[3];
  NormThrust rc_thr;
  NormAxis rc_roll;
  NormAxis rc_pitch;
  NormAxis rc_yaw;
  int16_t out[5];
  RingBuffer<uint8_t, 32> rx_ring;
  uint32_t last_dt_us;
  uint32_t last_led_us;
};

static_assert(etl::is_trivially_default_constructible<FlightState>::value,
              "FlightState must be trivially default constructible");
static_assert(etl::is_trivially_default_constructible<SlowToFastCmd>::value,
              "SlowToFastCmd must be trivially default constructible");
static_assert(etl::is_trivially_default_constructible<FastToSlowTelem>::value,
              "FastToSlowTelem must be trivially default constructible");

}  // namespace omnignc::core
