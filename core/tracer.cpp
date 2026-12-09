// SPDX-License-Identifier: MIT
#include "core/tracer.h"

#include <etl/array.h>

#include "core/codec.h"
#include "core/fixed.h"

namespace omnignc::core {

namespace {

struct MixRow {
  int16_t thr;
  int16_t roll;
  int16_t pitch;
  int16_t yaw;
  uint8_t is_motor;
};

// Q10 (1024 == 1.0) twin-motor plane walking-skeleton mixer.
inline constexpr etl::array<MixRow, 5> kTwinMotorPlaneMix = {{
    {1024, 0, 0, 256, 1u},
    {1024, 0, 0, -256, 1u},
    {0, 0, 1024, 0, 0u},
    {0, 1024, 0, 0, 0u},
    {0, -1024, 0, 0, 0u},
}};

inline constexpr uint8_t kMspIdentCmd = 100u;
inline constexpr size_t kMspIdentFrameLen = 13u;

void zero_outputs(FlightState& st, ActuatorFrame& out) {
  for (size_t i = 0; i < 5u; ++i) {
    st.out[i] = 0;
    out.ch[i] = 0;
  }
  out.count = 5u;
}

}  // namespace

void core_state_init(FlightState& st) {
  st.armed = 0u;
  st.failsafe = 0u;
  for (size_t i = 0; i < 3u; ++i) {
    st.gyro_q15[i] = 0;
  }
  st.rc_thr = NormThrust{0};
  st.rc_roll = NormAxis{0};
  st.rc_pitch = NormAxis{0};
  st.rc_yaw = NormAxis{0};
  for (size_t i = 0; i < 5u; ++i) {
    st.out[i] = 0;
  }
  st.rx_ring.reset();
  st.last_dt_us = 0u;
  st.last_led_us = 0u;
}

bool core_fast_step(FlightState& st, const ImuSample& imu, uint32_t dt_us, ActuatorFrame& out) {
  for (size_t i = 0; i < 3u; ++i) {
    if (!is_finite_bits(imu.accel_g[i])) {
      zero_outputs(st, out);
      return false;
    }
  }
  if (dt_us == 0u) {
    zero_outputs(st, out);
    return false;
  }

  for (size_t i = 0; i < 3u; ++i) {
    st.gyro_q15[i] = imu.gyro_q15[i];
  }

  const int16_t pid_r = clamp_axis(st.rc_roll.value() - q15_mul(st.gyro_q15[0], 4096)).value();
  const int16_t pid_p = clamp_axis(st.rc_pitch.value() - q15_mul(st.gyro_q15[1], 4096)).value();
  const int16_t pid_y = (st.failsafe != 0u)
                            ? int16_t{0}
                            : clamp_axis(st.rc_yaw.value() - q15_mul(st.gyro_q15[2], 4096)).value();

  for (size_t i = 0; i < kTwinMotorPlaneMix.size(); ++i) {
    const auto& m = kTwinMotorPlaneMix[i];
    if ((m.is_motor != 0u) && (st.armed == 0u)) {
      st.out[i] = 0;
    } else {
      const int32_t sum = (static_cast<int32_t>(m.thr) * st.rc_thr.value() +
                           static_cast<int32_t>(m.roll) * pid_r +
                           static_cast<int32_t>(m.pitch) * pid_p +
                           static_cast<int32_t>(m.yaw) * pid_y) >>
                          10;
      st.out[i] = (m.is_motor != 0u) ? clamp_thrust(sum).value() : clamp_axis(sum).value();
    }
    out.ch[i] = st.out[i];
  }

  out.count = 5u;
  st.last_dt_us = dt_us;
  return true;
}

etl::expected<uint8_t, MspError> parse_msp_v1(etl::span<const uint8_t> rx) {
  if (rx.size() < 6u) {
    return etl::unexpected(MspError::InvalidLength);
  }
  if ((rx[0] != '$') || (rx[1] != 'M') || (rx[2] != '<')) {
    return etl::unexpected(MspError::InvalidHeader);
  }
  const uint8_t len = rx[3];
  const uint8_t cmd = rx[4];
  if (rx.size() < (6u + static_cast<size_t>(len))) {
    return etl::unexpected(MspError::TruncatedFrame);
  }
  uint8_t cksum = static_cast<uint8_t>(len ^ cmd);
  for (uint8_t i = 0; i < len; ++i) {
    cksum = static_cast<uint8_t>(cksum ^ rx[5u + i]);
  }
  if (cksum != rx[5u + len]) {
    return etl::unexpected(MspError::ChecksumMismatch);
  }
  return cmd;
}

size_t build_msp_ident(etl::span<uint8_t> tx) {
  if (tx.size() < kMspIdentFrameLen) {
    return 0u;
  }
  const uint8_t payload_len = 7u;
  tx[0] = '$';
  tx[1] = 'M';
  tx[2] = '>';
  tx[3] = payload_len;
  tx[4] = kMspIdentCmd;
  tx[5] = 240u;  // protocol version tag
  tx[6] = 1u;    // craft type
  tx[7] = 42u;   // MSP version
  tx[8] = 0u;
  tx[9] = 0u;
  tx[10] = 0u;
  tx[11] = 0u;

  uint8_t ck = static_cast<uint8_t>(payload_len ^ kMspIdentCmd);
  for (size_t i = 5u; i < 12u; ++i) {
    ck = static_cast<uint8_t>(ck ^ tx[i]);
  }
  tx[12] = ck;
  return kMspIdentFrameLen;
}

}  // namespace omnignc::core
