// SPDX-License-Identifier: MIT
#include <etl/array.h>
#include <etl/span.h>

#include "core/codec.h"
#include "core/time.h"
#include "core/tracer.h"
#include "hal/hal.h"

namespace {

omnignc::core::FlightState g_state;

void run_one_tick(uint32_t dt_us, uint32_t now_us) {
  uint8_t raw[6] = {};
  const uint8_t reg = 0x43u;
  omnignc::core::ImuSample imu{};
  imu.accel_g[0] = 0.0f;
  imu.accel_g[1] = 0.0f;
  imu.accel_g[2] = 1.0f;
  if (hal_i2c_write_read(0u, 0x68u, &reg, 1u, raw, 6u)) {
    imu.gyro_q15[0] = static_cast<int16_t>(omnignc::core::read_le16(&raw[0]));
    imu.gyro_q15[1] = static_cast<int16_t>(omnignc::core::read_le16(&raw[2]));
    imu.gyro_q15[2] = static_cast<int16_t>(omnignc::core::read_le16(&raw[4]));
  }

  omnignc::core::ActuatorFrame frame{};
  if (omnignc::core::core_fast_step(g_state, imu, dt_us, frame)) {
    for (uint8_t i = 0u; i < frame.count; ++i) {
      hal_actuator_write(i, frame.ch[i]);
    }
    hal_actuator_commit();
  }

  uint8_t rx_tmp[16] = {};
  const uint16_t n = hal_serial_read_buf(0u, rx_tmp, static_cast<uint16_t>(sizeof(rx_tmp)));
  for (uint16_t i = 0u; i < n; ++i) {
    (void)g_state.rx_ring.push(rx_tmp[i]);
  }
  if (g_state.rx_ring.size() >= 6u) {
    etl::array<uint8_t, 16> pkt{};
    size_t k = 0u;
    uint8_t byte = 0u;
    while ((k < pkt.size()) && g_state.rx_ring.pop(byte)) {
      pkt[k++] = byte;
    }
    const auto res = omnignc::core::parse_msp_v1(etl::span<const uint8_t>(pkt.data(), k));
    if (res.has_value() && (res.value() == 100u)) {
      etl::array<uint8_t, 16> reply{};
      const size_t tx_len = omnignc::core::build_msp_ident(etl::span<uint8_t>(reply.data(), reply.size()));
      if (tx_len > 0u) {
        (void)hal_serial_write_buf(0u, reply.data(), static_cast<uint16_t>(tx_len));
      }
    }
  }

  if (omnignc::core::elapsed_us(now_us, g_state.last_led_us) >= 100000u) {
    g_state.last_led_us = now_us;
    hal_gpio_write(13u, g_state.armed != 0u);
  }
}

}  // namespace

int main() {
  hal_init();
  omnignc::core::core_state_init(g_state);
  hal_actuator_arm(false);

  uint32_t last = hal_micros();
  for (uint8_t iter = 0u; iter < 4u; ++iter) {
    const uint32_t now = hal_micros();
    run_one_tick(omnignc::core::elapsed_us(now, last), now);
    hal_watchdog_kick();
    last = now;
  }
  return 0;
}
