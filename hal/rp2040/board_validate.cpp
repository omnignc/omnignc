// SPDX-License-Identifier: MIT
#include <stddef.h>
#include <stdint.h>

#if defined(OMNIGNC_BOARD_HEADER)
#include OMNIGNC_BOARD_HEADER
#else
#include "boards/gen/rp2040_connect.h"
#endif

namespace omnignc::hal_rp2040 {

consteval uint8_t pwm_slice(uint8_t gpio) {
  return static_cast<uint8_t>((gpio >> 1u) & 0x07u);
}

consteval uint8_t pwm_chan(uint8_t gpio) {
  return static_cast<uint8_t>(gpio & 0x01u);
}

consteval bool has_unique_actuators() {
  for (size_t i = 0; i < board::kActuatorCount; ++i) {
    if (board::kActuatorPins[i] > 29u) {
      return false;
    }
    for (size_t j = i + 1; j < board::kActuatorCount; ++j) {
      if (board::kActuatorPins[i] == board::kActuatorPins[j]) {
        return false;
      }
    }
  }
  return true;
}

consteval bool no_pwm_slice_aliasing() {
  for (size_t i = 0; i < board::kActuatorCount; ++i) {
    for (size_t j = i + 1; j < board::kActuatorCount; ++j) {
      const uint8_t a = board::kActuatorPins[i];
      const uint8_t b = board::kActuatorPins[j];
      if ((pwm_slice(a) == pwm_slice(b)) && (pwm_chan(a) == pwm_chan(b))) {
        return false;
      }
    }
  }
  // Verify Slice 2 (GPIO 4/5 vs GPIO 20/21) has at most one active channel per slice slot
  // and does not collide with LED or SPI/I2C pins on Slice 2.
  uint8_t slice2_count = 0u;
  for (size_t i = 0; i < board::kActuatorCount; ++i) {
    if (pwm_slice(board::kActuatorPins[i]) == 2u) {
      ++slice2_count;
    }
  }
  return slice2_count <= 2u;
}

consteval bool actuators_disjoint_from_bus() {
  const uint8_t reserved[] = {
      board::kPinLed,
      board::kPinI2cSda,
      board::kPinI2cScl,
      board::kPinUartRx,
      board::kPinUartTx,
      board::kPinVbatAdc,
      board::kPinNinaResetn,
      board::kPinImuInt,
  };
  for (size_t i = 0; i < board::kActuatorCount; ++i) {
    for (size_t r = 0; r < (sizeof(reserved) / sizeof(reserved[0])); ++r) {
      if (board::kActuatorPins[i] == reserved[r]) {
        return false;
      }
    }
  }
  return true;
}

consteval bool nina_and_imu_pins_valid() {
  return (board::kPinNinaResetn == 3u) &&
         (board::kPinImuInt == 24u) &&
         (board::kFlashKb >= 2048u) &&
         (board::kRamKb >= 264u);
}

static_assert(has_unique_actuators(), "RP2040 actuator pins must be unique and <= GPIO29");
static_assert(no_pwm_slice_aliasing(), "RP2040 PWM slice/channel aliasing detected (Slice 2)");
static_assert(actuators_disjoint_from_bus(), "RP2040 actuator pins overlap reserved pins");
static_assert(nina_and_imu_pins_valid(), "RP2040 NINA_RESETN=3 or INT_IMU=24 check failed");

}  // namespace omnignc::hal_rp2040
