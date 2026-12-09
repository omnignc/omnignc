// SPDX-License-Identifier: MIT
#include <stddef.h>
#include <stdint.h>

#if defined(OMNIGNC_BOARD_HEADER)
#include OMNIGNC_BOARD_HEADER
#elif defined(OMNIGNC_TARGET_AVR_MEGA2560)
#include "boards/gen/avr_mega2560.h"
#else
#include "boards/gen/avr_nano.h"
#endif

namespace omnignc::hal_avr {

consteval bool has_unique_actuators() {
  for (size_t i = 0; i < board::kActuatorCount; ++i) {
    for (size_t j = i + 1; j < board::kActuatorCount; ++j) {
      if (board::kActuatorPins[i] == board::kActuatorPins[j]) {
        return false;
      }
    }
  }
  return true;
}

consteval bool actuators_disjoint_from_bus() {
  const uint8_t reserved[] = {
      board::kPinLed,
      board::kPinI2cSda,
      board::kPinI2cScl,
      board::kPinUartRx,
      board::kPinUartTx,
      board::kPinVbatAdc,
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

consteval bool avr_limits_valid() {
  return (board::kFlashKb >= 32u) &&
         (board::kRamKb >= 2u) &&
         (board::kPwmMaxHz <= 490u) &&
         (board::kCoreFastHz <= 1000u) &&
         (board::kActuatorCount >= 4u);
}

static_assert(has_unique_actuators(), "AVR actuator pins must be unique");
static_assert(actuators_disjoint_from_bus(), "AVR actuator pins overlap reserved bus pins");
static_assert(avr_limits_valid(), "AVR board timing/memory bounds violated");

}  // namespace omnignc::hal_avr
