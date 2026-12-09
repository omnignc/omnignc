// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

namespace omnignc::core {

[[nodiscard]] constexpr int16_t q10_mul(int16_t a, int16_t b) {
  return static_cast<int16_t>((static_cast<int32_t>(a) * static_cast<int32_t>(b)) >> 10);
}

[[nodiscard]] constexpr int16_t q14_mul(int16_t a, int16_t b) {
  return static_cast<int16_t>((static_cast<int32_t>(a) * static_cast<int32_t>(b)) >> 14);
}

[[nodiscard]] constexpr int16_t q15_mul(int16_t a, int16_t b) {
  return static_cast<int16_t>((static_cast<int32_t>(a) * static_cast<int32_t>(b)) >> 15);
}

}  // namespace omnignc::core
