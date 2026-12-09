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

// Constant-shift restoring unsigned divisions (1-cycle AVR lsl/rol, zero __udivdi3).
[[nodiscard]] constexpr uint32_t u32_div_nonzero(uint32_t num, uint32_t den) {
  uint32_t quot = 0u;
  uint32_t rem = 0u;
  for (uint8_t i = 0u; i < 32u; ++i) {
    rem = (rem << 1u) | (num >> 31u);
    num <<= 1u;
    quot <<= 1u;
    if (rem >= den) {
      rem -= den;
      quot |= 1u;
    }
  }
  return quot;
}

[[nodiscard]] constexpr uint64_t u64_div_nonzero(uint64_t num, uint64_t den) {
  uint64_t quot = 0u;
  uint64_t rem = 0u;
  for (uint8_t i = 0u; i < 64u; ++i) {
    rem = (rem << 1u) | (num >> 63u);
    num <<= 1u;
    quot <<= 1u;
    if (rem >= den) {
      rem -= den;
      quot |= 1ull;
    }
  }
  return quot;
}

}  // namespace omnignc::core
