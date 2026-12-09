// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

namespace omnignc::core {

[[nodiscard]] constexpr uint32_t elapsed_us(uint32_t now_us, uint32_t then_us) {
  return static_cast<uint32_t>(now_us - then_us);
}

}  // namespace omnignc::core
