// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

namespace omnignc::core {

template <typename Tag, typename Rep>
struct StrongUnit {
  Rep raw;

  constexpr StrongUnit() = default;
  constexpr explicit StrongUnit(Rep v) : raw(v) {}

  [[nodiscard]] constexpr Rep value() const { return raw; }

  [[nodiscard]] constexpr StrongUnit operator+(StrongUnit o) const {
    return StrongUnit{static_cast<Rep>(raw + o.raw)};
  }
  [[nodiscard]] constexpr StrongUnit operator-(StrongUnit o) const {
    return StrongUnit{static_cast<Rep>(raw - o.raw)};
  }

  [[nodiscard]] constexpr bool operator==(const StrongUnit& o) const = default;
  [[nodiscard]] constexpr bool operator<(const StrongUnit& o) const { return raw < o.raw; }
  [[nodiscard]] constexpr bool operator<=(const StrongUnit& o) const { return raw <= o.raw; }
  [[nodiscard]] constexpr bool operator>(const StrongUnit& o) const { return raw > o.raw; }
  [[nodiscard]] constexpr bool operator>=(const StrongUnit& o) const { return raw >= o.raw; }
};

struct MicrosTag {};
struct CentiDegTag {};
struct NormAxisTag {};
struct NormThrustTag {};

using Micros     = StrongUnit<MicrosTag, uint32_t>;
using CentiDeg   = StrongUnit<CentiDegTag, int16_t>;
using NormAxis   = StrongUnit<NormAxisTag, int16_t>;
using NormThrust = StrongUnit<NormThrustTag, int16_t>;

[[nodiscard]] constexpr NormAxis clamp_axis(int32_t v) {
  if (v > 1000) {
    return NormAxis{1000};
  }
  if (v < -1000) {
    return NormAxis{-1000};
  }
  return NormAxis{static_cast<int16_t>(v)};
}

[[nodiscard]] constexpr NormThrust clamp_thrust(int32_t v) {
  if (v > 1000) {
    return NormThrust{1000};
  }
  if (v < 0) {
    return NormThrust{0};
  }
  return NormThrust{static_cast<int16_t>(v)};
}

}  // namespace omnignc::core
