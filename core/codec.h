// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <etl/span.h>

namespace omnignc::core {

[[nodiscard]] constexpr uint16_t read_le16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               (static_cast<uint16_t>(p[1]) << 8));
}

[[nodiscard]] constexpr uint32_t read_le32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

constexpr void write_le16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

constexpr void write_le32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

[[nodiscard]] constexpr uint8_t crc8_dvbs2_byte(uint8_t crc, uint8_t data) {
  crc ^= data;
  for (uint8_t i = 0; i < 8u; ++i) {
    crc = ((crc & 0x80u) != 0u) ? static_cast<uint8_t>((crc << 1) ^ 0xD5u)
                                : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

[[nodiscard]] constexpr uint8_t crc8_dvbs2(uint8_t crc, etl::span<const uint8_t> data) {
  for (size_t i = 0; i < data.size(); ++i) {
    crc = crc8_dvbs2_byte(crc, data[i]);
  }
  return crc;
}

[[nodiscard]] inline bool is_finite_bits(float f) {
  uint32_t bits = 0;
  __builtin_memcpy(&bits, &f, sizeof(bits));
  return (bits & 0x7F800000u) != 0x7F800000u;
}

}  // namespace omnignc::core
