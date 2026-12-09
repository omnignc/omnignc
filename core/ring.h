// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <etl/type_traits.h>

namespace omnignc::core {

template <typename T, size_t N>
struct RingBuffer {
  static_assert((N > 0u) && ((N & (N - 1u)) == 0u), "RingBuffer N must be power of 2");
  static_assert(N <= 32768u, "RingBuffer N must fit uint16_t");
  static_assert(etl::is_trivially_copyable<T>::value, "T must be trivially copyable");
  static_assert(etl::is_trivially_default_constructible<T>::value,
                "T must be trivially default constructible");

  T buf[N];
  uint16_t head;
  uint16_t tail;

  constexpr RingBuffer() = default;

  constexpr void reset() {
    head = 0u;
    tail = 0u;
  }

  [[nodiscard]] constexpr uint16_t size() const {
    return static_cast<uint16_t>(head - tail);
  }

  [[nodiscard]] constexpr bool empty() const { return head == tail; }

  [[nodiscard]] constexpr bool full() const { return size() == static_cast<uint16_t>(N); }

  [[nodiscard]] constexpr bool push(const T& val) {
    if (full()) {
      return false;
    }
    buf[head & static_cast<uint16_t>(N - 1u)] = val;
    head = static_cast<uint16_t>(head + 1u);
    return true;
  }

  [[nodiscard]] constexpr bool pop(T& out) {
    if (empty()) {
      return false;
    }
    out = buf[tail & static_cast<uint16_t>(N - 1u)];
    tail = static_cast<uint16_t>(tail + 1u);
    return true;
  }
};

}  // namespace omnignc::core
