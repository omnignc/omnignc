// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <etl/type_traits.h>

namespace omnignc::core {

// Wait-free single-writer, multi-reader seqlock mailbox for trivial POD payloads.
template <typename T>
struct Seqlock {
  static_assert(etl::is_trivially_copyable<T>::value, "Seqlock T must be trivially copyable");
  static_assert(etl::is_trivially_default_constructible<T>::value,
                "Seqlock T must be trivially default constructible");

  uint32_t seq;
  alignas(T) uint8_t storage[sizeof(T)];

  constexpr Seqlock() = default;

  void reset() {
    __atomic_store_n(&seq, 0u, __ATOMIC_RELEASE);
    for (size_t i = 0u; i < sizeof(T); ++i) {
      __atomic_store_n(&storage[i], uint8_t{0u}, __ATOMIC_RELAXED);
    }
  }

  void begin_write() { (void)__atomic_fetch_add(&seq, 1u, __ATOMIC_ACQ_REL); }

  void write_payload(const T& val) {
    uint8_t tmp[sizeof(T)];
    __builtin_memcpy(tmp, &val, sizeof(T));
    for (size_t i = 0u; i < sizeof(T); ++i) {
      __atomic_store_n(&storage[i], tmp[i], __ATOMIC_RELEASE);
    }
  }

  void end_write() { (void)__atomic_fetch_add(&seq, 1u, __ATOMIC_RELEASE); }

  void publish(const T& val) {
    begin_write();
    write_payload(val);
    end_write();
  }

  [[nodiscard]] bool try_read(T& out) const {
    const uint32_t s1 = __atomic_load_n(&seq, __ATOMIC_ACQUIRE);
    uint8_t tmp[sizeof(T)];
    for (size_t i = 0u; i < sizeof(T); ++i) {
      tmp[i] = __atomic_load_n(&storage[i], __ATOMIC_ACQUIRE);
    }
    const uint32_t s2 = __atomic_load_n(&seq, __ATOMIC_ACQUIRE);
    const uint32_t invalid = (s1 & 1u) | (s1 ^ s2);
    if (invalid != 0u) {
      return false;
    }
    __builtin_memcpy(&out, tmp, sizeof(T));
    return true;
  }

  [[nodiscard]] bool read_latest(T& out, uint8_t max_attempts = 4u) const {
    for (uint8_t attempt = 0u; attempt < max_attempts; ++attempt) {
      if (try_read(out)) {
        return true;
      }
    }
    return false;
  }

  [[nodiscard]] uint32_t sequence() const { return __atomic_load_n(&seq, __ATOMIC_ACQUIRE); }
};

}  // namespace omnignc::core
