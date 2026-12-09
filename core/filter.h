// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <etl/type_traits.h>

#include "core/codec.h"
#include "core/fixed.h"

namespace omnignc::core {

// 32-bit fractional Q16.16 PT1 low-pass filter (zero deadband, >255 Hz safe, Nyquist clamped).
struct Pt1FilterQ16 {
  int32_t state_q16;
  uint32_t k_q16;
  uint8_t enabled;

  constexpr Pt1FilterQ16() = default;

  constexpr void reset(int16_t initial = 0) {
    state_q16 = static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(initial)) << 16);
  }

  constexpr void reconfigure(uint16_t cutoff_hz, uint32_t sample_rate_hz) {
    if (cutoff_hz == 0u) {
      k_q16 = 65536u;
      enabled = 0u;
      return;
    }
    if (sample_rate_hz == 0u) {
      k_q16 = 65536u;
      enabled = 0u;
      return;
    }
    const uint32_t nyquist_hz = sample_rate_hz >> 1u;
    uint32_t fc = cutoff_hz;
    if (fc >= nyquist_hz) {
      fc = (nyquist_hz > 1u) ? (nyquist_hz - 1u) : 1u;
    }
    // 2 * pi * 1024 ~= 6434
    const uint64_t omega_dt = static_cast<uint64_t>(fc) * 6434ull;
    const uint64_t denom = static_cast<uint64_t>(sample_rate_hz) * 1024ull + omega_dt;
    uint32_t k = static_cast<uint32_t>(u64_div_nonzero(omega_dt << 16u, denom));
    if (k == 0u) {
      k = 1u;
    }
    k_q16 = k;
    enabled = 1u;
  }

  constexpr void init(uint16_t cutoff_hz, uint32_t sample_rate_hz, int16_t initial = 0) {
    reset(initial);
    reconfigure(cutoff_hz, sample_rate_hz);
  }

  [[nodiscard]] constexpr int16_t apply(int16_t input) {
    const int32_t x_q16 =
        static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(input)) << 16);
    if (enabled == 0u) {
      state_q16 = x_q16;
      return input;
    }
    const int64_t diff = static_cast<int64_t>(x_q16) - static_cast<int64_t>(state_q16);
    state_q16 = static_cast<int32_t>(static_cast<int64_t>(state_q16) +
                                     ((diff * static_cast<int64_t>(k_q16)) >> 16));
    return static_cast<int16_t>((state_q16 + 32768) >> 16);
  }
};

// Dynamic notch window helper: handles exact loop divisors (e.g. 8000 / 500 = 16) without off-by-one.
[[nodiscard]] constexpr uint32_t notch_window_samples(uint32_t sample_rate_hz, uint32_t min_hz) {
  if (min_hz == 0u) {
    return 0u;
  }
  return u32_div_nonzero(sample_rate_hz, min_hz);
}

// Odd-window MedianFilter (N >= 3 and odd enforced at compile time).
template <typename T, size_t N>
struct MedianFilter {
  static_assert((N >= 3u) && ((N % 2u) == 1u), "MedianFilter window must be odd and >= 3");
  static_assert(etl::is_trivially_copyable<T>::value, "MedianFilter T must be trivially copyable");
  static_assert(etl::is_trivially_default_constructible<T>::value,
                "MedianFilter T must be trivially default constructible");

  T buf[N];
  uint8_t next_idx;
  uint8_t initialized;

  constexpr MedianFilter() = default;

  constexpr void reset() {
    next_idx = 0u;
    initialized = 0u;
  }

  [[nodiscard]] constexpr T apply(T sample) {
    if (initialized == 0u) {
      for (size_t i = 0u; i < N; ++i) {
        buf[i] = sample;
      }
      next_idx = 1u;
      initialized = 1u;
      return sample;
    }
    buf[next_idx] = sample;
    next_idx = static_cast<uint8_t>(next_idx + 1u);
    if (next_idx >= static_cast<uint8_t>(N)) {
      next_idx = 0u;
    }

    T sorted[N];
    for (size_t i = 0u; i < N; ++i) {
      sorted[i] = buf[i];
    }
    for (size_t i = 1u; i < N; ++i) {
      const T key = sorted[i];
      size_t j = i;
      while ((j > 0u) && (sorted[j - 1u] > key)) {
        sorted[j] = sorted[j - 1u];
        --j;
      }
      sorted[j] = key;
    }
    return sorted[N / 2u];
  }
};

// Slew-spike suppressor: rejects isolated single-sample outliers while slewing sustained steps.
struct SlewSpikeFilter {
  int32_t state;
  int32_t max_delta;
  uint8_t max_spike_ticks;
  uint8_t spike_streak;
  uint8_t initialized;

  constexpr SlewSpikeFilter() = default;

  constexpr void init(int32_t max_step, uint8_t spike_hold_ticks = 1u) {
    state = 0;
    max_delta = (max_step > 0) ? max_step : 1;
    max_spike_ticks = spike_hold_ticks;
    spike_streak = 0u;
    initialized = 0u;
  }

  [[nodiscard]] constexpr int32_t apply(int32_t sample) {
    if (initialized == 0u) {
      state = sample;
      spike_streak = 0u;
      initialized = 1u;
      return state;
    }
    const int32_t delta = sample - state;
    if ((delta <= max_delta) && (delta >= -max_delta)) {
      state = sample;
      spike_streak = 0u;
      return state;
    }
    if (spike_streak < max_spike_ticks) {
      spike_streak = static_cast<uint8_t>(spike_streak + 1u);
      return state;
    }
    state = (delta > 0) ? (state + max_delta) : (state - max_delta);
    return state;
  }
};

#if !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

namespace detail {

// Branch-free polynomial sin/cos on omega in (0, pi) shifted around pi/2.
inline void sin_cos_omega(float omega, float& out_sin, float& out_cos) {
  constexpr float kHalfPi = 1.57079633f;
  const float u = omega - kHalfPi;
  const float u2 = u * u;
  out_sin = 1.0f + u2 * (-0.5f + u2 * (0.041666667f +
                                       u2 * (-0.0013888889f + u2 * 0.000024801587f)));
  out_cos = -u * (1.0f + u2 * (-0.16666667f +
                               u2 * (0.0083333334f +
                                     u2 * (-0.0001984127f + u2 * 0.0000027557319f))));
}

[[nodiscard]] inline float clamp_cutoff_nyquist(float freq_hz, float sample_rate_hz) {
  const float max_fc = sample_rate_hz * 0.495f;
  return (freq_hz >= max_fc) ? max_fc : freq_hz;
}

[[nodiscard]] inline bool valid_biquad_params(float freq_hz, float sample_rate_hz, float q) {
  if (!is_finite_bits(freq_hz) || !is_finite_bits(sample_rate_hz) || !is_finite_bits(q)) {
    return false;
  }
  if ((freq_hz <= 0.0f) || (sample_rate_hz <= 0.0f) || (q <= 0.0f)) {
    return false;
  }
  return true;
}

}  // namespace detail

struct Pt1FilterFloat {
  float state;
  float k;
  uint8_t enabled;

  constexpr Pt1FilterFloat() = default;

  void reset(float initial = 0.0f) { state = initial; }

  void reconfigure(float cutoff_hz, float sample_rate_hz) {
    if (!is_finite_bits(cutoff_hz) || !is_finite_bits(sample_rate_hz)) {
      k = 1.0f;
      enabled = 0u;
      return;
    }
    if ((cutoff_hz <= 0.0f) || (sample_rate_hz <= 0.0f)) {
      k = 1.0f;
      enabled = 0u;
      return;
    }
    const float fc = detail::clamp_cutoff_nyquist(cutoff_hz, sample_rate_hz);
    const float omega_dt = (6.28318531f * fc) / sample_rate_hz;
    k = omega_dt / (1.0f + omega_dt);
    enabled = 1u;
  }

  void init(float cutoff_hz, float sample_rate_hz, float initial = 0.0f) {
    reset(initial);
    reconfigure(cutoff_hz, sample_rate_hz);
  }

  [[nodiscard]] float apply(float input) {
    if (!is_finite_bits(input)) {
      return state;
    }
    if (enabled == 0u) {
      state = input;
      return input;
    }
    state += k * (input - state);
    return state;
  }
};

// Direct Form II Transposed 2nd-order IIR Biquad (LPF and Notch) with bumpless live reconfigure.
struct BiquadFilterFloat {
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;
  float s1;
  float s2;
  float last_y;
  uint8_t enabled;

  constexpr BiquadFilterFloat() = default;

  void reset(float initial = 0.0f) {
    last_y = initial;
    s2 = (b2 - a2) * initial;
    s1 = (1.0f - b0) * initial;
  }

  void set_passthrough() {
    b0 = 1.0f;
    b1 = 0.0f;
    b2 = 0.0f;
    a1 = 0.0f;
    a2 = 0.0f;
    s1 = 0.0f;
    s2 = 0.0f;
    enabled = 0u;
  }

  void align_steady_state() {
    s2 = (b2 - a2) * last_y;
    s1 = (1.0f - b0) * last_y;
  }

  void reconfigure_lpf(float cutoff_hz, float sample_rate_hz, float q = 0.70710678f) {
    if (!detail::valid_biquad_params(cutoff_hz, sample_rate_hz, q)) {
      set_passthrough();
      return;
    }
    const float fc = detail::clamp_cutoff_nyquist(cutoff_hz, sample_rate_hz);
    const float omega = (6.28318531f * fc) / sample_rate_hz;
    float sn = 0.0f;
    float cs = 1.0f;
    detail::sin_cos_omega(omega, sn, cs);
    const float alpha = sn / (2.0f * q);
    const float inv_a0 = 1.0f / (1.0f + alpha);

    b1 = (1.0f - cs) * inv_a0;
    b0 = b1 * 0.5f;
    b2 = b0;
    a1 = (-2.0f * cs) * inv_a0;
    a2 = (1.0f - alpha) * inv_a0;
    enabled = 1u;
    align_steady_state();
  }

  void init_lpf(float cutoff_hz,
                float sample_rate_hz,
                float q = 0.70710678f,
                float initial = 0.0f) {
    last_y = initial;
    reconfigure_lpf(cutoff_hz, sample_rate_hz, q);
  }

  void reconfigure_notch(float center_hz, float sample_rate_hz, float q = 2.5f) {
    if (!detail::valid_biquad_params(center_hz, sample_rate_hz, q)) {
      set_passthrough();
      return;
    }
    const float fc = detail::clamp_cutoff_nyquist(center_hz, sample_rate_hz);
    const float omega = (6.28318531f * fc) / sample_rate_hz;
    float sn = 0.0f;
    float cs = 1.0f;
    detail::sin_cos_omega(omega, sn, cs);
    const float alpha = sn / (2.0f * q);
    const float inv_a0 = 1.0f / (1.0f + alpha);

    b0 = inv_a0;
    b1 = (-2.0f * cs) * inv_a0;
    b2 = inv_a0;
    a1 = b1;
    a2 = (1.0f - alpha) * inv_a0;
    enabled = 1u;
    align_steady_state();
  }

  void init_notch(float center_hz,
                  float sample_rate_hz,
                  float q = 2.5f,
                  float initial = 0.0f) {
    last_y = initial;
    reconfigure_notch(center_hz, sample_rate_hz, q);
  }

  [[nodiscard]] float apply(float input) {
    if (!is_finite_bits(input)) {
      return last_y;
    }
    if (enabled == 0u) {
      last_y = input;
      return input;
    }
    const float y = b0 * input + s1;
    s1 = b1 * input - a1 * y + s2;
    s2 = b2 * input - a2 * y;
    last_y = y;
    return y;
  }
};

#endif  // !defined(OMNIGNC_PROFILE_MINIMAL_STAB)

}  // namespace omnignc::core
