// SPDX-License-Identifier: MIT
#include <doctest/doctest.h>

#include <cmath>
#include <stdint.h>

#include "core/filter.h"

using namespace omnignc::core;

namespace {

float make_nan() {
  float f = 0.0f;
  const uint32_t bits = 0x7FC00001u;
  __builtin_memcpy(&f, &bits, sizeof(f));
  return f;
}

}  // namespace

TEST_CASE("filter: Pt1FilterQ16 zero deadband, 0 Hz passthrough, >255 Hz cutoff, Nyquist clamp") {
  Pt1FilterQ16 f{};

  // 0 Hz cutoff disables filter cleanly while tracking state
  f.init(0u, 1000u, 0);
  CHECK(f.enabled == 0u);
  CHECK(f.apply(450) == 450);
  CHECK(f.apply(-320) == -320);

  // 0 Hz sample rate also disables safely
  f.reconfigure(50u, 0u);
  CHECK(f.enabled == 0u);
  CHECK(f.apply(120) == 120);

  // Live reconfigure >255 Hz cutoff (no uint8_t truncation) preserves state continuously
  f.reconfigure(300u, 2000u);
  CHECK(f.enabled == 1u);
  const int16_t step1 = f.apply(120);
  CHECK(step1 == 120);

  // Zero deadband: even a 1-LSB step converges smoothly to target
  f.init(50u, 500u, 0);
  int16_t out = 0;
  for (int i = 0; i < 64; ++i) {
    out = f.apply(1);
  }
  CHECK(out == 1);
  for (int i = 0; i < 64; ++i) {
    out = f.apply(-1);
  }
  CHECK(out == -1);

  // Nyquist clamp: cutoff >= rate/2 clamps below Nyquist, including ultra-low rate=2 Hz
  f.init(800u, 1000u, 0);
  CHECK(f.enabled == 1u);
  CHECK(f.k_q16 < 65536u);
  CHECK(f.apply(1000) > 500);

  f.init(2u, 2u, 0);
  CHECK(f.enabled == 1u);

  // Ultra-small cutoff ratio clamps k_q16 to >= 1
  f.init(1u, 1000000u, 0);
  CHECK(f.k_q16 == 1u);
}

TEST_CASE("filter: Pt1FilterFloat passthrough, Nyquist clamp, NaN immunity, live reconfigure") {
  Pt1FilterFloat f{};
  const float qnan = make_nan();

  f.init(0.0f, 1000.0f, 0.0f);
  CHECK(f.enabled == 0u);
  CHECK(f.apply(25.0f) == doctest::Approx(25.0f));

  // Invalid parameters disable safely without NaN
  f.reconfigure(qnan, 1000.0f);
  CHECK(f.enabled == 0u);
  f.reconfigure(50.0f, qnan);
  CHECK(f.enabled == 0u);
  f.reconfigure(50.0f, -10.0f);
  CHECK(f.enabled == 0u);

  // Live reconfigure >255 Hz preserves state=25.0f with zero discontinuity
  f.reconfigure(320.0f, 2000.0f);
  CHECK(f.enabled == 1u);
  CHECK(f.apply(25.0f) == doctest::Approx(25.0f));

  // NaN sample rejected without corrupting filter state
  CHECK(f.apply(qnan) == doctest::Approx(25.0f));
  CHECK(is_finite_bits(f.state));

  // Nyquist clamp
  f.init(900.0f, 1000.0f, 0.0f);
  CHECK(f.enabled == 1u);
  const float y = f.apply(100.0f);
  CHECK(y > 50.0f);
  CHECK(y < 100.0f);
}

TEST_CASE("filter: BiquadFilterFloat LPF and Notch attenuation, Nyquist clamp, live reconfigure") {
  const float qnan = make_nan();
  BiquadFilterFloat lpf{};

  // Invalid params fall back to passthrough cleanly
  lpf.init_lpf(0.0f, 1000.0f);
  CHECK(lpf.enabled == 0u);
  CHECK(lpf.apply(42.0f) == doctest::Approx(42.0f));

  lpf.reconfigure_lpf(qnan, 1000.0f, 0.707f);
  CHECK(lpf.enabled == 0u);
  lpf.reconfigure_lpf(50.0f, qnan, 0.707f);
  CHECK(lpf.enabled == 0u);
  lpf.reconfigure_lpf(50.0f, 1000.0f, qnan);
  CHECK(lpf.enabled == 0u);
  lpf.reconfigure_lpf(50.0f, 0.0f, 0.707f);
  CHECK(lpf.enabled == 0u);
  lpf.reconfigure_lpf(50.0f, 1000.0f, 0.0f);
  CHECK(lpf.enabled == 0u);

  // Bumpless live reconfigure from steady DC=42.0f across >255 Hz and Nyquist-clamped cutoffs
  lpf.reconfigure_lpf(300.0f, 2000.0f);
  CHECK(lpf.enabled == 1u);
  CHECK(lpf.apply(42.0f) == doctest::Approx(42.0f).epsilon(1e-4));

  lpf.reconfigure_lpf(1500.0f, 2000.0f);  // clamps below Nyquist
  CHECK(lpf.apply(42.0f) == doctest::Approx(42.0f).epsilon(1e-4));

  // NaN input does not corrupt biquad state
  CHECK(lpf.apply(qnan) == doctest::Approx(42.0f).epsilon(1e-4));

  // LPF attenuates 400 Hz tone strongly at fs=2000 Hz, fc=40 Hz
  lpf.init_lpf(40.0f, 2000.0f, 0.70710678f, 0.0f);
  lpf.reset(0.0f);
  float peak_after_settle = 0.0f;
  for (int n = 0; n < 400; ++n) {
    const float x = std::sin(2.0f * 3.14159265f * 400.0f * static_cast<float>(n) / 2000.0f);
    const float y = lpf.apply(x);
    if (n > 200) {
      const float ay = std::fabs(y);
      if (ay > peak_after_settle) {
        peak_after_settle = ay;
      }
    }
  }
  CHECK(peak_after_settle < 0.05f);

  // Notch filter rejects 260 Hz center frequency (>255 Hz) while passing DC=1.0
  BiquadFilterFloat notch{};
  notch.init_notch(0.0f, 2000.0f);
  CHECK(notch.enabled == 0u);

  notch.init_notch(260.0f, 2000.0f, 3.0f, 1.0f);
  CHECK(notch.enabled == 1u);
  CHECK(notch.apply(1.0f) == doctest::Approx(1.0f).epsilon(1e-4));

  notch.init_notch(260.0f, 2000.0f, 3.0f, 0.0f);
  float notch_peak = 0.0f;
  for (int n = 0; n < 600; ++n) {
    const float x = std::sin(2.0f * 3.14159265f * 260.0f * static_cast<float>(n) / 2000.0f);
    const float y = notch.apply(x);
    if (n > 400) {
      const float ay = std::fabs(y);
      if (ay > notch_peak) {
        notch_peak = ay;
      }
    }
  }
  CHECK(notch_peak < 0.05f);

  // Dynamic notch window sample count handles exact divisors without off-by-one
  CHECK(notch_window_samples(8000u, 500u) == 16u);
  CHECK(notch_window_samples(4000u, 250u) == 16u);
  CHECK(notch_window_samples(8000u, 0u) == 0u);
}

TEST_CASE("filter: MedianFilter odd window >= 3 and SlewSpikeFilter single-spike suppression") {
  MedianFilter<int16_t, 3> med3{};
  med3.reset();
  CHECK(med3.apply(100) == 100);  // Cold start pre-fills window with 100
  CHECK(med3.apply(5000) == 100); // Single huge spike rejected!
  CHECK(med3.apply(105) == 105);  // Next valid sample becomes median of {100, 5000, 105}
  CHECK(med3.apply(90) == 105);   // Window {90, 5000, 105} -> sorted {90, 105, 5000} -> 105
  CHECK(med3.apply(80) == 90);    // Window {90, 80, 105} -> sorted {80, 90, 105} -> 90

  MedianFilter<int16_t, 5> med5{};
  med5.reset();
  CHECK(med5.apply(10) == 10);
  CHECK(med5.apply(-999) == 10);
  CHECK(med5.apply(12) == 10);
  CHECK(med5.apply(14) == 10);
  CHECK(med5.apply(11) == 11);
  CHECK(med5.apply(13) == 12);

  SlewSpikeFilter ssf{};
  ssf.init(0, 1u);  // clamps non-positive max_step to 1
  CHECK(ssf.max_delta == 1);

  ssf.init(50, 1u);
  CHECK(ssf.apply(200) == 200);   // First sample seeds state
  CHECK(ssf.apply(230) == 230);   // Within max_delta=50
  CHECK(ssf.apply(195) == 195);   // Negative step within max_delta=50
  CHECK(ssf.apply(900) == 195);   // Single positive spike suppressed completely!
  CHECK(ssf.apply(210) == 210);   // Recovers immediately on next normal sample

  // Sustained step (>1 tick) slews smoothly in both positive and negative directions
  CHECK(ssf.apply(500) == 210);   // Tick 1 held
  CHECK(ssf.apply(500) == 260);   // Tick 2 slews +50
  CHECK(ssf.apply(-500) == 210);  // Already at streak=1, slews -50? Wait: streak stayed 1!
  CHECK(ssf.apply(210) == 210);   // Resets streak to 0
  CHECK(ssf.apply(-500) == 210);  // Tick 1 negative spike held
  CHECK(ssf.apply(-500) == 160);  // Tick 2 slews -50
}
