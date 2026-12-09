# OmniGNC Execution Plan (Token-Efficient Blueprint for Medium/Fast Models)

> **Purpose:** Self-contained, zero-ambiguity implementation spec for **OmniGNC** (`omnignc/omnignc`, Public + MIT, clean-room C++23 Guidance, Navigation & Control library & firmware for planes, multirotors, rovers, and boats on low-spec MCUs). Execute phase-by-phase without re-researching upstream repos.

---

## 0. Non-Negotiable Architecture & Clean-Room Rules

1. **License & Clean-Room:** Every source file MUST begin with `// SPDX-License-Identifier: MIT` (or `# SPDX-License-Identifier: MIT`). **ZERO** GPL code or Betaflight/INAV/MultiWii/ArduPilot identifiers.
2. **4-Layer Strict DAG (`scripts/check_layering.py`):**
   - `core/` — Pure freestanding C++23, **0 MCU headers**, **0 `hal_*` calls** (must compile standalone into `libomnignc_core.a` with **0 undefined `hal_*` symbols**!). Pure Data-In / Data-Out.
   - `drivers/` — Bus-agnostic chips (`#if USE_<CHIP>`), includes **only** `core/` + `hal/hal.h`.
   - `hal/<arch>/` — MCU C11/C++17 behind `extern "C"` `hal/hal.h` v2.0 + dedicated `-std=gnu++23` `board_validate.cpp`.
   - `board_manifests/*.json` → `scripts/gen_boards.py` → checked-in `boards/gen/*.h` + `boards/gen/envs.ini`.
3. **Freestanding C++23 + AVR/CH32V Discipline:**
   - Flags: `-std=gnu++23 -fno-exceptions -fno-rtti -fno-threadsafe-statics -flto -Wcast-align -Wvla -Werror=return-type -Werror=bidi-chars -fno-tree-loop-distribute-patterns`. **BAN `-Ofast` / `-ffast-math` / `-ffinite-math-only`.**
   - External deps only (NO `third_party/`): `etlcpp/Embedded Template Library @ ==20.49.0` (with in-repo `include/etl_profile.h`: `#define ETL_NO_STL`, `#define ETL_USING_STD_NEW 0`, `#define ETL_NO_CHECKS`; NEVER define `ETL_IN_UNIT_TEST` in firmware). Host tests: `doctest` + `nanobench`.
   - **AVR / CH32V traps (empirically verified on `avr-gcc 16.1.0`):**
     - No `<compare>` / `operator<=>` (use explicit `<`, `<=`, `>`, `>=` + `operator== = default`).
     - No function-local `static` objects with non-trivial destructors (pulls `atexit` → `malloc`/`free`!).
     - `static_assert(etl::is_trivially_default_constructible<FlightState>::value)`.
     - Put all read-only tables in `HAL_RODATA_FLASH` (`PROGMEM` on AVR); use `Q10` (`>> 10`) scaling (zero `/ 1000` sw-div).
     - `scripts/check_size.py` MUST parse **SysV `size -A`** (`Flash = .text + .data`, `RAM = .data + .bss`) and ban `malloc`, `free`, `calloc`, `realloc`, `atexit`, `__cxa_atexit`, `operator new`, `_GLOBAL__sub_I`, `__do_global_ctors`, and soft-float `__*sf3` on `MINIMAL_STAB`.
4. **Hard Quality Gates:**
   - **100% line AND 100% branch coverage** (`llvm-cov` / `gcovr`) on `core/` + `drivers/` (ban `GCOVR_EXCL` / `LCOV_EXCL` comments).
   - **3-Layer Microbenchmarks:** `simavr` exact AVR cycles (`<= 16,000` cycles = `1.0 ms` @ 16 MHz), `callgrind` retired instructions + `test/bench/` (`nanobench`), and Pi 3B real-silicon `max_us` (`< 250 µs` RP2040, `< 1200 µs` AVR).
   - **"Protect the Referee" Minimal Protected Zone:** `.github/**`, `CODEOWNERS`, `.coderabbit.*`, `scripts/**`, `platformio.ini`, `library.json`, `CMakeLists.txt`, `**/*.ld`, `package*.json`, `test/safety_invariants/**`, `test/web_invariants/**`, `web/src/verified_fetch.ts`, symlinks (`120000`), submodules (`160000`). **Everything else is Open Zone** (`core/`, `drivers/`, `hal/`, `board_manifests/`, `boards/gen/`, `test/unit/`, `test/integration/`, `test/bench/`, `web/src/ui/`, `docs/*.md`).

---

## 1. Phase 0a — Lean Day-1 Walking Skeleton & Fitness Gates

### Files to Create
- `LICENSE` (MIT), `README.md`, `.gitignore`, `include/etl_profile.h`
- `hal/hal.h` (frozen v2.0 C ABI: `HAL_FAST_CODE`, `HAL_NOINLINE_COLD`, `HAL_DMA_BUF`, `HAL_RODATA_FLASH`, `hal_irq_save/restore`, `hal_watchdog_init/kick`, `hal_reset_reason`, `hal_usb_connected`, `hal_irq_attach/detach` with `HAL_IRQ_BOTH`, `hal_adc_read_mv`, `hal_i2c_recover/write_read/transfer_async/busy`, `hal_spi_dev_t` + `uint16_t len` + `abort`, `hal_serial_config/read_buf/write_buf/tx_free/flush/rx_errors/rx_clear`, `hal_actuator_config/arm/write/commit/enter_flash_safe`, `hal_storage_capacity/read/write`)
- `core/units.h` (strong units `Micros`, `CentiDeg`, `NormAxis`, `NormThrust`; explicit `<,<=,>,>=`), `core/fixed.h` (`q10_mul`, `q14_mul`, `q15_mul`), `core/time.h` (`elapsed_us`), `core/codec.h` (`read/write_le16/32`, bitwise `crc8_dvbs2`, `is_finite_bits`), `core/ring.h` (power-of-2 trivial POD `RingBuffer<T, N>`), `core/state.h` (trivially default-constructible `FlightState`, `SlowToFastCmd`, `FastToSlowTelem`, versioned fixed-width `Config`), `core/tracer.cpp` (minimal pure Data-In/Out step + `MSP_IDENT` parser for Phase 0a walking skeleton)
- `board_manifests/{avr_nano,avr_mega2560,rp2040_connect}.json` + `scripts/gen_boards.py` → checked-in `boards/gen/{avr_nano,avr_mega2560,rp2040_connect}.h` + `boards/gen/envs.ini`
- `hal/native/hal_native.cpp` (link-time mocks: `FakeClock`, `MockBus`, `MockSerial`, `MockActuatorsStorageUsb`), `hal/avr/{hal_avr.c,board_validate.cpp}`, `hal/rp2040/{hal_rp2040.c,board_validate.cpp}`, `src/main.cpp` (thin glue wiring HAL ↔ `core/`)
- `platformio.ini` (`extra_configs = boards/gen/envs.ini`, `etlcpp/Embedded Template Library @ ==20.49.0`, `avr-gcc 16.1.0` SHA-256 `8621ecc6514df50202b58b23b0f8f72f0e535ec35ee40426194e9a15c57692f6`) + `CMakeLists.txt` (builds standalone `libomnignc_core.a` + `doctest` suites)
- `test/unit/test_primitives.cpp`, `test/safety_invariants/test_boot_disarm.cpp`, `test/bench/bench_core.cpp`
- `scripts/{check_layering,check_size,check_config_sizes,check_macro_typos,check_ascii_hygiene}.py`
- `.github/workflows/ci.yml` (`contents: read`, 0 secrets, 4–5 parallel jobs: hygiene+`zizmor`+`reuse`, native ASan/UBSan + **100% coverage** + `libomnignc_core.a` 0-HAL check, AVR cross-build + `check_size.py`, RP2040 cross-build)

### Phase 0a Exit Criteria
- `cmake` builds standalone `libomnignc_core.a` with **0 undefined `hal_*` symbols** (`nm -u`).
- `doctest` passes under ASan + UBSan with **100% line & branch coverage** on `core/`.
- `avr_nano` builds with `avr-gcc 16.1.0` `-Werror`, `< 3 KB` flash, `< 200 B` RAM (`size -A`), **0** banned symbols.
- `gen_boards.py` produces clean `git diff --exit-code boards/gen/`; `check_layering.py`, `check_ascii_hygiene.py`, `check_config_sizes.py`, `check_macro_typos.py` all exit `0`.

---

## 2. Phase 1 — Portable Core Subsystems, Task Table & 6-DOF SIL

Implement one PR per subsystem with 100% line+branch coverage + ASan/UBSan/TSan:
1. **`PR1` `core/seqlock.h` + `core/filter.h`:** ~20-LOC wait-free `Seqlock<T>` verified under Linux **TSan** (`-fsanitize=thread`); 32-bit fractional `Q16.16` & float PT1 + biquad LPF (Nyquist clamp, `> 255 Hz` safe, `MedianFilter` odd `>= 3`).
2. **`PR2` `core/ahrs.cpp`:** Unit Earth-Up $\hat{u}_b$ (`Q14` int & float Mahony, antipodal `-q` safe, $\hat{u}_b \times \hat{t}_b$ `ANGLE` error, zero Euler subtraction), fixed-wing centrifugal subtraction $\boldsymbol{\omega}_b \times [V_\text{est}, 0, 0]^T$, smooth G-taper + `Ki` freeze.
3. **`PR3` `core/pid.cpp`:** Split `kf_rate` (FW proportional) vs `kf_boost` (Quad derivative), `int32_t` intermediate math, D-term on gyro measurement (seeded on mode change), conditional anti-windup, `low_throttle_zero_iterm` disabled on `FixedWing`, `dt_us` clamped `[100..20000 µs]`.
4. **`PR4` `core/mixer.cpp`:** `HAL_RODATA_FLASH` `Q10` (`>> 10`) tables for `Airplane`, `FlyingWing`, `VTail`, `TwinMotor`, `QuadX`, `Rover`, `Boat`, `SimpleVTOL`; separated motor/servo desaturation (QuadX yaw-first shedding + airmode; FlyingWing pitch priority; TwinMotor `diff_yaw = 0` below `thr_diff_min` or failsafe); `PASSTHRU` bypasses PID while STILL running `core/mixer` (banned on `Multirotor`).
5. **`PR5` `core/failsafe.cpp` + Flight FSM:** Explicit `uint8_t` state machine (`BOOT → SAFE_CLI → DISARMED → ARMED → FAILSAFE_HOLD → FAILSAFE_LATCHED`), 2-stage hysteresis (`250 ms` hold → latched `-4°` FW glide w/ `diff_yaw = 0`, `>= 5` valid frames to clear), 1-tick disarm on `arm_switch == OFF`, brownout fast-boot (stored gyro bias, never auto-arm), runtime optional-sensor gating.
6. **`PR6` `core/msp.cpp` + `libFuzzer`:** Transport-agnostic MSP v1 (+ v2 hook) via `etl::span`/`etl::expected` + 60 s ASan `libFuzzer` smoke.
7. **`PR7` `core/scheduler.h` + `test/safety_invariants/plant_6dof.hpp`:** Declarative `constexpr` Task Table (`uint32_t period_us` 4 kHz..35 min, `TaskClass`, `TaskFlags::AllowDeadlineSlip`, `consteval` `<= 75%` CPU cap, P2/P3 aging, `runs`/`late_count`, 4-state health quarantine `0.5s→8s` + 2-probe recovery, `#if USE_TASK_PROFILER`/`USE_CLI_NAMES`). ~130-LOC 6-DOF SIL verifying 4g hand-throw, 25°/40° turns (`< 3°` drift), `-4°` glide failsafe (`> 1.15 V_stall`), QuadX single-motor cut, and `<= 2.0°` RMS int/float parity.

---

## 3. Phase 0b — Autonomous Governance, Issue Solver & Pi 3B Merge Queue Gate

1. **\$0 GitHub App** via `workflow_run` + `pull_request_review` (NEVER `pull_request_target` with PR checkout):
   - `governance-gate`: enforces Protect-the-Referee zone, `<= 15 files / <= 600 LOC`, symlinks/submodules, and `OWNER` `APPROVED` review on exact `head.sha`.
   - `scripts/ai_review.py`: model-agnostic (`litellm` / OpenAI-compat + Anthropic adapter; configured via `AI_REVIEW_BASE_URL`, `AI_REVIEW_MODEL`, `AI_REVIEW_API_KEY`, + optional `FALLBACK_*`; starts on \$0 Gemini Free Tier; fail-closed; ZERO PR title/body/comments in prompt) + `scripts/eval_ai_model.py` (5+ adversarial attack PRs).
2. **`issue-solver.yml`:** Triggered ONLY by `ai-solve` label or `OWNER` issues; max 3 local build/test loops + **max 2 `ai-review` → coder feedback repair cycles**; `timeout-minutes: 15`; separate model/context from `ai-review`; opens normal PR into the 5-stage gauntlet.
3. **GitHub Merge Queue → Hardened Pi 3B Bench (`hil-bench.yml`):** Cold power-cycle (`uhubctl`/MOSFET), flash cloud-built attested binary (zero PR compile on Pi), verify `MSP_IDENT` SHA, live IMU variance, electrical `1000 µs` disarmed PWM loopback, `runs > 0`/`late_count == 0`, `timeout-minutes: 15` fail-fast, + cloud `Renode`/`simavr` in `ci.yml`.

---

## 4. Phase 2 — Owned Hardware Flight & Trust Proof

- `hal/rp2040/` (1-core cooperative, `GPIO3` `NINA_RESETN` LOW, `GPIO24` `INT_IMU` LOW before `I2C0`, 1 MHz/DMA `I2C0`, `pio_registry`, Slice 2 aliasing check) + `drivers/imu_lsm6dsox.cpp` (HPF off, soft-reset).
- `hal/avr/` (Timer1 2 MHz compare-ISR servo mux, WDT-safe EEPROM write, UART `ORE` clearing) + `drivers/imu_mpu6050.cpp`.
- RF RX driver matching user's parts spreadsheet; 1S brushed ESC `1000 µs` boot + `1500 ms` `ESC_INIT` + `motor_slew_up_per_s` + `motor_min_spin` (note: Nano RP2040 Connect `VIN` needs 5V boost BEC on 1S!).
- Publish 60 s unedited maiden-flight video (99 cm EPP plane) + RAM step-response plot + maturity matrix (`Compiled` → `HIL-Verified` → `Flight-Proven`) in `README.md`.

---

## 5. Phase 3 — UX & Library Adoption Multiplier

- `SO(3)` Auto-Align IMU wizard (`det=+1`, 24-rotation snap + gyro-sign check) + `!armed` stick cal/trim.
- Bundled static GitHub Pages WebSerial flasher (`Vite + Preact + Three + esptool-js + webdfu + stk500`, protected ~80-LOC `web/src/verified_fetch.ts` SHA-256 verifier, **non-Chromium 1-click `.uf2` & CLI fallback**, protected `test/web_invariants/`) + 3D configurator + 10 s deterministic SIL crash-log replay.
- Publish to **PlatformIO Registry** with 3 copy-paste examples (50-line plane, rover/boat, standalone 6-DOF SIL).

---

## 6. Phase 4 — Target & Navigation Expansion

- **Priority targets:** `RP2350` (shared `hal/rp2040/`, HW FPU), `STM32F405` (SpeedyBee/Matek F405 Wing) & `BlackPill F411` (`hal/stm32f4/`), `Linux / Pi Zero` (`hal/linux/` for rovers/boats/companion), `ESP32-C3/S3/C6`, `CH32V003` (`USE_MSP=0`, 64-bit virtual `SysTick`, `-DCPLUSPLUS`, `Config <= 128 B`).
- **Community targets:** `STM32F722/H743`, `AT32F435`, `Seeed XIAO nRF52840 Sense`, `Teensy 4.x`.
- **Features:** Optional Core 1 / FreeRTOS split, `CRSF`, `BMP280`, `UBX` (`PROTVER` negotiated) + `core/nav_fw.cpp`, `MSP DisplayPort`, `itcm_check.py`.
