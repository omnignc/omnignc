# OmniGNC

Clean-room freestanding C++23 Guidance, Navigation, and Control (GNC) library and firmware for airplanes, multirotors, rovers, and boats on resource-constrained MCUs.

## Architecture (Strict 4-Layer DAG)

1. `core/` -- Pure freestanding C++23 Data-In/Data-Out algorithms and primitives. Zero MCU headers, zero `hal_*` calls. Compiles standalone into `libomnignc_core.a`.
2. `drivers/` -- Bus-agnostic device drivers depending only on `core/` and `hal/hal.h`.
3. `hal/<arch>/` -- Thin C11/C++17 MCU shims implementing the frozen `hal/hal.h` v2.0 C ABI, plus `-std=gnu++23` `consteval` `board_validate.cpp` checks.
4. `board_manifests/*.json` -> `scripts/gen_boards.py` -> `boards/gen/<id>.h` and `boards/gen/envs.ini`.

## Target Maturity Matrix

| Target | Arch | Status | Notes |
| --- | --- | --- | --- |
| `native` | Host x86_64/arm64 | Walking Skeleton | ASan/UBSan + 100% coverage |
| `avr_nano` | ATmega328P (AVR) | Walking Skeleton | `avr-gcc 16.1.0`, `< 3 KB` flash |
| `avr_mega2560` | ATmega2560 (AVR) | Walking Skeleton | `avr-gcc 16.1.0` |
| `rp2040_connect` | RP2040 | Walking Skeleton | Slice 2 + NINA/IMU `consteval` checks |

## Build & Test Commands

```bash
# Regenerate board headers and PlatformIO board definitions
python3 scripts/gen_boards.py

# Run static architectural and hygiene fitness gates
python3 scripts/check_ascii_hygiene.py
python3 scripts/check_layering.py
python3 scripts/check_config_sizes.py
python3 scripts/check_macro_typos.py

# Build standalone core library and host tests (ASan + UBSan + coverage)
cmake -B build -DOMNIGNC_COVERAGE=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```
