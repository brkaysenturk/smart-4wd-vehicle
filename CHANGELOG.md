# Changelog

All notable changes to the STM32F103 & nRF24L01+ Glove-Controlled Smart Autonomous 4WD Vehicle project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.2.0] - 2026-11-24

### Added
- **Categorized Test Suite & Consistency Contract (`tests/{control,firmware,platform}/`):** Organized Python and native C99 tests into domain directories and renamed the SSOT verifier to `tests/platform/test_config_consistency.py` (`13 passed`).

### Changed
- **Firmware Directory Standardization (`stm32/`):** Renamed `firmware/` to `stm32/` across C sources, native GCC C test runners, documentation, and CI (`test` + `firmware` workflow jobs).
- **Cross-Repository Template & Asset Alignment (`docs/`, dotfiles, `.github/workflows/ci.yml`):** Renamed architecture, flowchart, and power diagrams to `smart_4wd_vehicle_{architecture,flowchart,power}.svg`, standardized `CITATION.cff` keywords, and aligned `README.md`, `AGENTS.md`, `.gitattributes`, `.vscode/settings.json`, `ruff.toml`, and `setup_env.bat`.

## [1.1.0] - 2026-11-24

### Added
- **Dual HC-SR04 + Dual SG90 Servo Upgrade (`stm32/vehicle/`, `stm32/common/`):**
  - Added rear ultrasonic sensor on 5V-tolerant `PB9` (`TIM4_CH4` Input Capture) and rear SG90 servo on `PB1` (`TIM3_CH4` 50 Hz), relocating `NRF_CE` to `PB3` and `REAR_TRIG` to `PB4` under SWD-Only (`__HAL_AFIO_REMAP_SWJ_NOJTAG()`).
  - Implemented 30 ms sequential ping-pong triggering (`ULTRASONIC_PINGPONG_MS`) to eliminate acoustic crosstalk and sequential dual-servo self-test to halve peak 5V buck current draw.
  - Enabled bidirectional closed-loop PD ADAS braking (`adas_forward_blocked` & `adas_reverse_blocked`), real distance-based rear parking alerts in reverse, and rear obstacle protection during Mode 3 escape and Mode 4 parallel parking (`T1/T2/T3`).
- **2x LM393 (FC-03) Optical Wheel Encoder Odometry (`wheel_odometry.c`, `odometry.py`):**
  - Activated `PB10` (`EXTI10`) and `PB11` (`EXTI11`) rising-edge interrupts with 1500 us optical glitch rejection.
  - Added 100 Hz EMA wheel speed estimation, straight-line PWM synchronization trim (`ENC_SYNC_KP`, `ENC_SYNC_MAX_PWM_TRIM`), distance-based Mode 4 parallel parking gap measurement (`PARK_MIN_GAP_CM = 32.0`), and live `ON/ARK CM` + `CM/S` telemetry on `oled_ssd1306.c`.

## [1.0.0] - 2026-11-22

### Added
- **STM32F103 & nRF24L01+ Dual-Node HAL Architecture (`stm32/`):**
  - `stm32/common/`: SSOT `config.h`, 11-byte packed `RfControlPacket_t`, single-precision `float` 2-state IMU Kalman + 1-second Tare calibration (`kalman_imu.c`), 5-sample median + 1D `[d, d_dot]` ultrasonic Kalman filter (`ultrasonic_filter.c`), deadzone/expo/`MIN_PWM`/`MAX_PWM`/slew-rate limiter, closed-loop PD ADAS braking, fixed-duty 3-button debounced manager, and complete vehicle state machine (`drive_control.c`).
  - `stm32/vehicle/` & `stm32/glove/`: Non-blocking STM32 HAL applications, `sprintf`-free OLED cockpit UI, and MPU-6050 14-byte burst driver.
- **Bench Component Verification (`component_test/`), Python Digital Twin (`smart_4wd_vehicle/`), Native C99 Tests (`tests/`), and 300 DPI Validation Plots (`analysis/`).**
