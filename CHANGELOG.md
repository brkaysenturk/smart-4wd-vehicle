# Changelog

All notable changes to the STM32F103 & nRF24L01+ Glove-Controlled Smart Autonomous 4WD Vehicle project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.0.0] - 2026-11-22

### Added
- **STM32F103 & nRF24L01+ Dual-Node HAL Architecture (`firmware/`):**
  - `firmware/common/`: SSOT `config.h`, 11-byte packed `RfControlPacket_t`, single-precision `float` 2-state IMU Kalman + 1-second Tare calibration (`kalman_imu.c`), 5-sample median + 1D `[d, d_dot]` ultrasonic Kalman filter (`ultrasonic_filter.c`), deadzone/expo/`MIN_PWM`/`MAX_PWM`/slew-rate limiter, closed-loop PD ADAS braking, fixed-duty 3-button debounced manager, and complete vehicle state machine (`drive_control.c`).
  - `firmware/vehicle/`: Non-blocking STM32 HAL application (`vehicle_app.c`) with `TIM2` motor PWM, `TIM3` 50 Hz SG90 servo sweep, 5V-tolerant (`FT` `PB8`) `TIM4_CH3` Input Capture HC-SR04 measurement, `sprintf`-free `oled_ssd1306.c` cockpit UI, lighting (front park RGB/GYR, rear 2x red brake, rear 1x white reverse), and active buzzer patterns.
  - `firmware/glove/`: Non-blocking STM32 HAL transmitter (`glove_app.c`) with MPU-6050 I2C1 burst read, 1-second auto Tare calibration (`PC13` LED indicator), 100 Hz Kalman estimation, and 50 Hz RF transmission.
- **Bench Component Verification (`component_test/`):** Step-by-step pre-assembly test suite for LEDs, buzzer, servo, ultrasonic sensor, motors, and RF link.
- **Python Digital Twin & Native C99 Verification (`smart_4wd_vehicle/`, `tests/`):**
  - Exact Python mirror package (`smart_4wd_vehicle/`) and SSOT synchronization checks (`test_config_ssot_sync.py`).
  - Native GCC C99 (`-std=c99 -Wall -Wextra -Werror -Wdouble-promotion`) firmware unit test runner (`c_test_runner.c`, `test_c_firmware_native.py`).
- **300 DPI Technical Plots & SVG Diagrams (`analysis/`, `docs/`):**
  - 4 validation figures (`fig1`..`fig4`) via `analysis/generate_validation_plots.py`.
  - Architecture, power distribution, and state machine SVGs plus complete BOM/wiring and control documentation.
