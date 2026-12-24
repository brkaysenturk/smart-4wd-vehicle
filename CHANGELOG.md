# Changelog

All notable changes to the Smart 4WD Glove-Controlled Vehicle project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [2.0] - 2026-12-24

### Added
- **ESP32-WROOM-32 & ESP32-C3 SuperMini ESP-NOW Migration (`esp32/`, `smart_4wd_vehicle/espnow_protocol.py`):**
  - Replaced legacy STM32F103 + nRF24L01+ hardware architecture with dual-node ESP32-WROOM-32 (CP2102, 38-Pin, onboard 2.4 GHz PCB antenna) and boost-free ESP32-C3 SuperMini (`18650 + TP4056 + 470 uF`, `WIFI_POWER_11dBm`).
  - Implemented zero-external-library Arduino IDE sketches (`vehicle_esp32`, `glove_esp32`, `bench_test_esp32`) with optional `platformio.ini`, SSOT `esp32/common/` C99 mirrors verified by pytest, and connectionless 50 Hz 11-byte CRC-8 `ESP-NOW` (Channel 1, `~1-3 ms` latency).
- **Smooth Dual SG90 Servo Slew & OLED Anti-Tearing (`config.h`, `vehicle_esp32.ino`, `oled_ssd1306.c`):**
  - Added `SERVO_SLEW_DEG_PER_SEC = 80.0 deg/s` rate-limited dual servo control over `10..170 deg` (`SERVO_ANGLE_RIGHT_DEG = 10`, `SERVO_ANGLE_LEFT_DEG = 170`) with extended `8 x 1050 ms` sequential boot self-test and `1450/2450/1100 ms` scan settle windows.
  - Added `OLED_IsFlushBusy()` guard, `150 ms` (~6.7 Hz) refresh period, and automatic `400 kHz -> 100 kHz` I2C fallback on boot.
- **Glove I2C Bus Recovery, Mounting Frame Remap & Live Telemetry (`glove_esp32.ino`):**
  - Added `i2c_bus_recover()` (9-clock SDA unlock + 500 ms auto-retry), `+90 deg` Z-axis IMU mounting frame transform (`remap_imu_to_glove_frame`), and non-blocking 5 Hz USB Serial telemetry (`115200 baud`).
- **LM393 Motor-Idle Vibration Gate & Bench Suite (`wheel_odometry.c`, `component_test/`):**
  - Added `ENC_IDLE_GATE_HOLD_MS = 250 ms` per-channel vibration gate after motor stop, `ENC_MIN_PULSE_INTERVAL_US = 5000 us` glitch rejection, and `FALLING` edge interrupts on `GPIO 36/39`.

### Changed
- **Final Field-Calibrated Hardware Pinouts (17 Vehicle GPIOs, 5 Glove GPIOs):**
  - Vehicle (`pins_vehicle.h`): Motors `PWMA=25`, `PWMB=14`, `AIN1/AIN2=26/27`, `BIN1/BIN2=13/32`; Servos `18/19`; HC-SR04 `TRIG 16/17`, `ECHO 34/35` (`1k/2k` dividers); LM393 `36/39`; OLED `21/22`; Passive Buzzer `23`. External park/brake/reverse LEDs disabled in final build.
  - Glove (`pins_glove.h`): MPU-6050 `SDA=6 / SCL=10`; Buttons `Mode=3`, `Up=1`, `Down=4`; strapping pins `GPIO 2, 8, 9` left free (`PIN_CALIB_LED = -1`).
- **4WD Skid-Steer Field Calibration (`config.h`, `config.py`):**
  - Updated `WHEEL_TRACK_WIDTH_CM = 28.00 cm` (effective 4WD skid-steer track), `PWM_SLEW_RATE_PER_SEC = 2200.0`, `AUTO_TURN_SPEED_PCT = 90%`, `AUTO_TURN_DURATION_MS = 1150 ms`, `AUTO_REVERSE_ESCAPE_MS = 480 ms`, `PARK_MANEUVER_SPEED_PCT = 70%`, and `PARK_T1/T3 = 950 ms`.
- **Full Digital Twin, Tests, Visuals & Release Standardization:**
  - Synced Python digital twin, expanded `test_config_consistency.py`, updated native C99/pytest suites (`17 passed`), regenerated v2.0 English & Turkish vector SVG diagrams and 300 DPI validation plots, updated `docs/`, `component_test/`, `AGENTS.md`, `.gitattributes`, and `.gitignore`, and removed stray `.zip` archives.

## [1.3.0] - 2026-11-25

### Added
- **32-bit TIM4 Microsecond Clock & Hybrid M/T Odometry (`wheel_odometry.c`, `odometry.py`, `main.c`, `vehicle_app.c`):**
  - Extended 16-bit `TIM4` with `VehicleApp_OnTim4OverflowISR` and `get_monotonic_us()` to eliminate 65.5 ms wrap-around glitch errors; added `has_pulse` flags and `volatile` ISR fields.
  - Added hybrid `1/T` inter-pulse velocity estimation with `ENC_PULSE_TIMEOUT_US` decay, `heading_deg` yaw angle integration (`WHEEL_TRACK_WIDTH_CM = 14.50`), dual-channel encoder health guard (`WheelOdometry_IsDualHealthy`), and PI straight-line synchronization (`ENC_SYNC_KI = 6.00`).
- **IMU Adaptive-R Shock Rejection & Stillness Calibration (`kalman_imu.c`, `filters.py`, `glove_app.c`):**
  - Added `KalmanIMU_UpdateAdaptive()` (`25x R` scaling when `| ||a|| - 1g | > 0.15 g`), covariance symmetry enforcement, stillness-gated `GloveCalib` (`GLOVE_CALIB_MAX_GYRO_DPS = 12.0`, `GLOVE_CALIB_MIN_SAMPLES = 20`) with automatic retry, runtime Speed+/- 1 s hold re-tare, and fault handling when `g_imu_ok == false`.
- **Safe Re-Arming, CRC-8 RF Verification & Time-Sliced OLED (`rf_protocol.h`, `nrf24l01.c`, `oled_ssd1306.c`, `drive_control.c`):**
  - Upgraded 11-byte RF packet verification from XOR to CRC-8 (init `0x5A`, poly `0x07`), enforced `RF_FLAG_CALIBRATED`, and added bounded RX FIFO draining (`NRF24_RxFifoEmpty`).
  - Added neutral/0% re-arming latch (`armed`) after boot and 500 ms failsafe, TB6612FNG Short-Brake (`emergency_brake`), and time-sliced 1-page/10 ms OLED flushing (`OLED_PrepareCockpit` + `OLED_FlushNextPage`).

### Changed
- **Lookahead PD ADAS, Hysteresis & Soft-Knee PWM (`drive_control.c`, `controller.py`):**
  - Fixed `Kp` cancellation in PD ADAS using lookahead distance (`eff_dist = dist_cm - 0.5 * ADAS_KD * v`, `ADAS_KP = 1.00`), added `3.0 cm` unblocking hysteresis, bypassed slew-rate lag on emergency brake, added `[0.01..0.08]` soft-knee PWM transition, differential desaturation, and `0%` Cruise steering lock.
- **Ultrasonic Open-Space Unstick & Servo Invalidation (`ultrasonic_filter.c`, `vehicle_app.c`):**
  - Added consecutive `> 400 cm` / `35 ms` echo timeout confirmation (`US_OPEN_SPACE_CONFIRM_COUNT = 2`), continuous white-acceleration `Q` (`KF_DIST_Q_VEL = 1200.0`), and `UltrasonicPipeline_Invalidate()` on servo angle transitions.
- **3S LiPo Power Architecture & 6V TT Motor Protection (`config.h`, `config.py`, `hardware_bom_and_wiring.md`):**
  - Added 3S LiPo voltage thresholds (`BATTERY_NOMINAL_V = 11.1`, `BATTERY_MAX_V = 12.6`, `BATTERY_MIN_V = 9.9`), recalibrated `MIN_PWM = 250`, `MAX_PWM = 540`, and `PWM_SLEW_RATE_PER_SEC = 1500.0` (~6.0V nominal effective motor voltage), and updated BOM, 25V bulk capacitors, inline 5A-10A fuse, XT60, 3.5V/cell alarm, SVG power diagram, and validation figures.
- **Mode 3 & Mode 4 Autonomy Hardening:**
  - Added PD slowdown in `AUTO_DRIVE_FORWARD`, longer servo settle windows (`450/600/320 ms`), encoder-assisted `90/180 deg` turns, mandatory `<= 25 cm` first-wall verification in Mode 4, pre-positioned rear servo before `T1`, and disabled straight sync during `T1/T3` curves.
  - Updated SVG diagrams (`v1.3`), 300 DPI validation figures, `control_and_signal_processing.md`, and expanded C99/pytest verification suite (`14 passed`).

### Fixed
- Fixed relative `#include` path in `stm32/glove/Core/Src/nrf24l01.c` (`../../../vehicle/Core/Src/nrf24l01.c`) and moved `g_last_pkt_copy` into `VehicleFSM_t` for full reentrancy.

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
