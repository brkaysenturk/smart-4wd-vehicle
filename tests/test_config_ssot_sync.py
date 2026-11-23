"""SSOT config.h <-> config.py tutarlilik, FPU-free C kurali ve sifir LaTeX denetimleri."""

from pathlib import Path
import re

from smart_4wd_vehicle.config import CONFIG

ROOT = Path(__file__).resolve().parents[1]


def _parse_c_defines(header_path: Path) -> dict[str, float]:
    text = header_path.read_text(encoding="utf-8")
    values: dict[str, float] = {}
    pattern = re.compile(r"^\s*#define\s+([A-Z0-9_]+)\s+([0-9]+(?:\.[0-9]+)?)[fFuU]?\b", re.MULTILINE)
    for m in pattern.finditer(text):
        values[m.group(1)] = float(m.group(2))
    return values


def test_config_h_and_python_ssot_match() -> None:
    c_defs = _parse_c_defines(ROOT / "firmware" / "common" / "config.h")

    mapping = {
        "GLOVE_CALIB_DURATION_MS": CONFIG.timing.glove_calib_duration_ms,
        "IMU_SAMPLE_PERIOD_MS": CONFIG.timing.imu_sample_period_ms,
        "RF_TX_PERIOD_MS": CONFIG.timing.rf_tx_period_ms,
        "FAILSAFE_TIMEOUT_MS": CONFIG.timing.failsafe_timeout_ms,
        "ULTRASONIC_PERIOD_MS": CONFIG.timing.ultrasonic_period_ms,
        "ULTRASONIC_PINGPONG_MS": CONFIG.timing.ultrasonic_pingpong_ms,
        "OLED_REFRESH_PERIOD_MS": CONFIG.timing.oled_refresh_period_ms,
        "BTN_DEBOUNCE_MS": CONFIG.timing.btn_debounce_ms,
        "SELFTEST_STEP_MS": CONFIG.timing.selftest_step_ms,
        "KF_IMU_Q_ANGLE": CONFIG.filters.kf_imu_q_angle,
        "KF_IMU_Q_BIAS": CONFIG.filters.kf_imu_q_bias,
        "KF_IMU_R_MEASURE": CONFIG.filters.kf_imu_r_measure,
        "MEDIAN_WINDOW_SIZE": CONFIG.filters.median_window_size,
        "US_MIN_VALID_CM": CONFIG.filters.us_min_valid_cm,
        "US_MAX_VALID_CM": CONFIG.filters.us_max_valid_cm,
        "KF_DIST_Q_POS": CONFIG.filters.kf_dist_q_pos,
        "KF_DIST_Q_VEL": CONFIG.filters.kf_dist_q_vel,
        "KF_DIST_R_MEAS": CONFIG.filters.kf_dist_r_meas,
        "ENC_SLOTS_PER_REV": CONFIG.odometry.enc_slots_per_rev,
        "WHEEL_DIAMETER_CM": CONFIG.odometry.wheel_diameter_cm,
        "WHEEL_CIRCUMFERENCE_CM": CONFIG.odometry.wheel_circumference_cm,
        "ENC_MIN_PULSE_INTERVAL_US": CONFIG.odometry.enc_min_pulse_interval_us,
        "ENC_VEL_EMA_ALPHA": CONFIG.odometry.enc_vel_ema_alpha,
        "ENC_SYNC_KP": CONFIG.odometry.enc_sync_kp,
        "ENC_SYNC_MAX_PWM_TRIM": CONFIG.odometry.enc_sync_max_pwm_trim,
        "ADAS_ENGAGE_DIST_CM": CONFIG.control.adas_engage_dist_cm,
        "ADAS_REF_DIST_CM": CONFIG.control.adas_ref_dist_cm,
        "ADAS_CRITICAL_DIST_CM": CONFIG.control.adas_critical_dist_cm,
        "ADAS_KP": CONFIG.control.adas_kp,
        "ADAS_KD": CONFIG.control.adas_kd,
        "DEADZONE_PITCH_DEG": CONFIG.control.deadzone_pitch_deg,
        "DEADZONE_ROLL_DEG": CONFIG.control.deadzone_roll_deg,
        "MAX_TILT_DEG": CONFIG.control.max_tilt_deg,
        "EXPO_FACTOR": CONFIG.control.expo_factor,
        "PWM_TIMER_PERIOD": CONFIG.control.pwm_timer_period,
        "MIN_PWM": CONFIG.control.min_pwm,
        "MAX_PWM": CONFIG.control.max_pwm,
        "PWM_SLEW_RATE_PER_SEC": CONFIG.control.pwm_slew_rate_per_sec,
        "CRUISE_SPEED_STEP_PCT": CONFIG.control.cruise_speed_step_pct,
        "CRUISE_MAX_SPEED_PCT": CONFIG.control.cruise_max_speed_pct,
        "PARK_LED_GREEN_CM": CONFIG.control.park_led_green_cm,
        "PARK_LED_YELLOW_CM": CONFIG.control.park_led_yellow_cm,
        "PARK_BEEP_MIN_MS": CONFIG.control.park_beep_min_ms,
        "PARK_BEEP_MAX_MS": CONFIG.control.park_beep_max_ms,
        "REVERSE_BEEP_PERIOD_MS": CONFIG.control.reverse_beep_period_ms,
        "FAILSAFE_BEEP_PERIOD_MS": CONFIG.control.failsafe_beep_period_ms,
        "BRAKE_LIGHT_HOLD_MS": CONFIG.control.brake_light_hold_ms,
        "SERVO_ANGLE_RIGHT_DEG": CONFIG.modes.servo_angle_right_deg,
        "SERVO_ANGLE_CENTER_DEG": CONFIG.modes.servo_angle_center_deg,
        "SERVO_ANGLE_LEFT_DEG": CONFIG.modes.servo_angle_left_deg,
        "AUTO_CRUISE_SPEED_PCT": CONFIG.modes.auto_cruise_speed_pct,
        "AUTO_OBSTACLE_STOP_CM": CONFIG.modes.auto_obstacle_stop_cm,
        "PARK_MIN_GAP_CM": CONFIG.modes.park_min_gap_cm,
        "PARK_T1_BACK_RIGHT_MS": CONFIG.modes.park_t1_back_right_ms,
        "PARK_T2_BACK_STRAIGHT_MS": CONFIG.modes.park_t2_back_straight_ms,
        "PARK_T3_BACK_LEFT_MS": CONFIG.modes.park_t3_back_left_ms,
        "PARK_T4_FORWARD_ALIGN_MS": CONFIG.modes.park_t4_forward_align_ms,
        "RF_CHANNEL": CONFIG.modes.rf_channel,
        "RF_PAYLOAD_SIZE": CONFIG.modes.rf_payload_size,
    }

    for key, py_val in mapping.items():
        assert key in c_defs, f"{key} config.h icinde bulunamadi"
        assert abs(c_defs[key] - float(py_val)) < 1e-4, (
            f"{key} uyusmazligi: C={c_defs[key]} Python={py_val}"
        )


def test_firmware_has_no_double_no_sprintf_and_no_hal_delay_in_loops() -> None:
    c_files = list((ROOT / "firmware").rglob("*.c")) + list((ROOT / "firmware").rglob("*.h"))
    assert len(c_files) > 0

    for path in c_files:
        text = path.read_text(encoding="utf-8")
        assert not re.search(r"\bdouble\b", text), f"{path} icinde yasak 'double' tespit edildi"
        assert not re.search(r"\bsn?printf\s*\(", text), (
            f"{path} icinde yasak sprintf/snprintf cagrisi tespit edildi"
        )

    for app_path in [
        ROOT / "firmware" / "vehicle" / "Core" / "Src" / "vehicle_app.c",
        ROOT / "firmware" / "vehicle" / "Core" / "Src" / "main.c",
        ROOT / "firmware" / "glove" / "Core" / "Src" / "glove_app.c",
        ROOT / "firmware" / "glove" / "Core" / "Src" / "main.c",
    ]:
        text = app_path.read_text(encoding="utf-8")
        assert not re.search(r"\bHAL_Delay\s*\(", text), (
            f"Ana dongude/uygulamada HAL_Delay cagrisi yasaktir: {app_path}"
        )


def test_no_latex_or_dollar_signs_anywhere() -> None:
    patterns = ["*.md", "*.c", "*.h", "*.py"]
    for pat in patterns:
        for path in ROOT.rglob(pat):
            if "venv" in path.parts or ".git" in path.parts:
                continue
            if path.name == "test_config_ssot_sync.py":
                continue
            text = path.read_text(encoding="utf-8")
            assert "$" not in text, f"{path} icinde yasak '$' karakteri bulundu"
