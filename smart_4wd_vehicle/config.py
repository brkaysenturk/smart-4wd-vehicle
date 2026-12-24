"""esp32/common/config.h ile birebir senkronize merkezi konfigurasyon (SSOT)."""

from dataclasses import dataclass


@dataclass(frozen=True)
class TimingConfig:
    glove_calib_duration_ms: int = 1000
    imu_sample_period_ms: int = 10
    espnow_tx_period_ms: int = 20
    failsafe_timeout_ms: int = 500
    ultrasonic_period_ms: int = 60
    ultrasonic_pingpong_ms: int = 30
    control_loop_period_ms: int = 10
    oled_refresh_period_ms: int = 150
    btn_debounce_ms: int = 35
    selftest_step_ms: int = 1050


@dataclass(frozen=True)
class FilterConfig:
    kf_imu_q_angle: float = 0.001
    kf_imu_q_bias: float = 0.003
    kf_imu_r_measure: float = 0.030
    kf_imu_accel_gate_g: float = 0.15
    kf_imu_accel_r_mult: float = 25.0
    glove_calib_max_gyro_dps: float = 12.0
    glove_calib_min_samples: int = 20
    median_window_size: int = 5
    us_min_valid_cm: float = 2.0
    us_max_valid_cm: float = 400.0
    kf_dist_q_pos: float = 0.25
    kf_dist_q_vel: float = 1200.0
    kf_dist_r_meas: float = 4.00
    us_open_space_confirm_count: int = 2
    us_echo_timeout_ms: int = 35


@dataclass(frozen=True)
class OdometryConfig:
    enc_slots_per_rev: int = 20
    wheel_diameter_cm: float = 6.50
    wheel_circumference_cm: float = 20.4204
    wheel_track_width_cm: float = 28.00
    enc_min_pulse_interval_us: int = 5000
    enc_idle_gate_hold_ms: int = 250
    enc_pulse_timeout_us: int = 250000
    enc_vel_ema_alpha: float = 0.25
    enc_sync_kp: float = 2.20
    enc_sync_ki: float = 6.00
    enc_sync_max_pwm_trim: float = 80.0


@dataclass(frozen=True)
class ControlConfig:
    adas_engage_dist_cm: float = 55.0
    adas_ref_dist_cm: float = 20.0
    adas_critical_dist_cm: float = 18.0
    adas_kp: float = 1.00
    adas_kd: float = 0.85
    adas_hysteresis_cm: float = 3.0
    battery_nominal_v: float = 11.1
    battery_max_v: float = 12.6
    battery_min_v: float = 9.9
    deadzone_pitch_deg: float = 12.0
    deadzone_roll_deg: float = 12.0
    max_tilt_deg: float = 45.0
    expo_factor: float = 0.45
    pwm_timer_period: int = 999
    min_pwm: int = 250
    max_pwm: int = 540
    pwm_slew_rate_per_sec: float = 2200.0
    cruise_speed_step_pct: int = 10
    cruise_max_speed_pct: int = 100
    joystick_min_cap_pct: int = 40
    joystick_max_cap_pct: int = 100
    joystick_cap_step_pct: int = 10
    auto_speed_low_pct: int = 40
    auto_speed_mid_pct: int = 50
    auto_speed_high_pct: int = 65
    park_led_green_cm: float = 50.0
    park_led_yellow_cm: float = 25.0
    park_beep_min_ms: int = 80
    park_beep_max_ms: int = 700
    reverse_beep_period_ms: int = 350
    failsafe_beep_period_ms: int = 250
    brake_light_hold_ms: int = 300
    buzzer_tone_freq_hz: int = 2500


@dataclass(frozen=True)
class ModeConfig:
    servo_angle_right_deg: int = 10
    servo_angle_center_deg: int = 90
    servo_angle_left_deg: int = 170
    servo_min_pulse_us: int = 500
    servo_max_pulse_us: int = 2400
    servo_slew_deg_per_sec: float = 80.0
    auto_cruise_speed_pct: int = 50
    auto_turn_speed_pct: int = 90
    auto_obstacle_stop_cm: float = 32.0
    auto_brake_wait_ms: int = 250
    auto_servo_settle_ms: int = 1450
    auto_servo_sweep180_ms: int = 2450
    auto_servo_recenter_ms: int = 1100
    auto_turn_target_deg: float = 90.0
    auto_turn_duration_ms: int = 1150
    auto_reverse_escape_ms: int = 480
    park_search_speed_pct: int = 38
    park_maneuver_speed_pct: int = 70
    park_side_wall_max_cm: float = 25.0
    park_gap_min_depth_cm: float = 35.0
    park_gap_hysteresis_cm: float = 3.0
    park_min_gap_cm: float = 32.0
    park_min_gap_time_ms: int = 900
    park_turn_target_deg: float = 42.0
    park_t1_back_right_ms: int = 950
    park_t2_back_straight_ms: int = 550
    park_t3_back_left_ms: int = 950
    park_t4_forward_align_ms: int = 300
    espnow_channel: int = 1
    espnow_payload_size: int = 11


@dataclass(frozen=True)
class VehicleConfig:
    timing: TimingConfig = TimingConfig()
    filters: FilterConfig = FilterConfig()
    odometry: OdometryConfig = OdometryConfig()
    control: ControlConfig = ControlConfig()
    modes: ModeConfig = ModeConfig()


CONFIG = VehicleConfig()
