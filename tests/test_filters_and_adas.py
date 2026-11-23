"""Kalman IMU, Medyan+1D Kalman Ultrasonik, LM393 Odometri, PD ADAS ve Deadzone/Expo testleri."""

import math
import random

from smart_4wd_vehicle import (
    CONFIG,
    GloveCalibration,
    KalmanIMU,
    UltrasonicPipeline,
    WheelOdometry,
    apply_deadzone_and_expo,
    compute_adas_throttle_scale,
    map_norm_to_pwm,
    slew_limit,
)


def test_glove_tare_calibration_and_kalman_convergence() -> None:
    cal = GloveCalibration()
    theta_rad = math.radians(8.0)
    ax = -math.sin(theta_rad)
    az = math.cos(theta_rad)
    for _ in range(100):
        cal.add_sample(ax, 0.0, az, 0.0, 2.0)
    assert cal.finalize()
    assert abs(cal.tare_pitch_deg - 8.0) < 0.2
    assert abs(cal.gyro_bias_y_dps - 2.0) < 1e-6

    kf = KalmanIMU()
    kf.reset(0.0)
    rng = random.Random(42)
    est = 0.0
    true_angle = 0.0
    for step in range(250):
        rate = 22.0 if step < 100 else 0.0
        true_angle += rate * 0.01
        noisy_acc = true_angle + rng.gauss(0.0, 1.5)
        est = kf.update(noisy_acc, rate + 1.2, 0.01)
    assert abs(est - 22.0) < 1.2


def test_ultrasonic_median_filters_spikes_and_estimates_approach_speed() -> None:
    pipe = UltrasonicPipeline(initial_cm=120.0)
    rng = random.Random(7)
    d_true = 120.0
    state = None
    for step in range(45):
        raw = d_true + rng.gauss(0.0, 0.8)
        if step in (8, 17, 29):
            raw = 0.0
        if step == 22:
            raw = 380.0
        state = pipe.step(raw, 0.04)
        d_true -= 1.2

    assert state is not None
    assert abs(state.filtered_cm - d_true) < 10.0
    assert 15.0 < state.approach_speed_cms < 45.0


def test_lm393_odometry_glitch_rejection_and_sync_trim() -> None:
    odom = WheelOdometry()
    t_us = 10_000
    assert odom.on_pulse_isr(False, 1, t_us)
    assert not odom.on_pulse_isr(False, 1, t_us + 400)  # < 1500 us glitch reddi
    assert odom.ticks_left == 1

    # 1 tam tur = 20 yarik = 20.4204 cm
    for i in range(1, 20):
        t_us += 25_000
        odom.on_pulse_isr(False, 1, t_us)
        odom.on_pulse_isr(True, 1, t_us)
        if i % 2 == 0:
            odom.on_pulse_isr(True, 1, t_us + 5000)

    odom.update(0.50)
    assert odom.active
    assert odom.vel_right_cms > odom.vel_left_cms
    assert odom.total_distance_cm > 20.0

    trim = odom.compute_sync_trim(throttle_norm=0.5, steer_norm=0.0)
    assert 0.0 < trim <= CONFIG.odometry.enc_sync_max_pwm_trim
    assert odom.compute_sync_trim(throttle_norm=0.5, steer_norm=0.3) == 0.0


def test_closed_loop_pd_adas_early_braking_with_high_speed() -> None:
    scale_slow, active_slow, blk_slow = compute_adas_throttle_scale(40.0, 5.0)
    scale_fast, active_fast, blk_fast = compute_adas_throttle_scale(40.0, 60.0)

    assert active_slow and active_fast
    assert not blk_slow and not blk_fast
    assert scale_fast < scale_slow

    scale_crit, active_crit, blk_crit = compute_adas_throttle_scale(
        CONFIG.control.adas_critical_dist_cm - 1.0, 10.0
    )
    assert scale_crit == 0.0
    assert active_crit and blk_crit


def test_deadzone_expo_min_max_pwm_and_slew_limiter() -> None:
    assert apply_deadzone_and_expo(11.9) == 0.0
    assert apply_deadzone_and_expo(-12.0) == 0.0
    low = apply_deadzone_and_expo(20.0)
    mid = apply_deadzone_and_expo(30.0)
    high = apply_deadzone_and_expo(45.0)
    assert 0.0 < low < mid < high <= 1.0

    assert map_norm_to_pwm(0.005) == 0.0
    assert map_norm_to_pwm(0.02) >= CONFIG.control.min_pwm
    assert map_norm_to_pwm(1.0) == CONFIG.control.max_pwm
    assert map_norm_to_pwm(-1.0) == -CONFIG.control.max_pwm

    stepped = slew_limit(0.0, 720.0, CONFIG.control.pwm_slew_rate_per_sec, 0.01)
    assert abs(stepped - 18.0) < 1e-6
