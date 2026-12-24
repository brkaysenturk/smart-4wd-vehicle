"""Kalman IMU, Medyan+1D Kalman Ultrasonik, LM393 M/T Odometri, PD ADAS, CRC-8 ve Expo testleri."""

from dataclasses import replace
import math
import random

from smart_4wd_vehicle import (
    CONFIG,
    DriveMode,
    GloveCalibration,
    KalmanIMU,
    EspNowControlPacket,
    UltrasonicPipeline,
    WheelOdometry,
    apply_deadzone_and_expo,
    compute_adas_throttle_scale,
    map_norm_to_pwm,
    slew_limit,
)


def test_glove_tare_calibration_stillness_and_adaptive_kalman() -> None:
    # Hareketli ornekler reddedilmeli ve yetersiz ornekte finalize basarisiz olmali
    cal_bad = GloveCalibration()
    for _ in range(15):
        cal_bad.add_sample(0.0, 0.0, 1.0, 0.0, 0.0)
    for _ in range(30):
        cal_bad.add_sample(0.0, 0.0, 1.0, 25.0, 0.0)
    assert cal_bad.rejected_count == 30
    assert not cal_bad.finalize()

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
        est = kf.update(noisy_acc, rate + 1.2, 0.01, accel_mag_g=1.0)
    assert abs(est - 22.0) < 1.2

    # Dogrusal el ivmesi sokunda (1.6g) Adaptive R sahte ivmeolcer acisini bastirmali
    before_shock = kf.angle_deg
    after_shock = kf.update(before_shock + 30.0, 0.0, 0.01, accel_mag_g=1.6)
    assert abs(after_shock - before_shock) < 0.5


def test_ultrasonic_median_open_space_unstick_and_servo_invalidate() -> None:
    pipe = UltrasonicPipeline(initial_cm=120.0)
    rng = random.Random(7)
    d_true = 120.0
    dt = CONFIG.timing.ultrasonic_period_ms * 0.001
    state = None
    for step in range(35):
        raw = d_true + rng.gauss(0.0, 0.8)
        if step in (8, 17, 29):
            raw = 0.0
        if step == 22:
            raw = 380.0
        state = pipe.step(raw, dt)
        d_true -= 1.8

    assert state is not None
    assert abs(state.filtered_cm - d_true) < 10.0
    assert 15.0 < state.approach_speed_cms < 50.0

    # 15 cm'de takiliyken ardisik acik alan (> 400 cm) gelince filtre kilitli kalmamali
    pipe_stuck = UltrasonicPipeline(initial_cm=15.0)
    for _ in range(5):
        pipe_stuck.step(15.0, dt)
    for _ in range(6):
        st_open = pipe_stuck.step(450.0, dt)
    assert st_open.measurement_valid
    assert st_open.filtered_cm > 100.0

    # Servo acisi degistiginde invalidate() eski gecmisi temizlemeli
    pipe_stuck.step(15.0, dt)
    pipe_stuck.invalidate()
    st_timeout = pipe_stuck.step(450.0, dt)
    assert st_timeout.filtered_cm >= CONFIG.filters.us_max_valid_cm - 1e-3
    st_fresh = pipe_stuck.step(85.0, dt)
    assert abs(st_fresh.filtered_cm - 85.0) < 1e-6
    assert st_fresh.approach_speed_cms == 0.0


def test_lm393_odometry_mt_velocity_wrap_and_dual_health() -> None:
    odom = WheelOdometry()
    # now_us == 0 kenar durumu, 32-bit tasma ve 5000 us alti titresim glitch reddi
    assert odom.on_pulse_isr(False, 1, 0)
    assert not odom.on_pulse_isr(False, 1, 500)
    assert not odom.on_pulse_isr(False, 1, 3500)
    assert odom.on_pulse_isr(False, 1, 0xFFFFFF00)
    assert not odom.on_pulse_isr(False, 1, 0x00000100)  # 512 us < 5000 us -> red

    # Motor dururken kanal bazli titresim kilidi ve atalet tutma suresi testi
    odom_gate = WheelOdometry()
    odom_gate.set_motor_active(False, False)
    assert not odom_gate.on_pulse_isr(False, 1, 10_000)
    assert not odom_gate.on_pulse_isr(True, 1, 10_000)
    assert odom_gate.ticks_left == 0 and odom_gate.ticks_right == 0

    odom_gate.set_motor_active(True, False)
    assert odom_gate.on_pulse_isr(False, 1, 20_000)
    assert not odom_gate.on_pulse_isr(True, 1, 20_000)
    assert odom_gate.ticks_left == 1 and odom_gate.ticks_right == 0

    odom_gate.set_motor_active(False, False)
    odom_gate.update(0.15)
    assert odom_gate.on_pulse_isr(False, 1, 170_000)
    assert odom_gate.ticks_left == 2

    odom_gate.update(0.15)
    assert not odom_gate.on_pulse_isr(False, 1, 320_000)
    assert odom_gate.ticks_left == 2

    # Sabit 30 cm/s hizda 100 Hz M/T (1/T) hiz kestiriminde testere disi salinim olmamali
    odom_mt = WheelOdometry()
    cm_per_tick = CONFIG.odometry.wheel_circumference_cm / CONFIG.odometry.enc_slots_per_rev
    period_us = int(round((cm_per_tick / 30.0) * 1_000_000.0))
    next_l = period_us
    next_r = period_us + 7000
    vels = []
    for step in range(1, 150):
        t_us = step * 10_000
        if t_us >= next_l:
            odom_mt.on_pulse_isr(False, 1, next_l)
            next_l += period_us
        if t_us >= next_r:
            odom_mt.on_pulse_isr(True, 1, next_r)
            next_r += period_us
        odom_mt.update(0.01)
        if step > 80:
            vels.append(odom_mt.vehicle_speed_cms)

    assert max(vels) - min(vels) < 2.0
    assert abs(sum(vels) / len(vels) - 30.0) < 2.0

    # Tek enkoder kopukken sync_trim guvenli sekilde 0 olmali
    odom_one = WheelOdometry()
    t = 10_000
    for _ in range(10):
        t += 25_000
        odom_one.on_pulse_isr(True, 1, t)
    odom_one.update(0.25)
    assert not odom_one.is_dual_healthy()
    assert odom_one.compute_sync_trim(0.5, 0.0) == 0.0

    # Iki enkoder saglikli ve sag hizliyken pozitif PI trim uretmeli
    odom_pi = WheelOdometry()
    t = 10_000
    for i in range(1, 20):
        t += 25_000
        odom_pi.on_pulse_isr(False, 1, t)
        odom_pi.on_pulse_isr(True, 1, t)
        if i % 2 == 0:
            odom_pi.on_pulse_isr(True, 1, t + 5000)
    odom_pi.update(0.50)
    assert odom_pi.is_dual_healthy()
    trim = odom_pi.compute_sync_trim_pi(0.5, 0.0, odom_pi.dist_right_cm - odom_pi.dist_left_cm)
    assert 0.0 < trim <= CONFIG.odometry.enc_sync_max_pwm_trim
    assert odom_pi.compute_sync_trim(0.5, 0.3) == 0.0


def test_closed_loop_pd_adas_kp_monotonicity_and_hysteresis() -> None:
    scale_slow, active_slow, blk_slow = compute_adas_throttle_scale(40.0, 5.0)
    scale_fast, active_fast, blk_fast = compute_adas_throttle_scale(40.0, 60.0)

    assert active_slow and active_fast
    assert not blk_slow and not blk_fast
    assert scale_fast < scale_slow

    # Kp artirildiginda frenleme guclenmeli (scale azalmali)
    cfg_hi_kp = replace(CONFIG, control=replace(CONFIG.control, adas_kp=2.0))
    scale_kp_lo, _, _ = compute_adas_throttle_scale(45.0, 20.0, cfg=CONFIG)
    scale_kp_hi, _, _ = compute_adas_throttle_scale(45.0, 20.0, cfg=cfg_hi_kp)
    assert scale_kp_hi < scale_kp_lo

    # Kritik blokaj ve histerezis (18 cm blok -> 19.5 cm blok devam -> 22 cm serbest)
    s_crit, a_crit, b_crit = compute_adas_throttle_scale(18.0, 10.0, prev_blocked=False)
    assert s_crit == 0.0 and a_crit and b_crit
    s_hyst, _, b_hyst = compute_adas_throttle_scale(19.5, 0.0, prev_blocked=True)
    assert s_hyst == 0.0 and b_hyst
    s_rel, _, b_rel = compute_adas_throttle_scale(22.0, 0.0, prev_blocked=True)
    assert s_rel > 0.0 and not b_rel


def test_deadzone_expo_soft_knee_pwm_and_slew_limiter() -> None:
    assert apply_deadzone_and_expo(11.9) == 0.0
    assert apply_deadzone_and_expo(-12.0) == 0.0
    low = apply_deadzone_and_expo(20.0)
    mid = apply_deadzone_and_expo(30.0)
    high = apply_deadzone_and_expo(45.0)
    assert 0.0 < low < mid < high <= 1.0

    assert map_norm_to_pwm(0.005) == 0.0
    assert 0.0 < map_norm_to_pwm(0.02) < CONFIG.control.min_pwm
    assert abs(map_norm_to_pwm(0.08) - CONFIG.control.min_pwm) < 1e-6
    assert map_norm_to_pwm(1.0) == CONFIG.control.max_pwm
    assert map_norm_to_pwm(-1.0) == -CONFIG.control.max_pwm

    stepped = slew_limit(
        0.0, float(CONFIG.control.max_pwm), CONFIG.control.pwm_slew_rate_per_sec, 0.01
    )
    assert abs(stepped - CONFIG.control.pwm_slew_rate_per_sec * 0.01) < 1e-6


def test_espnow_protocol_crc8_detects_swapped_bytes() -> None:
    pkt = EspNowControlPacket(12, DriveMode.MODE_2_JOYSTICK, 0, 18.5, -9.2)
    raw = bytearray(pkt.pack())
    # Ilk iki veriyi degistirmek XOR'da ayni sonucu verirdi, CRC-8 yakalamali
    raw[1], raw[2] = raw[2], raw[1]
    try:
        EspNowControlPacket.unpack(bytes(raw))
        raise AssertionError("CRC-8 swapped bytes tespit etmeliydi")
    except ValueError:
        pass
