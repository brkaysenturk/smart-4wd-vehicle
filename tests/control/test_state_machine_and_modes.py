"""Bagimsiz acilis, 3 buton, guvenli re-arming, cift sensorlu ADAS, LM393 ve Mod 1-4 testleri."""

from smart_4wd_vehicle import (
    CONFIG,
    AutoSubState,
    DriveMode,
    GloveButtonManager,
    ParkLedColor,
    ParkSubState,
    RfControlPacket,
    SystemState,
    VehicleFSM,
    WheelOdometry,
)


def _press_button(mgr: GloveButtonManager, now_ms: int, btn_idx: int) -> int:
    flags = [False, False, False]
    flags[btn_idx] = True
    mgr.update(now_ms, *flags)
    now_ms += CONFIG.timing.btn_debounce_ms + 5
    mgr.update(now_ms, *flags)
    now_ms += CONFIG.timing.btn_debounce_ms + 5
    mgr.update(now_ms, False, False, False)
    now_ms += CONFIG.timing.btn_debounce_ms + 5
    mgr.update(now_ms, False, False, False)
    return now_ms


def test_fixed_duty_buttons_strict_rules() -> None:
    mgr = GloveButtonManager()
    t = 0
    assert mgr.current_mode == DriveMode.MODE_1_CRUISE
    assert mgr.cruise_speed_pct == 0

    t = _press_button(mgr, t, 1)
    assert mgr.cruise_speed_pct == 10
    t = _press_button(mgr, t, 1)
    assert mgr.cruise_speed_pct == 20
    t = _press_button(mgr, t, 2)
    assert mgr.cruise_speed_pct == 10

    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_2_JOYSTICK
    t = _press_button(mgr, t, 1)
    assert mgr.cruise_speed_pct == 10
    t = _press_button(mgr, t, 2)
    assert mgr.cruise_speed_pct == 10

    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_3_AUTONOMOUS
    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_4_PARALLEL_PARK
    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_1_CRUISE
    assert mgr.cruise_speed_pct == 0


def test_independent_boot_sequential_dual_servos_and_rearming() -> None:
    fsm = VehicleFSM(start_ms=0)
    out0 = fsm.update(50, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out0.sys_state == SystemState.BOOT_SELFTEST
    assert out0.front_servo_angle_deg == 0
    assert out0.rear_servo_angle_deg == 90
    assert out0.park_led_color == ParkLedColor.GREEN

    out3 = fsm.update(700, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out3.sys_state == SystemState.BOOT_SELFTEST
    assert out3.front_servo_angle_deg == 90
    assert out3.rear_servo_angle_deg == 0
    assert out3.brake_led_on

    out_wait = fsm.update(1500, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_wait.sys_state == SystemState.WAIT_SIGNAL
    assert out_wait.pwm_left == 0 and out_wait.pwm_right == 0

    # Kalibresiz paket (flags=0) reddedilmeli
    pkt_uncal = RfControlPacket(1, DriveMode.MODE_1_CRUISE, 0, 0.0, 0.0, flags=0)
    fsm.on_rf_packet(pkt_uncal, 1550)
    assert not fsm.rx_seen_first_packet

    # Mod 1 %0 hizda direksiyon yatirilsa bile arac sabit kalmali
    pkt_zero = RfControlPacket(1, DriveMode.MODE_1_CRUISE, 0, 0.0, 35.0)
    fsm.on_rf_packet(pkt_zero, 1600)
    out_run = fsm.update(1610, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_run.sys_state == SystemState.RUNNING
    assert out_run.armed
    assert out_run.pwm_left == 0 and out_run.pwm_right == 0

    # Failsafe sonrasi egik el ile dogrudan firlamamali (notr onay beklemeli)
    out_fs = fsm.update(2150, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_fs.sys_state == SystemState.FAILSAFE
    assert not out_fs.armed

    pkt_tilted = RfControlPacket(2, DriveMode.MODE_2_JOYSTICK, 0, 35.0, 0.0)
    fsm.on_rf_packet(pkt_tilted, 2200)
    out_unarmed = fsm.update(2210, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert not out_unarmed.armed
    assert out_unarmed.pwm_left == 0 and out_unarmed.pwm_right == 0

    pkt_neutral = RfControlPacket(3, DriveMode.MODE_2_JOYSTICK, 0, 0.0, 0.0)
    fsm.on_rf_packet(pkt_neutral, 2230)
    out_armed = fsm.update(2240, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_armed.armed


def test_mode2_dual_direction_adas_and_emergency_brake() -> None:
    fsm = VehicleFSM(start_ms=0)
    fsm.sys_state = SystemState.WAIT_SIGNAL

    pkt_arm = RfControlPacket(1, DriveMode.MODE_2_JOYSTICK, 0, 0.0, 0.0)
    fsm.on_rf_packet(pkt_arm, 1480)
    fsm.update(1480, 0.01, 100.0, 0.0, 100.0, 0.0)

    # Once hizlan, sonra kritik engelde slew-rate gecikmesi olmadan aninda durmali
    pkt_fwd = RfControlPacket(2, DriveMode.MODE_2_JOYSTICK, 0, 35.0, 0.0)
    for t in range(1500, 1700, 20):
        fsm.on_rf_packet(pkt_fwd, t)
        out_drive = fsm.update(t, 0.02, 100.0, 0.0, 100.0, 0.0)
    assert out_drive.pwm_left >= CONFIG.control.min_pwm

    fsm.on_rf_packet(pkt_fwd, 1720)
    out_blk = fsm.update(1720, 0.02, 15.0, 20.0, 90.0, 0.0)
    assert out_blk.adas_forward_blocked
    assert out_blk.emergency_brake
    assert out_blk.pwm_left == 0 and out_blk.pwm_right == 0

    # Arkada 35 cm (sari bolge) varken geri vites acik + gercek arka park sensoru SARI yanar
    pkt_rev = RfControlPacket(3, DriveMode.MODE_2_JOYSTICK, 0, -35.0, 0.0)
    fsm.on_rf_packet(pkt_rev, 1740)
    out_rev = fsm.update(1760, 0.02, 15.0, 0.0, 35.0, 10.0)
    assert out_rev.pwm_left < 0 and out_rev.pwm_right < 0
    assert out_rev.reverse_led_on
    assert out_rev.park_led_color == ParkLedColor.YELLOW

    # Arkada 14 cm (kritik) varken geri yon de ADAS ile bloke edilir
    fsm.on_rf_packet(pkt_rev, 1800)
    out_rblk = fsm.update(1820, 0.02, 90.0, 0.0, 14.0, 25.0)
    assert out_rblk.adas_reverse_blocked
    assert out_rblk.pwm_left == 0 and out_rblk.pwm_right == 0
    assert out_rblk.park_led_color == ParkLedColor.RED
    assert out_rblk.brake_led_on


def test_mode3_and_mode4_encoder_plus_rear_sensor_parallel_park() -> None:
    fsm = VehicleFSM(start_ms=0)
    fsm.sys_state = SystemState.WAIT_SIGNAL
    odom = WheelOdometry()

    # Mod 3: Engel -> Sag 0 -> Sol 180 -> Sola don
    pkt3 = RfControlPacket(1, DriveMode.MODE_3_AUTONOMOUS, 0, 0.0, 0.0)
    fsm.on_rf_packet(pkt3, 1500)
    fsm.update(1520, 0.01, 80.0, 0.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.DRIVE_FORWARD

    fsm.on_rf_packet(pkt3, 1600)
    fsm.update(1600, 0.01, 25.0, 10.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.BRAKE_WAIT

    fsm.on_rf_packet(pkt3, 1900)
    fsm.update(1900, 0.01, 25.0, 0.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.LOOK_RIGHT

    fsm.on_rf_packet(pkt3, 2400)
    fsm.update(2400, 0.01, 45.0, 0.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.LOOK_LEFT

    fsm.on_rf_packet(pkt3, 3050)
    fsm.update(3050, 0.01, 130.0, 0.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.DECIDE_AND_TURN
    assert fsm.auto_turn_right is False

    # Mod 4: Ilk duvar gorulmeden bosluga gecmemeli, duvar sonrasi 32 cm bosluk + park
    pkt4 = RfControlPacket(2, DriveMode.MODE_4_PARALLEL_PARK, 0, 0.0, 0.0)
    t = 3500
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.TURN_SENSOR_SIDE

    t += 500
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PASS_FIRST_OBSTACLE

    # Bos yolda 300 ms gecse bile ilk engeli gormeden MEASURE_GAP'e atlamamali
    t += 300
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PASS_FIRST_OBSTACLE

    # Ilk yan engeli (18 cm <= 25 cm) gor, sonra acikliga (50 cm) cik
    t += 100
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 18.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_saw_first_wall

    t += 100
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.MEASURE_GAP

    for k in range(35):
        us = (t + k * 20) * 1000
        odom.on_pulse_isr(False, 1, us)
        odom.on_pulse_isr(True, 1, us)
    odom.update(0.70)

    t += 700
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.STOP_BEFORE_MANEUVER

    # STOP_BEFORE_MANEUVER sirasinda arka servo 0 dereceye doner ve T1'de kavis sirasinda sync aktif olmaz
    t += 500
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PHASE_T1_BACK_RIGHT
    t += 20
    out_t1 = fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert out_t1.rear_servo_angle_deg == 0
    assert not fsm.straight_sync_active

    # T1: Sol tekerlek geri daha hizli doner (sol -12 yarik, sag -1 yarik -> ~44.4 deg >= 42 deg)
    for k in range(12):
        us = (t + 50 + k * 20) * 1000
        odom.on_pulse_isr(False, -1, us)
    odom.on_pulse_isr(True, -1, (t + 60) * 1000)
    odom.update(0.30)

    t += 300
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PHASE_T2_BACK_STRAIGHT

    # T2 -> T3 -> T4 -> DONE
    t += 600
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PHASE_T3_BACK_LEFT

    # T3: Sag tekerlek geri daha hizli toparlar (sag -12 yarik, sol -1 yarik -> baslangic yonune don)
    for k in range(12):
        us = (t + 50 + k * 20) * 1000
        odom.on_pulse_isr(True, -1, us)
    odom.on_pulse_isr(False, -1, (t + 60) * 1000)
    odom.update(0.30)

    t += 300
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PHASE_T4_ALIGN_FWD

    t += 350
    fsm.on_rf_packet(pkt4, t)
    out_p = fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)

    assert fsm.park_state == ParkSubState.DONE
    assert out_p.front_servo_angle_deg == 90
    assert out_p.rear_servo_angle_deg == 90
