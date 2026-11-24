"""Bagimsiz acilis, sabit gorevli 3 buton, cift sensorlu ADAS, LM393 ve Mod 1-4 testleri."""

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


def test_independent_boot_sequential_dual_servos_and_failsafe() -> None:
    fsm = VehicleFSM(start_ms=0)
    # Adim 0..2: On SG90 tarar, Arka merkezde bekler
    out0 = fsm.update(50, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out0.sys_state == SystemState.BOOT_SELFTEST
    assert out0.front_servo_angle_deg == 0
    assert out0.rear_servo_angle_deg == 90
    assert out0.park_led_color == ParkLedColor.GREEN

    # Adim 3..5: On merkezde, Arka SG90 tarar
    out3 = fsm.update(700, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out3.sys_state == SystemState.BOOT_SELFTEST
    assert out3.front_servo_angle_deg == 90
    assert out3.rear_servo_angle_deg == 0
    assert out3.brake_led_on

    # Self-test bittiginde eldiven yoksa SINYAL BEKLENIYOR
    out_wait = fsm.update(1500, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_wait.sys_state == SystemState.WAIT_SIGNAL
    assert out_wait.pwm_left == 0 and out_wait.pwm_right == 0

    pkt = RfControlPacket(1, DriveMode.MODE_1_CRUISE, 0, 0.0, 0.0)
    fsm.on_rf_packet(pkt, 1600)
    out_run = fsm.update(1610, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_run.sys_state == SystemState.RUNNING
    assert out_run.pwm_left == 0 and out_run.pwm_right == 0

    out_fs = fsm.update(2150, 0.01, 100.0, 0.0, 100.0, 0.0)
    assert out_fs.sys_state == SystemState.FAILSAFE
    assert out_fs.pwm_left == 0 and out_fs.pwm_right == 0
    assert out_fs.brake_led_on


def test_mode2_dual_direction_adas_and_real_rear_park_sensor() -> None:
    fsm = VehicleFSM(start_ms=0)
    fsm.sys_state = SystemState.WAIT_SIGNAL

    # Onde kritik engel (15 cm) varken ileri gitme bloke, geri vites serbest
    pkt_fwd = RfControlPacket(1, DriveMode.MODE_2_JOYSTICK, 0, 35.0, 0.0)
    fsm.on_rf_packet(pkt_fwd, 1500)
    out_blk = fsm.update(1520, 0.01, 15.0, 20.0, 90.0, 0.0)
    assert out_blk.adas_forward_blocked
    assert out_blk.pwm_left == 0 and out_blk.pwm_right == 0

    # Arkada 35 cm (sari bolge) varken geri vites acik + gercek arka park sensoru SARI yanar
    pkt_rev = RfControlPacket(2, DriveMode.MODE_2_JOYSTICK, 0, -35.0, 0.0)
    fsm.on_rf_packet(pkt_rev, 1540)
    out_rev = fsm.update(1560, 0.01, 15.0, 0.0, 35.0, 10.0)
    assert out_rev.pwm_left < 0 and out_rev.pwm_right < 0
    assert out_rev.reverse_led_on
    assert out_rev.park_led_color == ParkLedColor.YELLOW

    # Arkada 14 cm (kritik) varken geri yon de ADAS ile bloke edilir!
    fsm.on_rf_packet(pkt_rev, 1600)
    out_rblk = fsm.update(1620, 0.01, 90.0, 0.0, 14.0, 25.0)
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

    fsm.on_rf_packet(pkt3, 2250)
    fsm.update(2250, 0.01, 45.0, 0.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.LOOK_LEFT

    fsm.on_rf_packet(pkt3, 2600)
    fsm.update(2600, 0.01, 130.0, 0.0, 100.0, 0.0, odom)
    assert fsm.auto_state == AutoSubState.DECIDE_AND_TURN
    assert fsm.auto_turn_right is False

    # Mod 4: LM393 enkoderle gercek 34 cm bosluk olcumu ve arka sensor korumali T1->T2->T3->T4->DONE
    pkt4 = RfControlPacket(2, DriveMode.MODE_4_PARALLEL_PARK, 0, 0.0, 0.0)
    t = 3000
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 18.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.TURN_SENSOR_SIDE

    t += 350
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 18.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PASS_FIRST_OBSTACLE

    t += 300
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.MEASURE_GAP

    # Enkoder ile 35 yarik (~35.7 cm > 32 cm) ilerle
    for k in range(35):
        us = (t + k * 20) * 1000
        odom.on_pulse_isr(False, 1, us)
        odom.on_pulse_isr(True, 1, us)
    odom.update(0.70)

    t += 700
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 100.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.STOP_BEFORE_MANEUVER

    # T1 sirasinda arka servo 0 dereceye doner ve arka sensorda 16 cm engel gorurse T3'e atlar
    t += 300
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert fsm.park_state == ParkSubState.PHASE_T1_BACK_RIGHT
    t += 20
    out_t1 = fsm.update(t, 0.01, 50.0, 0.0, 50.0, 0.0, odom)
    assert out_t1.rear_servo_angle_deg == 0

    for dt_ms, r_cm in [(700, 50.0), (600, 50.0), (700, 50.0), (350, 50.0)]:
        t += dt_ms
        fsm.on_rf_packet(pkt4, t)
        out_p = fsm.update(t, 0.01, 50.0, 0.0, r_cm, 0.0, odom)

    assert fsm.park_state == ParkSubState.DONE
    assert out_p.front_servo_angle_deg == 90
    assert out_p.rear_servo_angle_deg == 90
