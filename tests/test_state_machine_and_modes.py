"""Bagimsiz acilis, sabit gorevli 3 buton, Mod 1-4 durum makinesi, failsafe ve aydinlatma testleri."""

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

    # Mod 1'de Hiz + ile %10, %20 artir ve Hiz - ile %10 dusur
    t = _press_button(mgr, t, 1)
    assert mgr.cruise_speed_pct == 10
    t = _press_button(mgr, t, 1)
    assert mgr.cruise_speed_pct == 20
    t = _press_button(mgr, t, 2)
    assert mgr.cruise_speed_pct == 10

    # Mod 2'ye gecince Hiz + ve Hiz - tamamen islevsiz kalmali
    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_2_JOYSTICK
    t = _press_button(mgr, t, 1)
    assert mgr.cruise_speed_pct == 10
    t = _press_button(mgr, t, 2)
    assert mgr.cruise_speed_pct == 10

    # Mod 3 -> Mod 4 -> tekrar Mod 1'e donuste hiz %0 guvenlik sifirina donmeli
    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_3_AUTONOMOUS
    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_4_PARALLEL_PARK
    t = _press_button(mgr, t, 0)
    assert mgr.current_mode == DriveMode.MODE_1_CRUISE
    assert mgr.cruise_speed_pct == 0


def test_independent_boot_wait_signal_mode1_zero_and_failsafe() -> None:
    fsm = VehicleFSM(start_ms=0)
    # Self-test adim 0..4 sirasinda servo 0->180->90 ve LED/Buzzer kontrolu
    out0 = fsm.update(50, 0.01, 100.0, 0.0)
    assert out0.sys_state == SystemState.BOOT_SELFTEST
    assert out0.servo_angle_deg == 0
    assert out0.park_led_color == ParkLedColor.GREEN

    out1 = fsm.update(250, 0.01, 100.0, 0.0)
    assert out1.servo_angle_deg == 180
    assert out1.park_led_color == ParkLedColor.YELLOW

    # Self-test bittiginde eldiven yoksa SINYAL BEKLENIYOR ve motorlar kilitli
    out_wait = fsm.update(1300, 0.01, 100.0, 0.0)
    assert out_wait.sys_state == SystemState.WAIT_SIGNAL
    assert out_wait.pwm_left == 0 and out_wait.pwm_right == 0

    # Baglanti geldiginde Mod 1 ve %0 baslangic hizi -> arac kendi kendine gitmez
    pkt = RfControlPacket(1, DriveMode.MODE_1_CRUISE, 0, 0.0, 0.0)
    fsm.on_rf_packet(pkt, 1400)
    out_run = fsm.update(1410, 0.01, 100.0, 0.0)
    assert out_run.sys_state == SystemState.RUNNING
    assert out_run.pwm_left == 0 and out_run.pwm_right == 0
    assert out_run.brake_led_on

    # 500 ms boyunca paket gelmezse FAILSAFE
    out_fs = fsm.update(1950, 0.01, 100.0, 0.0)
    assert out_fs.sys_state == SystemState.FAILSAFE
    assert out_fs.pwm_left == 0 and out_fs.pwm_right == 0
    assert out_fs.brake_led_on


def test_mode2_reverse_lighting_and_critical_adas_block() -> None:
    fsm = VehicleFSM(start_ms=0)
    fsm.sys_state = SystemState.WAIT_SIGNAL

    # Kritik mesafede (15 cm) ileri pitch komutu bloke edilirken geri komut calismali
    pkt_fwd = RfControlPacket(1, DriveMode.MODE_2_JOYSTICK, 0, 35.0, 0.0)
    fsm.on_rf_packet(pkt_fwd, 1500)
    out_blk = fsm.update(1520, 0.01, 15.0, 20.0)
    assert out_blk.adas_forward_blocked
    assert out_blk.pwm_left == 0 and out_blk.pwm_right == 0
    assert out_blk.park_led_color == ParkLedColor.RED
    assert out_blk.brake_led_on

    # Geri vitese gecince arka beyaz LED yanar ve on park LED devre disi kalir
    pkt_rev = RfControlPacket(2, DriveMode.MODE_2_JOYSTICK, 0, -35.0, 0.0)
    fsm.on_rf_packet(pkt_rev, 1540)
    out_rev = fsm.update(1560, 0.01, 15.0, 0.0)
    assert out_rev.pwm_left < 0 and out_rev.pwm_right < 0
    assert out_rev.reverse_led_on
    assert out_rev.park_led_color == ParkLedColor.OFF


def test_mode3_autonomous_dur_bak_don_and_mode4_parallel_park() -> None:
    fsm = VehicleFSM(start_ms=0)
    fsm.sys_state = SystemState.WAIT_SIGNAL

    # Mod 3 testi
    pkt3 = RfControlPacket(1, DriveMode.MODE_3_AUTONOMOUS, 0, 0.0, 0.0)
    fsm.on_rf_packet(pkt3, 1500)
    out = fsm.update(1520, 0.01, 80.0, 0.0)
    assert fsm.auto_state == AutoSubState.DRIVE_FORWARD
    assert out.pwm_left > 0

    # Engel algilandi (< 32 cm) -> dur -> sag 0 -> sol 180 -> en acik yone (sola) don
    fsm.on_rf_packet(pkt3, 1600)
    fsm.update(1600, 0.01, 25.0, 10.0)
    assert fsm.auto_state == AutoSubState.BRAKE_WAIT

    fsm.on_rf_packet(pkt3, 1900)
    fsm.update(1900, 0.01, 25.0, 0.0)
    assert fsm.auto_state == AutoSubState.LOOK_RIGHT

    fsm.on_rf_packet(pkt3, 2250)
    fsm.update(2250, 0.01, 45.0, 0.0)  # Sag = 45 cm
    assert fsm.auto_state == AutoSubState.LOOK_LEFT

    fsm.on_rf_packet(pkt3, 2600)
    fsm.update(2600, 0.01, 130.0, 0.0)  # Sol = 130 cm -> sola donmeli
    assert fsm.auto_state == AutoSubState.DECIDE_AND_TURN
    assert fsm.auto_turn_right is False

    # Mod 4 Paralel Park sekans testi
    pkt4 = RfControlPacket(2, DriveMode.MODE_4_PARALLEL_PARK, 0, 0.0, 0.0)
    t = 3000
    fsm.on_rf_packet(pkt4, t)
    fsm.update(t, 0.01, 18.0, 0.0)
    assert fsm.park_state == ParkSubState.TURN_SENSOR_SIDE

    for dt_ms, d_cm in [
        (350, 18.0),
        (300, 50.0),
        (950, 50.0),
        (300, 50.0),
        (700, 50.0),
        (600, 50.0),
        (700, 50.0),
        (350, 50.0),
    ]:
        t += dt_ms
        fsm.on_rf_packet(pkt4, t)
        out_p = fsm.update(t, 0.01, d_cm, 0.0)

    assert fsm.park_state == ParkSubState.DONE
    assert out_p.servo_angle_deg == 90
