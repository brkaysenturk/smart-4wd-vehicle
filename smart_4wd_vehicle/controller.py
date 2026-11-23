"""Deadzone/Expo, Cift Yonlu PD ADAS, Eldiven Buton, LM393 Senkronizasyon ve Durum Makinesi."""

from dataclasses import dataclass
from enum import IntEnum
from typing import Optional, Tuple

from .config import CONFIG, VehicleConfig
from .odometry import WheelOdometry
from .rf_protocol import DriveMode, RfControlPacket


class SystemState(IntEnum):
    BOOT_SELFTEST = 0
    WAIT_SIGNAL = 1
    RUNNING = 2
    FAILSAFE = 3


class AutoSubState(IntEnum):
    DRIVE_FORWARD = 0
    BRAKE_WAIT = 1
    LOOK_RIGHT = 2
    LOOK_LEFT = 3
    DECIDE_AND_TURN = 4
    REVERSE_ESCAPE = 5
    SERVO_RECENTER = 6


class ParkSubState(IntEnum):
    TURN_SENSOR_SIDE = 0
    PASS_FIRST_OBSTACLE = 1
    MEASURE_GAP = 2
    STOP_BEFORE_MANEUVER = 3
    PHASE_T1_BACK_RIGHT = 4
    PHASE_T2_BACK_STRAIGHT = 5
    PHASE_T3_BACK_LEFT = 6
    PHASE_T4_ALIGN_FWD = 7
    DONE = 8


class ParkLedColor(IntEnum):
    OFF = 0
    GREEN = 1
    YELLOW = 2
    RED = 3


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def apply_deadzone_and_expo(
    angle_deg: float,
    deadzone_deg: float = CONFIG.control.deadzone_pitch_deg,
    max_deg: float = CONFIG.control.max_tilt_deg,
    expo: float = CONFIG.control.expo_factor,
) -> float:
    abs_a = abs(angle_deg)
    if abs_a <= deadzone_deg:
        return 0.0
    sign = 1.0 if angle_deg >= 0.0 else -1.0
    span = max(1.0, max_deg - deadzone_deg)
    x = _clamp((abs_a - deadzone_deg) / span, 0.0, 1.0)
    expo_c = _clamp(expo, 0.0, 1.0)
    shaped = (1.0 - expo_c) * x + expo_c * (x**3)
    return sign * shaped


def map_norm_to_pwm(
    norm_cmd: float,
    min_pwm: int = CONFIG.control.min_pwm,
    max_pwm: int = CONFIG.control.max_pwm,
) -> float:
    norm_c = _clamp(norm_cmd, -1.0, 1.0)
    abs_c = abs(norm_c)
    if abs_c < 0.01:
        return 0.0
    sign = 1.0 if norm_c >= 0.0 else -1.0
    return sign * (min_pwm + abs_c * (max_pwm - min_pwm))


def slew_limit(
    current_val: float,
    target_val: float,
    max_rate_per_sec: float = CONFIG.control.pwm_slew_rate_per_sec,
    dt_s: float = 0.01,
) -> float:
    if dt_s <= 0.0:
        dt_s = 0.01
    step = max_rate_per_sec * dt_s
    delta = target_val - current_val
    if delta > step:
        return current_val + step
    if delta < -step:
        return current_val - step
    return target_val


def compute_adas_throttle_scale(
    dist_cm: float,
    approach_speed_cms: float,
    cfg: VehicleConfig = CONFIG,
) -> Tuple[float, bool, bool]:
    if dist_cm <= cfg.control.adas_critical_dist_cm:
        return 0.0, True, True
    if dist_cm >= cfg.control.adas_engage_dist_cm:
        return 1.0, False, False

    err_cm = max(0.0, dist_cm - cfg.control.adas_ref_dist_cm)
    span_cm = max(1.0, cfg.control.adas_engage_dist_cm - cfg.control.adas_ref_dist_cm)
    pos_ratio = 1.0 - (err_cm / span_cm)
    u_pd = cfg.control.adas_kp * pos_ratio + (cfg.control.adas_kd * approach_speed_cms) / 50.0
    brake_demand = _clamp(u_pd / cfg.control.adas_kp, 0.0, 1.0)
    scale = _clamp(1.0 - brake_demand, 0.0, 1.0)
    return scale, brake_demand > 0.05, False


class GloveButtonManager:
    """Sabit gorevli 3 eldiven butonu (debouncing + yalnizca Mod 1'de Hiz +/-)."""

    def __init__(self, cfg: VehicleConfig = CONFIG) -> None:
        self.cfg = cfg
        self.raw_state = [False, False, False]
        self.stable_state = [False, False, False]
        self.last_change_ms = [0, 0, 0]
        self.current_mode = DriveMode.MODE_1_CRUISE
        self.cruise_speed_pct = 0

    def update(
        self,
        now_ms: int,
        btn_mode_pressed: bool,
        btn_speed_up_pressed: bool,
        btn_speed_down_pressed: bool,
    ) -> None:
        inputs = [btn_mode_pressed, btn_speed_up_pressed, btn_speed_down_pressed]
        for i in range(3):
            if inputs[i] != self.raw_state[i]:
                self.raw_state[i] = inputs[i]
                self.last_change_ms[i] = now_ms
            elif (now_ms - self.last_change_ms[i]) >= self.cfg.timing.btn_debounce_ms:
                prev = self.stable_state[i]
                self.stable_state[i] = self.raw_state[i]
                if not prev and self.stable_state[i]:
                    if i == 0:
                        nxt = int(self.current_mode) + 1
                        if nxt > int(DriveMode.MODE_4_PARALLEL_PARK):
                            nxt = int(DriveMode.MODE_1_CRUISE)
                        self.current_mode = DriveMode(nxt)
                        if self.current_mode == DriveMode.MODE_1_CRUISE:
                            self.cruise_speed_pct = 0
                    elif i == 1 and self.current_mode == DriveMode.MODE_1_CRUISE:
                        self.cruise_speed_pct = min(
                            self.cfg.control.cruise_max_speed_pct,
                            self.cruise_speed_pct + self.cfg.control.cruise_speed_step_pct,
                        )
                    elif i == 2 and self.current_mode == DriveMode.MODE_1_CRUISE:
                        self.cruise_speed_pct = max(
                            0,
                            self.cruise_speed_pct - self.cfg.control.cruise_speed_step_pct,
                        )


@dataclass
class VehicleCommandOutput:
    sys_state: SystemState
    active_mode: DriveMode
    pwm_left: int
    pwm_right: int
    front_servo_angle_deg: int
    rear_servo_angle_deg: int
    park_led_color: ParkLedColor
    brake_led_on: bool
    reverse_led_on: bool
    buzzer_on: bool
    adas_active: bool
    adas_forward_blocked: bool
    adas_reverse_blocked: bool
    speed_display_pct: int
    actual_speed_cms: float


class VehicleFSM:
    """firmware/common/drive_control.c ile birebir eslenik arac durum makinesi."""

    def __init__(self, start_ms: int = 0, cfg: VehicleConfig = CONFIG) -> None:
        self.cfg = cfg
        self.sys_state = SystemState.BOOT_SELFTEST
        self.active_mode = DriveMode.MODE_1_CRUISE
        self.boot_start_ms = start_ms
        self.last_rx_ms = 0
        self.last_rx_seq = 0
        self.has_ever_connected = False
        self.rx_seen_first_packet = False
        self.last_pkt: Optional[RfControlPacket] = None

        self.current_pwm_left = 0.0
        self.current_pwm_right = 0.0
        self.prev_target_speed_norm = 0.0
        self.brake_hold_until_ms = 0

        self.auto_state = AutoSubState.DRIVE_FORWARD
        self.auto_state_start_ms = start_ms
        self.auto_dist_right_cm = 0.0
        self.auto_dist_left_cm = 0.0
        self.auto_turn_right = True

        self.park_state = ParkSubState.TURN_SENSOR_SIDE
        self.park_state_start_ms = start_ms
        self.park_gap_start_ms = start_ms
        self.park_gap_start_dist_cm = 0.0

        self.last_beep_toggle_ms = start_ms
        self.buzzer_phase = False

    def on_rf_packet(self, pkt: RfControlPacket, now_ms: int) -> None:
        self.last_pkt = pkt
        self.last_rx_ms = now_ms
        self.last_rx_seq = pkt.seq_num
        self.rx_seen_first_packet = True

        if not self.has_ever_connected:
            self.has_ever_connected = True
            self.active_mode = pkt.mode
            self.auto_state = AutoSubState.DRIVE_FORWARD
            self.auto_state_start_ms = now_ms
            self.park_state = ParkSubState.TURN_SENSOR_SIDE
            self.park_state_start_ms = now_ms
        elif pkt.mode != self.active_mode:
            self.active_mode = pkt.mode
            if pkt.mode == DriveMode.MODE_3_AUTONOMOUS:
                self.auto_state = AutoSubState.DRIVE_FORWARD
                self.auto_state_start_ms = now_ms
            elif pkt.mode == DriveMode.MODE_4_PARALLEL_PARK:
                self.park_state = ParkSubState.TURN_SENSOR_SIDE
                self.park_state_start_ms = now_ms

        if self.sys_state in (SystemState.WAIT_SIGNAL, SystemState.FAILSAFE):
            self.sys_state = SystemState.RUNNING

    def _update_buzzer(self, now_ms: int, half_period_ms: int, active: bool) -> bool:
        if not active:
            self.buzzer_phase = False
            self.last_beep_toggle_ms = now_ms
            return False
        half_p = max(40, half_period_ms)
        if (now_ms - self.last_beep_toggle_ms) >= half_p:
            self.buzzer_phase = not self.buzzer_phase
            self.last_beep_toggle_ms = now_ms
        return self.buzzer_phase

    def _park_led_color(self, dist_cm: float) -> ParkLedColor:
        if dist_cm > self.cfg.control.park_led_green_cm:
            return ParkLedColor.GREEN
        if dist_cm >= self.cfg.control.park_led_yellow_cm:
            return ParkLedColor.YELLOW
        return ParkLedColor.RED

    def _park_beep_half_ms(self, dist_cm: float) -> int:
        c = self.cfg.control
        ratio = _clamp(
            (dist_cm - c.adas_critical_dist_cm) / (c.park_led_green_cm - c.adas_critical_dist_cm),
            0.0,
            1.0,
        )
        return int((c.park_beep_min_ms + ratio * (c.park_beep_max_ms - c.park_beep_min_ms)) / 2.0)

    def update(
        self,
        now_ms: int,
        dt_s: float,
        front_dist_cm: float,
        front_approach_cms: float,
        rear_dist_cm: float = 100.0,
        rear_approach_cms: float = 0.0,
        odom: Optional[WheelOdometry] = None,
    ) -> VehicleCommandOutput:
        c = self.cfg.control
        m = self.cfg.modes
        t = self.cfg.timing

        odom_speed_cms = odom.vehicle_speed_cms if odom is not None else 0.0
        odom_abs_cm = odom.traveled_abs_cm if odom is not None else 0.0
        odom_active = odom is not None and odom.active

        if self.sys_state == SystemState.BOOT_SELFTEST:
            step = (now_ms - self.boot_start_ms) // t.selftest_step_ms
            front_servo = m.servo_angle_center_deg
            rear_servo = m.servo_angle_center_deg
            park_led = ParkLedColor.OFF
            brake_led = False
            reverse_led = False
            buzzer = False
            if step == 0:
                front_servo = m.servo_angle_right_deg
                park_led = ParkLedColor.GREEN
            elif step == 1:
                front_servo = m.servo_angle_left_deg
                park_led = ParkLedColor.YELLOW
            elif step == 2:
                park_led = ParkLedColor.RED
            elif step == 3:
                rear_servo = m.servo_angle_right_deg
                brake_led = True
            elif step == 4:
                rear_servo = m.servo_angle_left_deg
                reverse_led = True
            elif step == 5:
                buzzer = True
            else:
                self.sys_state = (
                    SystemState.RUNNING if self.rx_seen_first_packet else SystemState.WAIT_SIGNAL
                )
            return VehicleCommandOutput(
                sys_state=self.sys_state,
                active_mode=self.active_mode,
                pwm_left=0,
                pwm_right=0,
                front_servo_angle_deg=front_servo,
                rear_servo_angle_deg=rear_servo,
                park_led_color=park_led,
                brake_led_on=brake_led,
                reverse_led_on=reverse_led,
                buzzer_on=buzzer,
                adas_active=False,
                adas_forward_blocked=False,
                adas_reverse_blocked=False,
                speed_display_pct=0,
                actual_speed_cms=odom_speed_cms,
            )

        if not self.rx_seen_first_packet:
            self.sys_state = SystemState.WAIT_SIGNAL
        elif (now_ms - self.last_rx_ms) > t.failsafe_timeout_ms:
            self.sys_state = SystemState.FAILSAFE
        else:
            self.sys_state = SystemState.RUNNING

        if self.sys_state == SystemState.WAIT_SIGNAL:
            self.current_pwm_left = 0.0
            self.current_pwm_right = 0.0
            return VehicleCommandOutput(
                sys_state=SystemState.WAIT_SIGNAL,
                active_mode=DriveMode.MODE_1_CRUISE,
                pwm_left=0,
                pwm_right=0,
                front_servo_angle_deg=m.servo_angle_center_deg,
                rear_servo_angle_deg=m.servo_angle_center_deg,
                park_led_color=ParkLedColor.OFF,
                brake_led_on=True,
                reverse_led_on=False,
                buzzer_on=False,
                adas_active=False,
                adas_forward_blocked=False,
                adas_reverse_blocked=False,
                speed_display_pct=0,
                actual_speed_cms=odom_speed_cms,
            )

        if self.sys_state == SystemState.FAILSAFE:
            self.current_pwm_left = 0.0
            self.current_pwm_right = 0.0
            buzzer = self._update_buzzer(now_ms, c.failsafe_beep_period_ms // 2, True)
            return VehicleCommandOutput(
                sys_state=SystemState.FAILSAFE,
                active_mode=self.active_mode,
                pwm_left=0,
                pwm_right=0,
                front_servo_angle_deg=m.servo_angle_center_deg,
                rear_servo_angle_deg=m.servo_angle_center_deg,
                park_led_color=ParkLedColor.RED,
                brake_led_on=True,
                reverse_led_on=False,
                buzzer_on=buzzer,
                adas_active=False,
                adas_forward_blocked=False,
                adas_reverse_blocked=False,
                speed_display_pct=0,
                actual_speed_cms=odom_speed_cms,
            )

        pkt = self.last_pkt
        assert pkt is not None

        target_norm_l = 0.0
        target_norm_r = 0.0
        throttle_norm = 0.0
        steer_norm = 0.0
        front_servo = m.servo_angle_center_deg
        rear_servo = m.servo_angle_center_deg
        adas_front_active = False
        adas_rear_active = False
        adas_fwd_blocked = False
        adas_rev_blocked = False
        is_braking = False

        if self.active_mode == DriveMode.MODE_1_CRUISE:
            adas_scale, adas_front_active, adas_fwd_blocked = compute_adas_throttle_scale(
                front_dist_cm, front_approach_cms, self.cfg
            )
            steer_norm = apply_deadzone_and_expo(
                pkt.roll_deg, c.deadzone_roll_deg, c.max_tilt_deg, c.expo_factor
            )
            base_speed = pkt.cruise_speed_pct / 100.0
            throttle_norm = 0.0 if adas_fwd_blocked else base_speed * adas_scale
            target_norm_l = _clamp(throttle_norm + steer_norm * 0.70, -1.0, 1.0)
            target_norm_r = _clamp(throttle_norm - steer_norm * 0.70, -1.0, 1.0)

        elif self.active_mode == DriveMode.MODE_2_JOYSTICK:
            raw_throttle = apply_deadzone_and_expo(
                pkt.pitch_deg, c.deadzone_pitch_deg, c.max_tilt_deg, c.expo_factor
            )
            steer_norm = apply_deadzone_and_expo(
                pkt.roll_deg, c.deadzone_roll_deg, c.max_tilt_deg, c.expo_factor
            )
            front_scale, adas_front_active, adas_fwd_blocked = compute_adas_throttle_scale(
                front_dist_cm, front_approach_cms, self.cfg
            )
            rear_scale, adas_rear_active, adas_rev_blocked = compute_adas_throttle_scale(
                rear_dist_cm, rear_approach_cms, self.cfg
            )
            if raw_throttle > 0.0:
                throttle_norm = 0.0 if adas_fwd_blocked else raw_throttle * front_scale
            elif raw_throttle < 0.0:
                throttle_norm = 0.0 if adas_rev_blocked else raw_throttle * rear_scale
            target_norm_l = _clamp(throttle_norm + steer_norm * 0.85, -1.0, 1.0)
            target_norm_r = _clamp(throttle_norm - steer_norm * 0.85, -1.0, 1.0)

        elif self.active_mode == DriveMode.MODE_3_AUTONOMOUS:
            elapsed = now_ms - self.auto_state_start_ms
            auto_spd = m.auto_cruise_speed_pct / 100.0
            turn_spd = m.auto_turn_speed_pct / 100.0
            if self.auto_state == AutoSubState.DRIVE_FORWARD:
                if front_dist_cm <= m.auto_obstacle_stop_cm:
                    self.auto_state = AutoSubState.BRAKE_WAIT
                    self.auto_state_start_ms = now_ms
                    is_braking = True
                else:
                    throttle_norm = auto_spd
                    target_norm_l = auto_spd
                    target_norm_r = auto_spd
            elif self.auto_state == AutoSubState.BRAKE_WAIT:
                is_braking = True
                if elapsed >= m.auto_brake_wait_ms:
                    self.auto_state = AutoSubState.LOOK_RIGHT
                    self.auto_state_start_ms = now_ms
            elif self.auto_state == AutoSubState.LOOK_RIGHT:
                front_servo = m.servo_angle_right_deg
                is_braking = True
                if elapsed >= m.auto_servo_settle_ms:
                    self.auto_dist_right_cm = front_dist_cm
                    self.auto_state = AutoSubState.LOOK_LEFT
                    self.auto_state_start_ms = now_ms
            elif self.auto_state == AutoSubState.LOOK_LEFT:
                front_servo = m.servo_angle_left_deg
                is_braking = True
                if elapsed >= m.auto_servo_settle_ms:
                    self.auto_dist_left_cm = front_dist_cm
                    if (
                        self.auto_dist_right_cm < m.auto_obstacle_stop_cm
                        and self.auto_dist_left_cm < m.auto_obstacle_stop_cm
                    ):
                        self.auto_state = AutoSubState.REVERSE_ESCAPE
                    else:
                        self.auto_turn_right = self.auto_dist_right_cm >= self.auto_dist_left_cm
                        self.auto_state = AutoSubState.DECIDE_AND_TURN
                    self.auto_state_start_ms = now_ms
            elif self.auto_state == AutoSubState.REVERSE_ESCAPE:
                if rear_dist_cm <= c.adas_critical_dist_cm:
                    adas_rev_blocked = True
                    is_braking = True
                    self.auto_turn_right = self.auto_dist_right_cm >= self.auto_dist_left_cm
                    self.auto_state = AutoSubState.DECIDE_AND_TURN
                    self.auto_state_start_ms = now_ms
                else:
                    throttle_norm = -0.45
                    target_norm_l = -0.45
                    target_norm_r = -0.45
                    if elapsed >= m.auto_reverse_escape_ms:
                        self.auto_turn_right = self.auto_dist_right_cm >= self.auto_dist_left_cm
                        self.auto_state = AutoSubState.DECIDE_AND_TURN
                        self.auto_state_start_ms = now_ms
            elif self.auto_state == AutoSubState.DECIDE_AND_TURN:
                if self.auto_turn_right:
                    target_norm_l = turn_spd
                    target_norm_r = -turn_spd
                else:
                    target_norm_l = -turn_spd
                    target_norm_r = turn_spd
                if elapsed >= m.auto_turn_duration_ms:
                    self.auto_state = AutoSubState.SERVO_RECENTER
                    self.auto_state_start_ms = now_ms
            else:
                if elapsed >= 120:
                    self.auto_state = AutoSubState.DRIVE_FORWARD
                    self.auto_state_start_ms = now_ms

        elif self.active_mode == DriveMode.MODE_4_PARALLEL_PARK:
            elapsed = now_ms - self.park_state_start_ms
            search_spd = m.park_search_speed_pct / 100.0
            man_spd = m.park_maneuver_speed_pct / 100.0
            if self.park_state == ParkSubState.TURN_SENSOR_SIDE:
                front_servo = m.servo_angle_right_deg
                if elapsed >= m.auto_servo_settle_ms:
                    self.park_state = ParkSubState.PASS_FIRST_OBSTACLE
                    self.park_state_start_ms = now_ms
            elif self.park_state == ParkSubState.PASS_FIRST_OBSTACLE:
                front_servo = m.servo_angle_right_deg
                throttle_norm = search_spd
                target_norm_l = search_spd
                target_norm_r = search_spd
                if front_dist_cm > m.park_gap_min_depth_cm and elapsed >= 250:
                    self.park_state = ParkSubState.MEASURE_GAP
                    self.park_state_start_ms = now_ms
                    self.park_gap_start_ms = now_ms
                    self.park_gap_start_dist_cm = odom_abs_cm
            elif self.park_state == ParkSubState.MEASURE_GAP:
                front_servo = m.servo_angle_right_deg
                throttle_norm = search_spd
                target_norm_l = search_spd
                target_norm_r = search_spd
                if front_dist_cm >= m.park_gap_min_depth_cm:
                    gap_ok = (
                        (odom_abs_cm - self.park_gap_start_dist_cm) >= m.park_min_gap_cm
                        if odom_active
                        else (now_ms - self.park_gap_start_ms) >= m.park_min_gap_time_ms
                    )
                    if gap_ok:
                        self.park_state = ParkSubState.STOP_BEFORE_MANEUVER
                        self.park_state_start_ms = now_ms
                else:
                    self.park_gap_start_ms = now_ms
                    self.park_gap_start_dist_cm = odom_abs_cm
            elif self.park_state == ParkSubState.STOP_BEFORE_MANEUVER:
                front_servo = m.servo_angle_right_deg
                is_braking = True
                if elapsed >= m.auto_brake_wait_ms:
                    self.park_state = ParkSubState.PHASE_T1_BACK_RIGHT
                    self.park_state_start_ms = now_ms
            elif self.park_state == ParkSubState.PHASE_T1_BACK_RIGHT:
                front_servo = m.servo_angle_right_deg
                rear_servo = m.servo_angle_right_deg
                if rear_dist_cm <= c.adas_critical_dist_cm:
                    adas_rev_blocked = True
                    is_braking = True
                    self.park_state = ParkSubState.PHASE_T3_BACK_LEFT
                    self.park_state_start_ms = now_ms
                else:
                    throttle_norm = -man_spd
                    target_norm_l = -man_spd
                    target_norm_r = -man_spd * 0.25
                    if elapsed >= m.park_t1_back_right_ms:
                        self.park_state = ParkSubState.PHASE_T2_BACK_STRAIGHT
                        self.park_state_start_ms = now_ms
            elif self.park_state == ParkSubState.PHASE_T2_BACK_STRAIGHT:
                if rear_dist_cm <= c.adas_critical_dist_cm:
                    adas_rev_blocked = True
                    is_braking = True
                    self.park_state = ParkSubState.PHASE_T3_BACK_LEFT
                    self.park_state_start_ms = now_ms
                else:
                    throttle_norm = -man_spd
                    target_norm_l = -man_spd
                    target_norm_r = -man_spd
                    if elapsed >= m.park_t2_back_straight_ms:
                        self.park_state = ParkSubState.PHASE_T3_BACK_LEFT
                        self.park_state_start_ms = now_ms
            elif self.park_state == ParkSubState.PHASE_T3_BACK_LEFT:
                if rear_dist_cm <= c.adas_critical_dist_cm:
                    adas_rev_blocked = True
                    is_braking = True
                    self.park_state = ParkSubState.PHASE_T4_ALIGN_FWD
                    self.park_state_start_ms = now_ms
                else:
                    throttle_norm = -man_spd
                    target_norm_l = -man_spd * 0.25
                    target_norm_r = -man_spd
                    if elapsed >= m.park_t3_back_left_ms:
                        self.park_state = ParkSubState.PHASE_T4_ALIGN_FWD
                        self.park_state_start_ms = now_ms
            elif self.park_state == ParkSubState.PHASE_T4_ALIGN_FWD:
                if front_dist_cm <= c.adas_critical_dist_cm:
                    adas_fwd_blocked = True
                    is_braking = True
                    self.park_state = ParkSubState.DONE
                    self.park_state_start_ms = now_ms
                else:
                    throttle_norm = search_spd * 0.85
                    target_norm_l = throttle_norm
                    target_norm_r = throttle_norm
                    if elapsed >= m.park_t4_forward_align_ms:
                        self.park_state = ParkSubState.DONE
                        self.park_state_start_ms = now_ms
            else:
                is_braking = True

        target_pwm_l = map_norm_to_pwm(target_norm_l, c.min_pwm, c.max_pwm)
        target_pwm_r = map_norm_to_pwm(target_norm_r, c.min_pwm, c.max_pwm)

        if odom is not None and odom.active and abs(target_pwm_l) > 1.0 and abs(target_pwm_r) > 1.0:
            trim = odom.compute_sync_trim(throttle_norm, steer_norm)
            target_pwm_l = _clamp(target_pwm_l + trim, -float(c.max_pwm), float(c.max_pwm))
            target_pwm_r = _clamp(target_pwm_r - trim, -float(c.max_pwm), float(c.max_pwm))

        self.current_pwm_left = slew_limit(
            self.current_pwm_left, target_pwm_l, c.pwm_slew_rate_per_sec, dt_s
        )
        self.current_pwm_right = slew_limit(
            self.current_pwm_right, target_pwm_r, c.pwm_slew_rate_per_sec, dt_s
        )

        is_reversing = (target_norm_l < -0.02 and target_norm_r < -0.02) or (
            self.current_pwm_left < -10.0 and self.current_pwm_right < -10.0
        )

        brake_led = False
        if not is_reversing:
            if adas_front_active or adas_fwd_blocked or adas_rev_blocked or is_braking:
                brake_led = True
            elif (
                abs(throttle_norm) < 0.02
                and abs(steer_norm) < 0.02
                and (abs(self.current_pwm_left) > 15.0 or abs(self.current_pwm_right) > 15.0)
            ):
                brake_led = True
                self.brake_hold_until_ms = now_ms + c.brake_light_hold_ms
            elif throttle_norm < self.prev_target_speed_norm - 0.08:
                brake_led = True
                self.brake_hold_until_ms = now_ms + c.brake_light_hold_ms
            elif self.brake_hold_until_ms > now_ms:
                brake_led = True
            elif (
                abs(target_norm_l) < 0.02
                and abs(target_norm_r) < 0.02
                and self.active_mode == DriveMode.MODE_1_CRUISE
                and pkt.cruise_speed_pct == 0
            ):
                brake_led = True
        elif adas_rear_active or adas_rev_blocked:
            brake_led = True

        self.prev_target_speed_norm = throttle_norm

        if is_reversing or adas_rev_blocked:
            reverse_led = is_reversing
            park_led = self._park_led_color(rear_dist_cm)
            if rear_dist_cm < c.park_led_green_cm:
                buzzer = self._update_buzzer(now_ms, self._park_beep_half_ms(rear_dist_cm), True)
            else:
                buzzer = self._update_buzzer(now_ms, c.reverse_beep_period_ms // 2, True)
        else:
            reverse_led = False
            if front_servo == m.servo_angle_center_deg:
                park_led = self._park_led_color(front_dist_cm)
                if front_dist_cm < c.park_led_green_cm:
                    buzzer = self._update_buzzer(
                        now_ms, self._park_beep_half_ms(front_dist_cm), True
                    )
                else:
                    buzzer = self._update_buzzer(now_ms, 200, False)
            else:
                park_led = ParkLedColor.GREEN
                buzzer = self._update_buzzer(now_ms, 200, False)

        avg_pwm = 0.5 * (self.current_pwm_left + self.current_pwm_right)
        speed_pct = int(round(_clamp((avg_pwm / c.max_pwm) * 100.0, -100.0, 100.0)))

        return VehicleCommandOutput(
            sys_state=self.sys_state,
            active_mode=self.active_mode,
            pwm_left=int(self.current_pwm_left),
            pwm_right=int(self.current_pwm_right),
            front_servo_angle_deg=front_servo,
            rear_servo_angle_deg=rear_servo,
            park_led_color=park_led,
            brake_led_on=brake_led,
            reverse_led_on=reverse_led,
            buzzer_on=buzzer,
            adas_active=adas_front_active or adas_rear_active,
            adas_forward_blocked=adas_fwd_blocked,
            adas_reverse_blocked=adas_rev_blocked,
            speed_display_pct=speed_pct,
            actual_speed_cms=odom_speed_cms,
        )
