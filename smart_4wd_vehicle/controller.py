"""Deadzone/Expo, Cift Yonlu PD ADAS, Eldiven Buton, LM393 PI Senkronizasyon ve Durum Makinesi."""

from dataclasses import dataclass
from enum import IntEnum
from typing import Optional, Tuple

from .config import CONFIG, VehicleConfig
from .odometry import WheelOdometry
from .espnow_protocol import (
    ESPNOW_FLAG_AUTO_RUNNING,
    ESPNOW_FLAG_CALIBRATED,
    ESPNOW_FLAG_PARK_LEFT,
    ESPNOW_FLAG_PARK_RUNNING,
    DriveMode,
    EspNowControlPacket,
)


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


def _mix_differential_desat(throttle_norm: float, steer_eff: float) -> Tuple[float, float]:
    raw_l = throttle_norm + steer_eff
    raw_r = throttle_norm - steer_eff
    max_mag = max(abs(raw_l), abs(raw_r))
    if max_mag > 1.0:
        raw_l /= max_mag
        raw_r /= max_mag
    return raw_l, raw_r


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
    if abs_c < 0.08:
        mag = ((abs_c - 0.01) / 0.07) * float(min_pwm)
    else:
        mag = float(min_pwm) + ((abs_c - 0.08) / 0.92) * float(max_pwm - min_pwm)
    return sign * mag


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
    prev_blocked: bool = False,
) -> Tuple[float, bool, bool]:
    c = cfg.control
    block_thresh = (
        c.adas_critical_dist_cm + c.adas_hysteresis_cm
        if prev_blocked
        else c.adas_critical_dist_cm
    )
    if dist_cm <= block_thresh:
        return 0.0, True, True

    v_pos = max(0.0, approach_speed_cms)
    eff_dist = dist_cm - 0.5 * c.adas_kd * v_pos
    if eff_dist >= c.adas_engage_dist_cm:
        return 1.0, False, False

    span_cm = max(1.0, c.adas_engage_dist_cm - c.adas_ref_dist_cm)
    brake_demand = _clamp(c.adas_kp * ((c.adas_engage_dist_cm - eff_dist) / span_cm), 0.0, 1.0)
    scale = _clamp(1.0 - brake_demand, 0.0, 1.0)
    return scale, brake_demand > 0.05, False


class GloveButtonManager:
    """4 modda akilli gorevli 3 eldiven butonu (debouncing + mod bazli kontroller)."""

    def __init__(self, cfg: VehicleConfig = CONFIG) -> None:
        self.cfg = cfg
        self.raw_state = [False, False, False]
        self.stable_state = [False, False, False]
        self.last_change_ms = [0, 0, 0]
        self.current_mode = DriveMode.MODE_1_CRUISE
        self.cruise_speed_pct = 0
        self.joystick_max_speed_pct = cfg.control.joystick_max_cap_pct
        self.auto_speed_pct = cfg.control.auto_speed_mid_pct
        self.auto_running = False
        self.park_left = False
        self.park_running = False

    def get_active_speed_pct(self) -> int:
        if self.current_mode == DriveMode.MODE_1_CRUISE:
            return self.cruise_speed_pct
        if self.current_mode == DriveMode.MODE_2_JOYSTICK:
            return self.joystick_max_speed_pct
        if self.current_mode == DriveMode.MODE_3_AUTONOMOUS:
            return self.auto_speed_pct
        return 0

    def get_packet_flags(self) -> int:
        flags = ESPNOW_FLAG_CALIBRATED
        if self.auto_running:
            flags |= ESPNOW_FLAG_AUTO_RUNNING
        if self.park_left:
            flags |= ESPNOW_FLAG_PARK_LEFT
        if self.park_running:
            flags |= ESPNOW_FLAG_PARK_RUNNING
        return flags

    def update(
        self,
        now_ms: int,
        btn_mode_pressed: bool,
        btn_speed_up_pressed: bool,
        btn_speed_down_pressed: bool,
    ) -> None:
        c = self.cfg.control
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
                        self.auto_running = False
                        self.park_running = False
                        if self.current_mode == DriveMode.MODE_1_CRUISE:
                            self.cruise_speed_pct = 0
                    elif i == 1:
                        if self.current_mode == DriveMode.MODE_1_CRUISE:
                            self.cruise_speed_pct = min(
                                c.cruise_max_speed_pct,
                                self.cruise_speed_pct + c.cruise_speed_step_pct,
                            )
                        elif self.current_mode == DriveMode.MODE_2_JOYSTICK:
                            self.joystick_max_speed_pct = min(
                                c.joystick_max_cap_pct,
                                self.joystick_max_speed_pct + c.joystick_cap_step_pct,
                            )
                        elif self.current_mode == DriveMode.MODE_3_AUTONOMOUS:
                            self.auto_running = not self.auto_running
                        elif self.current_mode == DriveMode.MODE_4_PARALLEL_PARK:
                            if not self.park_running:
                                self.park_left = not self.park_left
                    elif i == 2:
                        if self.current_mode == DriveMode.MODE_1_CRUISE:
                            self.cruise_speed_pct = max(
                                0,
                                self.cruise_speed_pct - c.cruise_speed_step_pct,
                            )
                        elif self.current_mode == DriveMode.MODE_2_JOYSTICK:
                            self.joystick_max_speed_pct = max(
                                c.joystick_min_cap_pct,
                                self.joystick_max_speed_pct - c.joystick_cap_step_pct,
                            )
                        elif self.current_mode == DriveMode.MODE_3_AUTONOMOUS:
                            if self.auto_speed_pct == c.auto_speed_mid_pct:
                                self.auto_speed_pct = c.auto_speed_high_pct
                            elif self.auto_speed_pct == c.auto_speed_high_pct:
                                self.auto_speed_pct = c.auto_speed_low_pct
                            else:
                                self.auto_speed_pct = c.auto_speed_mid_pct
                        elif self.current_mode == DriveMode.MODE_4_PARALLEL_PARK:
                            self.park_running = not self.park_running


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
    emergency_brake: bool
    armed: bool
    speed_display_pct: int
    actual_speed_cms: float
    auto_paused: bool = False
    park_paused: bool = False
    park_left_side: bool = False
    park_completed: bool = False
    target_speed_pct: int = 0


class VehicleFSM:
    """esp32/common/drive_control.c ile birebir eslenik arac durum makinesi."""

    def __init__(self, start_ms: int = 0, cfg: VehicleConfig = CONFIG) -> None:
        self.cfg = cfg
        self.sys_state = SystemState.BOOT_SELFTEST
        self.active_mode = DriveMode.MODE_1_CRUISE
        self.boot_start_ms = start_ms
        self.last_rx_ms = 0
        self.last_rx_seq = 0
        self.rx_packet_count = 0
        self.rx_dropped_packets = 0
        self.has_ever_connected = False
        self.rx_seen_first_packet = False
        self.armed = False
        self.last_pkt: Optional[EspNowControlPacket] = None

        self.current_pwm_left = 0.0
        self.current_pwm_right = 0.0
        self.prev_target_speed_norm = 0.0
        self.brake_hold_until_ms = 0

        self.front_adas_latched_block = False
        self.rear_adas_latched_block = False
        self.straight_sync_active = False
        self.straight_ref_diff_cm = 0.0

        self.auto_state = AutoSubState.DRIVE_FORWARD
        self.auto_state_start_ms = start_ms
        self.auto_dist_right_cm = 0.0
        self.auto_dist_left_cm = 0.0
        self.auto_turn_start_heading_deg = 0.0
        self.auto_turn_right = True
        self.auto_turn_180 = False

        self.park_state = ParkSubState.TURN_SENSOR_SIDE
        self.park_state_start_ms = start_ms
        self.park_gap_start_ms = start_ms
        self.park_gap_start_dist_cm = 0.0
        self.park_turn_start_heading_deg = 0.0
        self.park_saw_first_wall = False
        self.park_rear_needs_settle = False
        self.park_left_side = False

        self.last_beep_toggle_ms = start_ms
        self.buzzer_phase = False

    def _reset_mode3(self, now_ms: int) -> None:
        self.auto_state = AutoSubState.DRIVE_FORWARD
        self.auto_state_start_ms = now_ms
        self.auto_dist_right_cm = 0.0
        self.auto_dist_left_cm = 0.0
        self.auto_turn_start_heading_deg = 0.0
        self.auto_turn_right = True
        self.auto_turn_180 = False

    def _reset_mode4(self, now_ms: int) -> None:
        self.park_state = ParkSubState.TURN_SENSOR_SIDE
        self.park_state_start_ms = now_ms
        self.park_gap_start_ms = now_ms
        self.park_gap_start_dist_cm = 0.0
        self.park_turn_start_heading_deg = 0.0
        self.park_saw_first_wall = False
        self.park_rear_needs_settle = False
        self.park_left_side = False

    def on_espnow_packet(self, pkt: EspNowControlPacket, now_ms: int) -> None:
        if (pkt.flags & ESPNOW_FLAG_CALIBRATED) == 0:
            return

        if self.rx_seen_first_packet:
            delta = (pkt.seq_num - self.last_rx_seq) & 0xFFFF
            if 1 < delta < 1000:
                self.rx_dropped_packets += delta - 1

        self.last_pkt = pkt
        self.last_rx_ms = now_ms
        self.last_rx_seq = pkt.seq_num
        self.rx_packet_count += 1
        self.rx_seen_first_packet = True

        if not self.has_ever_connected:
            self.has_ever_connected = True
            self.active_mode = pkt.mode
            self._reset_mode3(now_ms)
            self._reset_mode4(now_ms)
        elif pkt.mode != self.active_mode:
            self.active_mode = pkt.mode
            self.front_adas_latched_block = False
            self.rear_adas_latched_block = False
            self.straight_sync_active = False
            if pkt.mode == DriveMode.MODE_3_AUTONOMOUS:
                self._reset_mode3(now_ms)
            elif pkt.mode == DriveMode.MODE_4_PARALLEL_PARK:
                self._reset_mode4(now_ms)

        if self.sys_state in (SystemState.WAIT_SIGNAL, SystemState.FAILSAFE):
            self.sys_state = SystemState.RUNNING

    def _is_packet_neutral_for_arming(self, pkt: EspNowControlPacket) -> bool:
        c = self.cfg.control
        imu_neutral = (
            abs(pkt.pitch_deg) <= c.deadzone_pitch_deg
            and abs(pkt.roll_deg) <= c.deadzone_roll_deg
        )
        if pkt.mode == DriveMode.MODE_1_CRUISE:
            return pkt.cruise_speed_pct == 0
        if pkt.mode == DriveMode.MODE_2_JOYSTICK:
            return imu_neutral
        if pkt.mode == DriveMode.MODE_3_AUTONOMOUS:
            return imu_neutral and (pkt.flags & ESPNOW_FLAG_AUTO_RUNNING) == 0
        if pkt.mode == DriveMode.MODE_4_PARALLEL_PARK:
            return imu_neutral and (pkt.flags & ESPNOW_FLAG_PARK_RUNNING) == 0
        return imu_neutral and pkt.cruise_speed_pct == 0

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
        odom_heading_deg = odom.heading_deg if odom is not None else 0.0
        odom_active = odom is not None and odom.active
        odom_dual_healthy = odom is not None and odom.is_dual_healthy()

        if self.sys_state == SystemState.BOOT_SELFTEST:
            elapsed = now_ms - self.boot_start_ms
            step = elapsed // t.selftest_step_ms
            front_servo = m.servo_angle_center_deg
            rear_servo = m.servo_angle_center_deg
            park_led = ParkLedColor.OFF
            brake_led = False
            reverse_led = False
            buzzer = False
            if step == 0:
                front_servo = m.servo_angle_right_deg
                park_led = ParkLedColor.GREEN
            elif step in (1, 2):
                front_servo = m.servo_angle_left_deg
                park_led = ParkLedColor.YELLOW
            elif step == 3:
                front_servo = m.servo_angle_center_deg
                park_led = ParkLedColor.RED
            elif step == 4:
                rear_servo = m.servo_angle_right_deg
                brake_led = True
            elif step in (5, 6):
                rear_servo = m.servo_angle_left_deg
                reverse_led = True
            elif step == 7:
                rear_servo = m.servo_angle_center_deg
                buzzer = elapsed < (7 * t.selftest_step_ms + 200)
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
                emergency_brake=False,
                armed=self.armed,
                speed_display_pct=0,
                actual_speed_cms=odom_speed_cms,
            )

        if not self.rx_seen_first_packet:
            self.sys_state = SystemState.WAIT_SIGNAL
        elif (now_ms - self.last_rx_ms) > t.failsafe_timeout_ms:
            self.sys_state = SystemState.FAILSAFE
            self.armed = False
            self.straight_sync_active = False
        else:
            self.sys_state = SystemState.RUNNING

        if self.sys_state == SystemState.WAIT_SIGNAL:
            self.current_pwm_left = 0.0
            self.current_pwm_right = 0.0
            self.armed = False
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
                emergency_brake=True,
                armed=False,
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
                emergency_brake=True,
                armed=False,
                speed_display_pct=0,
                actual_speed_cms=odom_speed_cms,
            )

        pkt = self.last_pkt
        assert pkt is not None

        if not self.armed:
            if self._is_packet_neutral_for_arming(pkt):
                self.armed = True
            else:
                self.current_pwm_left = 0.0
                self.current_pwm_right = 0.0
                return VehicleCommandOutput(
                    sys_state=SystemState.RUNNING,
                    active_mode=self.active_mode,
                    pwm_left=0,
                    pwm_right=0,
                    front_servo_angle_deg=m.servo_angle_center_deg,
                    rear_servo_angle_deg=m.servo_angle_center_deg,
                    park_led_color=ParkLedColor.YELLOW,
                    brake_led_on=True,
                    reverse_led_on=False,
                    buzzer_on=False,
                    adas_active=False,
                    adas_forward_blocked=False,
                    adas_reverse_blocked=False,
                    emergency_brake=True,
                    armed=False,
                    speed_display_pct=0,
                    actual_speed_cms=odom_speed_cms,
                )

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
        auto_paused = False
        park_paused = False
        park_left_side = False
        park_completed = False
        target_speed_pct = 0

        if self.active_mode == DriveMode.MODE_1_CRUISE:
            target_speed_pct = min(pkt.cruise_speed_pct, c.cruise_max_speed_pct)
            adas_scale, adas_front_active, adas_fwd_blocked = compute_adas_throttle_scale(
                front_dist_cm,
                front_approach_cms,
                self.cfg,
                prev_blocked=self.front_adas_latched_block,
            )
            self.front_adas_latched_block = adas_fwd_blocked
            self.rear_adas_latched_block = False
            if pkt.cruise_speed_pct == 0:
                steer_norm = 0.0
                throttle_norm = 0.0
                is_braking = True
            else:
                steer_norm = apply_deadzone_and_expo(
                    pkt.roll_deg, c.deadzone_roll_deg, c.max_tilt_deg, c.expo_factor
                )
                base_speed = pkt.cruise_speed_pct / 100.0
                throttle_norm = 0.0 if adas_fwd_blocked else base_speed * adas_scale
            target_norm_l, target_norm_r = _mix_differential_desat(
                throttle_norm, steer_norm * 0.70
            )

        elif self.active_mode == DriveMode.MODE_2_JOYSTICK:
            if c.joystick_min_cap_pct <= pkt.cruise_speed_pct <= c.joystick_max_cap_pct:
                cap_scale = pkt.cruise_speed_pct / 100.0
                target_speed_pct = pkt.cruise_speed_pct
            else:
                cap_scale = 1.0
                target_speed_pct = c.joystick_max_cap_pct
            raw_throttle = (
                apply_deadzone_and_expo(
                    pkt.pitch_deg, c.deadzone_pitch_deg, c.max_tilt_deg, c.expo_factor
                )
                * cap_scale
            )
            steer_norm = (
                apply_deadzone_and_expo(
                    pkt.roll_deg, c.deadzone_roll_deg, c.max_tilt_deg, c.expo_factor
                )
                * cap_scale
            )
            front_scale, adas_front_active, adas_fwd_blocked = compute_adas_throttle_scale(
                front_dist_cm,
                front_approach_cms,
                self.cfg,
                prev_blocked=self.front_adas_latched_block,
            )
            rear_scale, adas_rear_active, adas_rev_blocked = compute_adas_throttle_scale(
                rear_dist_cm,
                rear_approach_cms,
                self.cfg,
                prev_blocked=self.rear_adas_latched_block,
            )
            self.front_adas_latched_block = adas_fwd_blocked
            self.rear_adas_latched_block = adas_rev_blocked
            if raw_throttle > 0.0:
                throttle_norm = 0.0 if adas_fwd_blocked else raw_throttle * front_scale
            elif raw_throttle < 0.0:
                throttle_norm = 0.0 if adas_rev_blocked else raw_throttle * rear_scale
            target_norm_l, target_norm_r = _mix_differential_desat(
                throttle_norm, steer_norm * 0.85
            )

        elif self.active_mode == DriveMode.MODE_3_AUTONOMOUS:
            auto_run = (pkt.flags & ESPNOW_FLAG_AUTO_RUNNING) != 0
            elapsed = now_ms - self.auto_state_start_ms
            if c.auto_speed_low_pct <= pkt.cruise_speed_pct <= 100:
                auto_spd = pkt.cruise_speed_pct / 100.0
                target_speed_pct = pkt.cruise_speed_pct
            else:
                auto_spd = m.auto_cruise_speed_pct / 100.0
                target_speed_pct = m.auto_cruise_speed_pct
            turn_spd = m.auto_turn_speed_pct / 100.0
            if not auto_run:
                is_braking = True
                throttle_norm = 0.0
                target_norm_l = 0.0
                target_norm_r = 0.0
                self._reset_mode3(now_ms)
                auto_paused = True
            elif self.auto_state == AutoSubState.DRIVE_FORWARD:
                auto_scale, adas_front_active, adas_fwd_blocked = compute_adas_throttle_scale(
                    front_dist_cm,
                    front_approach_cms,
                    self.cfg,
                    prev_blocked=self.front_adas_latched_block,
                )
                self.front_adas_latched_block = adas_fwd_blocked
                if front_dist_cm <= m.auto_obstacle_stop_cm or adas_fwd_blocked:
                    self.auto_state = AutoSubState.BRAKE_WAIT
                    self.auto_state_start_ms = now_ms
                    is_braking = True
                else:
                    throttle_norm = auto_spd * auto_scale
                    target_norm_l = throttle_norm
                    target_norm_r = throttle_norm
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
                if elapsed >= m.auto_servo_sweep180_ms:
                    self.auto_dist_left_cm = front_dist_cm
                    if (
                        self.auto_dist_right_cm < m.auto_obstacle_stop_cm
                        and self.auto_dist_left_cm < m.auto_obstacle_stop_cm
                    ):
                        self.auto_turn_180 = True
                        self.auto_state = AutoSubState.REVERSE_ESCAPE
                    else:
                        self.auto_turn_180 = False
                        self.auto_turn_right = self.auto_dist_right_cm >= self.auto_dist_left_cm
                        self.auto_turn_start_heading_deg = odom_heading_deg
                        self.auto_state = AutoSubState.DECIDE_AND_TURN
                    self.auto_state_start_ms = now_ms
            elif self.auto_state == AutoSubState.REVERSE_ESCAPE:
                if rear_dist_cm <= c.adas_critical_dist_cm:
                    adas_rev_blocked = True
                    is_braking = True
                    self.auto_turn_right = self.auto_dist_right_cm >= self.auto_dist_left_cm
                    self.auto_turn_start_heading_deg = odom_heading_deg
                    self.auto_state = AutoSubState.DECIDE_AND_TURN
                    self.auto_state_start_ms = now_ms
                else:
                    throttle_norm = -0.45
                    target_norm_l = -0.45
                    target_norm_r = -0.45
                    if elapsed >= m.auto_reverse_escape_ms:
                        self.auto_turn_right = self.auto_dist_right_cm >= self.auto_dist_left_cm
                        self.auto_turn_start_heading_deg = odom_heading_deg
                        self.auto_state = AutoSubState.DECIDE_AND_TURN
                        self.auto_state_start_ms = now_ms
            elif self.auto_state == AutoSubState.DECIDE_AND_TURN:
                target_deg = (
                    2.0 * m.auto_turn_target_deg if self.auto_turn_180 else m.auto_turn_target_deg
                )
                dur_ms = (
                    2 * m.auto_turn_duration_ms if self.auto_turn_180 else m.auto_turn_duration_ms
                )
                if self.auto_turn_right:
                    target_norm_l = turn_spd
                    target_norm_r = -turn_spd
                else:
                    target_norm_l = -turn_spd
                    target_norm_r = turn_spd
                if odom_dual_healthy:
                    turned = abs(odom_heading_deg - self.auto_turn_start_heading_deg)
                    turn_done = turned >= target_deg or elapsed >= (2 * dur_ms)
                else:
                    turn_done = elapsed >= dur_ms
                if turn_done:
                    self.auto_state = AutoSubState.SERVO_RECENTER
                    self.auto_state_start_ms = now_ms
            else:
                is_braking = True
                if elapsed >= m.auto_servo_recenter_ms:
                    self.auto_state = AutoSubState.DRIVE_FORWARD
                    self.auto_state_start_ms = now_ms

        elif self.active_mode == DriveMode.MODE_4_PARALLEL_PARK:
            park_run = (pkt.flags & ESPNOW_FLAG_PARK_RUNNING) != 0
            req_left = (pkt.flags & ESPNOW_FLAG_PARK_LEFT) != 0
            elapsed = now_ms - self.park_state_start_ms
            search_spd = m.park_search_speed_pct / 100.0
            man_spd = m.park_maneuver_speed_pct / 100.0
            if not park_run:
                self._reset_mode4(now_ms)
                self.park_left_side = req_left
                side_servo = m.servo_angle_left_deg if self.park_left_side else m.servo_angle_right_deg
                front_servo = side_servo
                rear_servo = m.servo_angle_center_deg
                is_braking = True
                throttle_norm = 0.0
                target_norm_l = 0.0
                target_norm_r = 0.0
                park_paused = True
                park_left_side = self.park_left_side
            else:
                side_servo = m.servo_angle_left_deg if self.park_left_side else m.servo_angle_right_deg
                park_left_side = self.park_left_side
                if self.park_state == ParkSubState.TURN_SENSOR_SIDE:
                    self.park_left_side = req_left
                    side_servo = m.servo_angle_left_deg if self.park_left_side else m.servo_angle_right_deg
                    park_left_side = self.park_left_side
                    front_servo = side_servo
                    if elapsed >= m.auto_servo_settle_ms:
                        self.park_saw_first_wall = False
                        self.park_state = ParkSubState.PASS_FIRST_OBSTACLE
                        self.park_state_start_ms = now_ms
                elif self.park_state == ParkSubState.PASS_FIRST_OBSTACLE:
                    front_servo = side_servo
                    throttle_norm = search_spd
                    target_norm_l = search_spd
                    target_norm_r = search_spd
                    if front_dist_cm <= m.park_side_wall_max_cm:
                        self.park_saw_first_wall = True
                    if (
                        self.park_saw_first_wall
                        and front_dist_cm > m.park_gap_min_depth_cm
                        and elapsed >= 250
                    ):
                        self.park_state = ParkSubState.MEASURE_GAP
                        self.park_state_start_ms = now_ms
                        self.park_gap_start_ms = now_ms
                        self.park_gap_start_dist_cm = odom_abs_cm
                elif self.park_state == ParkSubState.MEASURE_GAP:
                    front_servo = side_servo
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
                    elif front_dist_cm < (m.park_gap_min_depth_cm - m.park_gap_hysteresis_cm):
                        self.park_gap_start_ms = now_ms
                        self.park_gap_start_dist_cm = odom_abs_cm
                elif self.park_state == ParkSubState.STOP_BEFORE_MANEUVER:
                    front_servo = side_servo
                    rear_servo = side_servo
                    is_braking = True
                    if elapsed >= m.auto_servo_settle_ms:
                        self.park_turn_start_heading_deg = odom_heading_deg
                        self.park_rear_needs_settle = False
                        self.park_state = ParkSubState.PHASE_T1_BACK_RIGHT
                        self.park_state_start_ms = now_ms
                elif self.park_state == ParkSubState.PHASE_T1_BACK_RIGHT:
                    front_servo = side_servo
                    rear_servo = side_servo
                    if rear_dist_cm <= c.adas_critical_dist_cm:
                        adas_rev_blocked = True
                        is_braking = True
                        self.park_rear_needs_settle = True
                        self.park_state = ParkSubState.PHASE_T3_BACK_LEFT
                        self.park_state_start_ms = now_ms
                    else:
                        throttle_norm = -man_spd
                        if self.park_left_side:
                            target_norm_l = -0.06
                            target_norm_r = -man_spd
                        else:
                            target_norm_l = -man_spd
                            target_norm_r = -0.06
                        if odom_dual_healthy:
                            d_h = abs(odom_heading_deg - self.park_turn_start_heading_deg)
                            t1_done = d_h >= m.park_turn_target_deg or elapsed >= (
                                2 * m.park_t1_back_right_ms
                            )
                        else:
                            t1_done = elapsed >= m.park_t1_back_right_ms
                        if t1_done:
                            self.park_state = ParkSubState.PHASE_T2_BACK_STRAIGHT
                            self.park_state_start_ms = now_ms
                elif self.park_state == ParkSubState.PHASE_T2_BACK_STRAIGHT:
                    if rear_dist_cm <= c.adas_critical_dist_cm and elapsed >= 180:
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
                    if self.park_rear_needs_settle:
                        is_braking = True
                        if elapsed >= m.auto_servo_settle_ms:
                            self.park_rear_needs_settle = False
                            self.park_state_start_ms = now_ms
                    elif rear_dist_cm <= c.adas_critical_dist_cm:
                        adas_rev_blocked = True
                        is_braking = True
                        self.park_state = ParkSubState.PHASE_T4_ALIGN_FWD
                        self.park_state_start_ms = now_ms
                    else:
                        throttle_norm = -man_spd
                        if self.park_left_side:
                            target_norm_l = -man_spd
                            target_norm_r = -0.06
                        else:
                            target_norm_l = -0.06
                            target_norm_r = -man_spd
                        if odom_dual_healthy and elapsed >= 200:
                            rem_h = abs(odom_heading_deg - self.park_turn_start_heading_deg)
                            t3_done = rem_h <= 5.0 or elapsed >= (2 * m.park_t3_back_left_ms)
                        else:
                            t3_done = elapsed >= m.park_t3_back_left_ms
                        if t3_done:
                            self.park_state = ParkSubState.PHASE_T4_ALIGN_FWD
                            self.park_state_start_ms = now_ms
                elif self.park_state == ParkSubState.PHASE_T4_ALIGN_FWD:
                    if front_dist_cm <= c.adas_critical_dist_cm:
                        adas_fwd_blocked = True
                        is_braking = True
                        self.park_state = ParkSubState.DONE
                        self.park_state_start_ms = now_ms
                        park_completed = True
                    else:
                        throttle_norm = search_spd * 0.85
                        target_norm_l = throttle_norm
                        target_norm_r = throttle_norm
                        if elapsed >= m.park_t4_forward_align_ms:
                            self.park_state = ParkSubState.DONE
                            self.park_state_start_ms = now_ms
                            park_completed = True
                else:
                    is_braking = True
                    park_completed = True

        target_pwm_l = map_norm_to_pwm(target_norm_l, c.min_pwm, c.max_pwm)
        target_pwm_r = map_norm_to_pwm(target_norm_r, c.min_pwm, c.max_pwm)

        is_straight_cmd = (
            abs(target_norm_l - target_norm_r) < 0.02
            and abs(throttle_norm) >= 0.15
            and abs(steer_norm) <= 0.05
        )
        if is_straight_cmd and odom is not None and odom_dual_healthy:
            cur_diff_cm = odom.dist_right_cm - odom.dist_left_cm
            if not self.straight_sync_active:
                self.straight_sync_active = True
                self.straight_ref_diff_cm = cur_diff_cm
            rel_diff_cm = cur_diff_cm - self.straight_ref_diff_cm
            trim = odom.compute_sync_trim_pi(throttle_norm, steer_norm, rel_diff_cm)
            target_pwm_l = _clamp(target_pwm_l + trim, -float(c.max_pwm), float(c.max_pwm))
            target_pwm_r = _clamp(target_pwm_r - trim, -float(c.max_pwm), float(c.max_pwm))
        else:
            self.straight_sync_active = False

        emergency_brake = (
            (is_braking and abs(target_pwm_l) < 1.0 and abs(target_pwm_r) < 1.0)
            or (
                adas_fwd_blocked
                and abs(target_pwm_l) < 1.0
                and abs(target_pwm_r) < 1.0
                and (self.current_pwm_left > 1.0 or self.current_pwm_right > 1.0)
            )
            or (
                adas_rev_blocked
                and abs(target_pwm_l) < 1.0
                and abs(target_pwm_r) < 1.0
                and (self.current_pwm_left < -1.0 or self.current_pwm_right < -1.0)
            )
        )

        if emergency_brake:
            self.current_pwm_left = 0.0
            self.current_pwm_right = 0.0
        else:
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
            emergency_brake=emergency_brake,
            armed=self.armed,
            speed_display_pct=speed_pct,
            actual_speed_cms=odom_speed_cms,
            auto_paused=auto_paused,
            park_paused=park_paused,
            park_left_side=park_left_side,
            park_completed=park_completed,
            target_speed_pct=target_speed_pct,
        )
