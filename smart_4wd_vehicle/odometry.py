"""2x LM393 (FC-03) 20-yarikli optik enkoder odometri ve PI duz gidis hiz esitleme."""

import math
from typing import Tuple

from .config import CONFIG, VehicleConfig


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class WheelOdometry:
    """esp32/common/wheel_odometry.c birebir Python eslenigi."""

    def __init__(self, cfg: VehicleConfig = CONFIG) -> None:
        self.cfg = cfg
        self.ticks_left = 0
        self.ticks_right = 0
        self.prev_ticks_left = 0
        self.prev_ticks_right = 0
        self.last_pulse_us_left = 0
        self.last_pulse_us_right = 0
        self.last_period_us_left = 0
        self.last_period_us_right = 0
        self.last_dir_left = 1
        self.last_dir_right = 1
        self.has_pulse_left = False
        self.has_pulse_right = False
        self.time_since_pulse_s_left = 0.0
        self.time_since_pulse_s_right = 0.0
        self.dist_left_cm = 0.0
        self.dist_right_cm = 0.0
        self.heading_deg = 0.0
        self.vel_left_cms = 0.0
        self.vel_right_cms = 0.0
        self.vehicle_speed_cms = 0.0
        self.total_distance_cm = 0.0
        self.traveled_abs_cm = 0.0
        self.active = False
        self.motor_gate_enabled = False
        self.motor_active_left = False
        self.motor_active_right = False
        self.motor_idle_s_left = cfg.odometry.enc_idle_gate_hold_ms * 0.001 + 1.0
        self.motor_idle_s_right = cfg.odometry.enc_idle_gate_hold_ms * 0.001 + 1.0

    def reset_distance(self) -> None:
        self.dist_left_cm = 0.0
        self.dist_right_cm = 0.0
        self.heading_deg = 0.0
        self.total_distance_cm = 0.0
        self.traveled_abs_cm = 0.0

    def set_motor_active(self, left_active: bool, right_active: bool) -> None:
        self.motor_gate_enabled = True
        self.motor_active_left = left_active
        self.motor_active_right = right_active
        if left_active:
            self.motor_idle_s_left = 0.0
        if right_active:
            self.motor_idle_s_right = 0.0

    def is_channel_gated(self, is_right_wheel: bool) -> bool:
        if not self.motor_gate_enabled:
            return False
        hold_s = self.cfg.odometry.enc_idle_gate_hold_ms * 0.001
        if not is_right_wheel:
            return (not self.motor_active_left) and (self.motor_idle_s_left >= hold_s)
        return (not self.motor_active_right) and (self.motor_idle_s_right >= hold_s)

    def on_pulse_isr(self, is_right_wheel: bool, motor_dir_sign: int, now_us: int) -> bool:
        if self.is_channel_gated(is_right_wheel):
            return False
        step = -1 if motor_dir_sign < 0 else 1
        min_dt = self.cfg.odometry.enc_min_pulse_interval_us
        now32 = now_us & 0xFFFFFFFF

        if not is_right_wheel:
            if self.has_pulse_left:
                dt_us = (now32 - self.last_pulse_us_left) & 0xFFFFFFFF
                if dt_us < min_dt:
                    return False
                self.last_period_us_left = dt_us
            self.last_pulse_us_left = now32
            self.last_dir_left = step
            self.has_pulse_left = True
            self.ticks_left += step
        else:
            if self.has_pulse_right:
                dt_us = (now32 - self.last_pulse_us_right) & 0xFFFFFFFF
                if dt_us < min_dt:
                    return False
                self.last_period_us_right = dt_us
            self.last_pulse_us_right = now32
            self.last_dir_right = step
            self.has_pulse_right = True
            self.ticks_right += step

        self.active = True
        return True

    def _update_wheel_vel_mt(
        self,
        prev_vel: float,
        d_ticks: int,
        dist_cm: float,
        period_us: int,
        dir_sign: int,
        cm_per_tick: float,
        dt_s: float,
        time_since_pulse_s: float,
    ) -> Tuple[float, float]:
        alpha = self.cfg.odometry.enc_vel_ema_alpha
        timeout_s = self.cfg.odometry.enc_pulse_timeout_us * 1e-6
        vel = prev_vel

        if abs(d_ticks) >= 2:
            time_since_pulse_s = 0.0
            inst_v = dist_cm / dt_s
            vel = (1.0 - alpha) * prev_vel + alpha * inst_v
        elif abs(d_ticks) == 1:
            time_since_pulse_s = 0.0
            if period_us > 0:
                sign_f = -1.0 if dir_sign < 0 else 1.0
                inst_v = sign_f * ((cm_per_tick * 1e6) / period_us)
            else:
                inst_v = dist_cm / dt_s
            vel = (1.0 - alpha) * prev_vel + alpha * inst_v
        else:
            time_since_pulse_s += dt_s
            if time_since_pulse_s >= timeout_s:
                vel = 0.0
            elif time_since_pulse_s > 0.005:
                max_v = cm_per_tick / time_since_pulse_s
                if abs(vel) > max_v:
                    vel = max_v if vel >= 0.0 else -max_v

        return vel, time_since_pulse_s

    def update(self, dt_s: float) -> None:
        if dt_s <= 0.0:
            dt_s = 0.01
        if self.motor_gate_enabled:
            if self.motor_active_left:
                self.motor_idle_s_left = 0.0
            elif self.motor_idle_s_left < 10.0:
                self.motor_idle_s_left += dt_s

            if self.motor_active_right:
                self.motor_idle_s_right = 0.0
            elif self.motor_idle_s_right < 10.0:
                self.motor_idle_s_right += dt_s

        cur_l = self.ticks_left
        cur_r = self.ticks_right
        d_l = cur_l - self.prev_ticks_left
        d_r = cur_r - self.prev_ticks_right
        self.prev_ticks_left = cur_l
        self.prev_ticks_right = cur_r

        cm_per_tick = self.cfg.odometry.wheel_circumference_cm / self.cfg.odometry.enc_slots_per_rev
        dist_l = d_l * cm_per_tick
        dist_r = d_r * cm_per_tick

        self.vel_left_cms, self.time_since_pulse_s_left = self._update_wheel_vel_mt(
            self.vel_left_cms,
            d_l,
            dist_l,
            self.last_period_us_left,
            self.last_dir_left,
            cm_per_tick,
            dt_s,
            self.time_since_pulse_s_left,
        )
        self.vel_right_cms, self.time_since_pulse_s_right = self._update_wheel_vel_mt(
            self.vel_right_cms,
            d_r,
            dist_r,
            self.last_period_us_right,
            self.last_dir_right,
            cm_per_tick,
            dt_s,
            self.time_since_pulse_s_right,
        )
        self.vehicle_speed_cms = 0.5 * (self.vel_left_cms + self.vel_right_cms)

        self.dist_left_cm += dist_l
        self.dist_right_cm += dist_r
        avg_d = 0.5 * (dist_l + dist_r)
        self.total_distance_cm += avg_d
        self.traveled_abs_cm += abs(avg_d)
        if self.cfg.odometry.wheel_track_width_cm > 1.0:
            self.heading_deg += (
                (dist_l - dist_r) / self.cfg.odometry.wheel_track_width_cm
            ) * (180.0 / math.pi)

    def is_dual_healthy(self) -> bool:
        if not self.active or not self.has_pulse_left or not self.has_pulse_right:
            return False
        if (self.time_since_pulse_s_left < 0.25 and self.time_since_pulse_s_right > 0.45) or (
            self.time_since_pulse_s_right < 0.25 and self.time_since_pulse_s_left > 0.45
        ):
            return False
        return True

    def compute_sync_trim_pi(
        self, throttle_norm: float, steer_norm: float, rel_diff_cm: float = 0.0
    ) -> float:
        if not self.is_dual_healthy():
            return 0.0
        if abs(throttle_norm) < 0.15 or abs(steer_norm) > 0.05:
            return 0.0
        diff_cms = self.vel_right_cms - self.vel_left_cms
        trim = (
            diff_cms * self.cfg.odometry.enc_sync_kp
            + rel_diff_cm * self.cfg.odometry.enc_sync_ki
        )
        lim = self.cfg.odometry.enc_sync_max_pwm_trim
        return _clamp(trim, -lim, lim)

    def compute_sync_trim(self, throttle_norm: float, steer_norm: float) -> float:
        return self.compute_sync_trim_pi(throttle_norm, steer_norm, 0.0)
