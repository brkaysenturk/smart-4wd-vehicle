"""2x LM393 (FC-03) 20-yarikli optik enkoder odometri ve duz gidis hiz esitleme."""

from .config import CONFIG, VehicleConfig


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class WheelOdometry:
    """firmware/common/wheel_odometry.c birebir Python eslenigi."""

    def __init__(self, cfg: VehicleConfig = CONFIG) -> None:
        self.cfg = cfg
        self.ticks_left = 0
        self.ticks_right = 0
        self.prev_ticks_left = 0
        self.prev_ticks_right = 0
        self.last_pulse_us_left = 0
        self.last_pulse_us_right = 0
        self.vel_left_cms = 0.0
        self.vel_right_cms = 0.0
        self.vehicle_speed_cms = 0.0
        self.total_distance_cm = 0.0
        self.traveled_abs_cm = 0.0
        self.active = False

    def reset_distance(self) -> None:
        self.total_distance_cm = 0.0
        self.traveled_abs_cm = 0.0

    def on_pulse_isr(self, is_right_wheel: bool, motor_dir_sign: int, now_us: int) -> bool:
        step = -1 if motor_dir_sign < 0 else 1
        min_dt = self.cfg.odometry.enc_min_pulse_interval_us

        if not is_right_wheel:
            if self.last_pulse_us_left != 0 and (now_us - self.last_pulse_us_left) < min_dt:
                return False
            self.last_pulse_us_left = now_us
            self.ticks_left += step
        else:
            if self.last_pulse_us_right != 0 and (now_us - self.last_pulse_us_right) < min_dt:
                return False
            self.last_pulse_us_right = now_us
            self.ticks_right += step

        self.active = True
        return True

    def update(self, dt_s: float) -> None:
        if dt_s <= 0.0:
            dt_s = 0.01
        cur_l = self.ticks_left
        cur_r = self.ticks_right
        d_l = cur_l - self.prev_ticks_left
        d_r = cur_r - self.prev_ticks_right
        self.prev_ticks_left = cur_l
        self.prev_ticks_right = cur_r

        cm_per_tick = self.cfg.odometry.wheel_circumference_cm / self.cfg.odometry.enc_slots_per_rev
        dist_l = d_l * cm_per_tick
        dist_r = d_r * cm_per_tick

        alpha = self.cfg.odometry.enc_vel_ema_alpha
        self.vel_left_cms = (1.0 - alpha) * self.vel_left_cms + alpha * (dist_l / dt_s)
        self.vel_right_cms = (1.0 - alpha) * self.vel_right_cms + alpha * (dist_r / dt_s)
        self.vehicle_speed_cms = 0.5 * (self.vel_left_cms + self.vel_right_cms)

        avg_d = 0.5 * (dist_l + dist_r)
        self.total_distance_cm += avg_d
        self.traveled_abs_cm += abs(avg_d)

    def compute_sync_trim(self, throttle_norm: float, steer_norm: float) -> float:
        if not self.active:
            return 0.0
        if abs(throttle_norm) < 0.15 or abs(steer_norm) > 0.05:
            return 0.0
        diff_cms = self.vel_right_cms - self.vel_left_cms
        trim = diff_cms * self.cfg.odometry.enc_sync_kp
        lim = self.cfg.odometry.enc_sync_max_pwm_trim
        return _clamp(trim, -lim, lim)
