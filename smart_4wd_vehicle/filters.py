"""Eldiven IMU Kalman filtresi, Tare kalibrasyonu ve Arac Ultrasonik Medyan+Kalman."""

from collections import deque
from dataclasses import dataclass
import math
from typing import Tuple

from .config import CONFIG


def compute_accel_angles(ax_g: float, ay_g: float, az_g: float) -> Tuple[float, float]:
    rad_to_deg = 180.0 / math.pi
    pitch_denom = max(1e-4, math.hypot(ay_g, az_g))
    roll_denom = max(1e-4, math.hypot(ax_g, az_g))
    pitch_deg = math.atan2(-ax_g, pitch_denom) * rad_to_deg
    roll_deg = math.atan2(ay_g, roll_denom) * rad_to_deg
    return pitch_deg, roll_deg


class KalmanIMU:
    """2-durumlu [angle_deg, bias_dps] Kalman filtresi."""

    def __init__(
        self,
        q_angle: float = CONFIG.filters.kf_imu_q_angle,
        q_bias: float = CONFIG.filters.kf_imu_q_bias,
        r_measure: float = CONFIG.filters.kf_imu_r_measure,
    ) -> None:
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r_measure = r_measure
        self.angle_deg = 0.0
        self.bias_dps = 0.0
        self.rate_dps = 0.0
        self.p00 = 1.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 0.5
        self.initialized = False

    def reset(self, initial_angle_deg: float = 0.0) -> None:
        self.angle_deg = initial_angle_deg
        self.bias_dps = 0.0
        self.rate_dps = 0.0
        self.p00 = 1.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 0.5
        self.initialized = True

    def update(self, accel_angle_deg: float, gyro_rate_dps: float, dt_s: float) -> float:
        if not self.initialized:
            self.reset(accel_angle_deg)
            return self.angle_deg
        if dt_s <= 0.0:
            dt_s = 0.01

        rate = gyro_rate_dps - self.bias_dps
        self.rate_dps = rate
        self.angle_deg += dt_s * rate

        self.p00 += dt_s * (dt_s * self.p11 - self.p01 - self.p10 + self.q_angle)
        self.p01 -= dt_s * self.p11
        self.p10 -= dt_s * self.p11
        self.p11 += self.q_bias * dt_s

        s_val = max(1e-6, self.p00 + self.r_measure)
        k0 = self.p00 / s_val
        k1 = self.p10 / s_val

        y_innov = accel_angle_deg - self.angle_deg
        self.angle_deg += k0 * y_innov
        self.bias_dps += k1 * y_innov

        p00_t = self.p00
        p01_t = self.p01
        self.p00 -= k0 * p00_t
        self.p01 -= k0 * p01_t
        self.p10 -= k1 * p00_t
        self.p11 -= k1 * p01_t
        return self.angle_deg


class GloveCalibration:
    """Acilista ~1 saniye gyro bias ve rahat el durusu (Tare) kalibrasyonu."""

    def __init__(self) -> None:
        self.sum_gx = 0.0
        self.sum_gy = 0.0
        self.sum_pitch = 0.0
        self.sum_roll = 0.0
        self.sample_count = 0
        self.gyro_bias_x_dps = 0.0
        self.gyro_bias_y_dps = 0.0
        self.tare_pitch_deg = 0.0
        self.tare_roll_deg = 0.0
        self.completed = False

    def add_sample(
        self, ax_g: float, ay_g: float, az_g: float, gx_dps: float, gy_dps: float
    ) -> None:
        if self.completed:
            return
        pitch, roll = compute_accel_angles(ax_g, ay_g, az_g)
        self.sum_gx += gx_dps
        self.sum_gy += gy_dps
        self.sum_pitch += pitch
        self.sum_roll += roll
        self.sample_count += 1

    def finalize(self) -> bool:
        if self.sample_count == 0:
            return False
        inv_n = 1.0 / self.sample_count
        self.gyro_bias_x_dps = self.sum_gx * inv_n
        self.gyro_bias_y_dps = self.sum_gy * inv_n
        self.tare_pitch_deg = self.sum_pitch * inv_n
        self.tare_roll_deg = self.sum_roll * inv_n
        self.completed = True
        return True


class Median5Filter:
    """HC-SR04 ani 0 cm veya spike hatalarini bastiran 5 orneklemli medyan suzgeci."""

    def __init__(
        self,
        initial_cm: float = 100.0,
        min_valid_cm: float = CONFIG.filters.us_min_valid_cm,
        max_valid_cm: float = CONFIG.filters.us_max_valid_cm,
    ) -> None:
        self.buffer: deque[float] = deque(maxlen=CONFIG.filters.median_window_size)
        self.last_valid_cm = initial_cm
        self.min_valid_cm = min_valid_cm
        self.max_valid_cm = max_valid_cm

    def push(self, raw_cm: float) -> Tuple[float, bool]:
        if raw_cm < self.min_valid_cm or raw_cm > self.max_valid_cm:
            return self.last_valid_cm, False
        self.buffer.append(raw_cm)
        ordered = sorted(self.buffer)
        self.last_valid_cm = ordered[len(ordered) // 2]
        return self.last_valid_cm, True


class UltrasonicKalman:
    """2-durumlu [d_cm, d_dot_cms] 1D mesafe ve yaklasma hizi Kalman filtresi."""

    def __init__(
        self,
        q_pos: float = CONFIG.filters.kf_dist_q_pos,
        q_vel: float = CONFIG.filters.kf_dist_q_vel,
        r_meas: float = CONFIG.filters.kf_dist_r_meas,
        initial_d_cm: float = 100.0,
    ) -> None:
        self.q_pos = q_pos
        self.q_vel = q_vel
        self.r_meas = r_meas
        self.d_cm = initial_d_cm
        self.d_dot_cms = 0.0
        self.p00 = 4.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 10.0
        self.initialized = True

    def reset(self, initial_d_cm: float = 100.0) -> None:
        self.d_cm = initial_d_cm
        self.d_dot_cms = 0.0
        self.p00 = 4.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 10.0
        self.initialized = True

    def update(self, z_cm: float, dt_s: float) -> Tuple[float, float]:
        if dt_s <= 0.0:
            dt_s = 0.04
        d_pred = max(0.0, self.d_cm + self.d_dot_cms * dt_s)
        v_pred = self.d_dot_cms

        p00 = self.p00 + dt_s * (self.p10 + self.p01 + dt_s * self.p11) + self.q_pos * dt_s
        p01 = self.p01 + dt_s * self.p11
        p10 = self.p10 + dt_s * self.p11
        p11 = self.p11 + self.q_vel * dt_s

        s_val = max(1e-6, p00 + self.r_meas)
        k0 = p00 / s_val
        k1 = p10 / s_val

        innov = z_cm - d_pred
        self.d_cm = max(0.0, d_pred + k0 * innov)
        self.d_dot_cms = v_pred + k1 * innov

        self.p00 = (1.0 - k0) * p00
        self.p01 = (1.0 - k0) * p01
        self.p10 = p10 - k1 * p00
        self.p11 = p11 - k1 * p01

        approach_cms = -self.d_dot_cms if self.d_dot_cms < 0.0 else 0.0
        return self.d_cm, approach_cms


@dataclass
class UltrasonicState:
    raw_cm: float
    median_cm: float
    filtered_cm: float
    approach_speed_cms: float
    measurement_valid: bool


class UltrasonicPipeline:
    def __init__(self, initial_cm: float = 100.0) -> None:
        self.median = Median5Filter(initial_cm=initial_cm)
        self.kalman = UltrasonicKalman(initial_d_cm=initial_cm)

    def step(self, raw_cm: float, dt_s: float) -> UltrasonicState:
        med_cm, valid = self.median.push(raw_cm)
        if valid:
            filt_cm, approach_cms = self.kalman.update(med_cm, dt_s)
        else:
            filt_cm = self.kalman.d_cm
            approach_cms = -self.kalman.d_dot_cms if self.kalman.d_dot_cms < 0.0 else 0.0
        return UltrasonicState(
            raw_cm=raw_cm,
            median_cm=med_cm,
            filtered_cm=filt_cm,
            approach_speed_cms=approach_cms,
            measurement_valid=valid,
        )
