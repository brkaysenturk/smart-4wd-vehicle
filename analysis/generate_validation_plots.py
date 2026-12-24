"""Publication-grade 300 DPI validation plots for Smart Autonomous 4WD Vehicle."""

from __future__ import annotations

import math
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from analysis.thesis_style import PALETTE, apply_thesis_style, safe_savefig, style_axes  # noqa: E402
from smart_4wd_vehicle import (  # noqa: E402
    CONFIG,
    DriveMode,
    GloveButtonManager,
    KalmanIMU,
    EspNowControlPacket,
    UltrasonicPipeline,
    VehicleFSM,
    WheelOdometry,
    apply_deadzone_and_expo,
    compute_adas_throttle_scale,
    map_norm_to_pwm,
)

FIG_DIR = Path(__file__).resolve().parent / "figures"


def plot_fig1_imu_kalman_and_expo() -> None:
    rng = random.Random(101)
    kf = KalmanIMU()
    t_list: list[float] = []
    true_angles: list[float] = []
    acc_noisy: list[float] = []
    kf_est: list[float] = []

    for step in range(400):
        t = step * 0.01
        true_deg = 28.0 * math.sin(2.0 * math.pi * 0.35 * t)
        true_rate = 28.0 * 2.0 * math.pi * 0.35 * math.cos(2.0 * math.pi * 0.35 * t)
        noisy_acc = true_deg + rng.gauss(0.0, 3.2)
        noisy_gyro = true_rate + 1.8 + rng.gauss(0.0, 0.4)
        est = kf.update(noisy_acc, noisy_gyro, 0.01)

        t_list.append(t)
        true_angles.append(true_deg)
        acc_noisy.append(noisy_acc)
        kf_est.append(est)

    raw_rms = float(np.sqrt(np.mean((np.array(acc_noisy) - np.array(true_angles)) ** 2)))
    kf_rms = float(np.sqrt(np.mean((np.array(kf_est) - np.array(true_angles)) ** 2)))

    angles_x = [i * 0.5 for i in range(-90, 91)]
    pwm_linear: list[float] = []
    pwm_expo: list[float] = []
    for a in angles_x:
        norm_expo = apply_deadzone_and_expo(
            a,
            CONFIG.control.deadzone_pitch_deg,
            CONFIG.control.max_tilt_deg,
            CONFIG.control.expo_factor,
        )
        norm_lin = apply_deadzone_and_expo(
            a,
            CONFIG.control.deadzone_pitch_deg,
            CONFIG.control.max_tilt_deg,
            0.0,
        )
        pwm_expo.append(map_norm_to_pwm(norm_expo))
        pwm_linear.append(map_norm_to_pwm(norm_lin))

    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.8))
    fig.suptitle(
        "Glove IMU 2-State Kalman Filtering and Cubic Expo PWM Shaping (100 Hz)",
        y=0.99,
    )

    axes[0].plot(
        t_list,
        acc_noisy,
        color=PALETTE["light_gray"],
        linewidth=0.95,
        alpha=0.85,
        label=f"Raw Accelerometer (RMS = {raw_rms:.2f} deg)",
    )
    axes[0].plot(
        t_list,
        true_angles,
        color=PALETTE["emerald"],
        linewidth=1.6,
        linestyle="--",
        label="Ground-Truth Hand Pitch",
    )
    axes[0].plot(
        t_list,
        kf_est,
        color=PALETTE["navy"],
        linewidth=2.0,
        label=f"2-State Kalman Output (RMS = {kf_rms:.2f} deg)",
    )
    axes[0].set_title("(a) MPU-6050 Pitch Estimation under +1.8 deg/s Gyro Bias")
    axes[0].set_xlabel("Time (s)")
    axes[0].set_ylabel("Pitch Angle (deg)")
    axes[0].legend(loc="upper right")

    dz = CONFIG.control.deadzone_pitch_deg
    axes[1].axvspan(-dz, dz, color="#E2E8F0", alpha=0.65, label=f"Deadzone (+/- {dz:.0f} deg)")
    axes[1].axhline(
        CONFIG.control.max_pwm,
        color=PALETTE["crimson"],
        linestyle=":",
        linewidth=1.2,
        label=f"MAX_PWM = {CONFIG.control.max_pwm}",
    )
    axes[1].axhline(-CONFIG.control.max_pwm, color=PALETTE["crimson"], linestyle=":", linewidth=1.2)
    axes[1].plot(
        angles_x,
        pwm_linear,
        color=PALETTE["slate"],
        linestyle="--",
        linewidth=1.5,
        label="Linear Map (Expo = 0.00)",
    )
    axes[1].plot(
        angles_x,
        pwm_expo,
        color=PALETTE["amber"],
        linewidth=2.2,
        label=(
            f"Soft-Knee + Expo ({CONFIG.control.expo_factor:.2f}) + "
            f"[{CONFIG.control.min_pwm}..{CONFIG.control.max_pwm}] PWM (3S LiPo)"
        ),
    )
    axes[1].set_title("(b) Deadzone, Soft-Knee Expo & 3S LiPo PWM Mapping")
    axes[1].set_xlabel("Glove Tilt Angle (deg)")
    axes[1].set_ylabel("Commanded Motor PWM (-999..+999)")
    axes[1].set_xlim(-50, 50)
    axes[1].set_ylim(-640, 640)
    axes[1].legend(loc="upper left")

    style_axes(list(axes))
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    safe_savefig(fig, FIG_DIR / "fig1_imu_kalman_and_expo_mapping.png")


def plot_fig2_ultrasonic_median_kalman() -> None:
    rng = random.Random(202)
    pipe = UltrasonicPipeline(initial_cm=110.0)
    t_list: list[float] = []
    true_list: list[float] = []
    raw_list: list[float] = []
    med_list: list[float] = []
    kf_list: list[float] = []
    vel_list: list[float] = []
    true_vel_list: list[float] = []

    d_true = 110.0
    dt = CONFIG.timing.ultrasonic_period_ms * 0.001
    for step in range(70):
        t = step * dt
        true_v = 32.0 if 10 <= step < 50 else 0.0
        d_true = max(16.0, d_true - true_v * dt)
        raw = d_true + rng.gauss(0.0, 1.4)
        if step in (12, 33, 46):
            raw = 0.0
        elif step in (21, 40):
            raw = 310.0

        st = pipe.step(raw, dt)
        t_list.append(t)
        true_list.append(d_true)
        raw_list.append(min(155.0, raw))
        med_list.append(st.median_cm)
        kf_list.append(st.filtered_cm)
        vel_list.append(st.approach_speed_cms)
        true_vel_list.append(true_v if d_true > 16.0 else 0.0)

    fig, axes = plt.subplots(2, 1, figsize=(10.8, 6.4), sharex=True)
    fig.suptitle(
        "Dual HC-SR04 Spike Rejection: 5-Sample Median + 1D [d, d_dot] Kalman Filter",
        y=0.99,
    )

    axes[0].scatter(
        t_list,
        raw_list,
        color=PALETTE["crimson"],
        s=20,
        alpha=0.72,
        zorder=3,
        label="Raw HC-SR04 (0 cm timeouts & 310 cm spikes clipped at 155 cm)",
    )
    axes[0].plot(
        t_list,
        true_list,
        color=PALETTE["emerald"],
        linewidth=1.5,
        linestyle="--",
        label="True Obstacle Distance",
    )
    axes[0].plot(
        t_list,
        med_list,
        color=PALETTE["amber"],
        linewidth=1.5,
        label="5-Sample Median Output",
    )
    axes[0].plot(
        t_list,
        kf_list,
        color=PALETTE["navy"],
        linewidth=2.1,
        label="1D Kalman Filtered Distance",
    )
    axes[0].axhline(
        CONFIG.control.adas_critical_dist_cm,
        color=PALETTE["charcoal"],
        linestyle=":",
        linewidth=1.2,
        label=f"Critical Block Threshold ({CONFIG.control.adas_critical_dist_cm:.0f} cm)",
    )
    axes[0].set_title("(a) Clearance Estimation under Acoustic Glitches (30 ms Ping-Pong)")
    axes[0].set_ylabel("Obstacle Distance (cm)")
    axes[0].legend(loc="upper right")

    axes[1].plot(
        t_list,
        true_vel_list,
        color=PALETTE["slate"],
        linestyle="--",
        linewidth=1.4,
        label="True Closing Speed (32 cm/s)",
    )
    axes[1].plot(
        t_list,
        vel_list,
        color=PALETTE["teal"],
        linewidth=2.0,
        label="Kalman Estimated Approach Speed (-d_dot)",
    )
    axes[1].fill_between(t_list, 0.0, vel_list, color=PALETTE["teal"], alpha=0.10)
    axes[1].set_title("(b) Closing-Speed Estimate Feeding Closed-Loop PD ADAS Derivative Term")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Approach Speed (cm/s)")
    axes[1].legend(loc="upper right")

    style_axes(list(axes))
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.95))
    safe_savefig(fig, FIG_DIR / "fig2_ultrasonic_median_kalman_filter.png")


def plot_fig3_pd_adas_braking() -> None:
    dists = [float(d) for d in range(80, 10, -1)]
    scales_slow: list[float] = []
    scales_mid: list[float] = []
    scales_fast: list[float] = []
    for d in dists:
        s0, _, _ = compute_adas_throttle_scale(d, 5.0)
        s1, _, _ = compute_adas_throttle_scale(d, 30.0)
        s2, _, _ = compute_adas_throttle_scale(d, 55.0)
        scales_slow.append(s0 * 100.0)
        scales_mid.append(s1 * 100.0)
        scales_fast.append(s2 * 100.0)

    fig, ax = plt.subplots(figsize=(10.2, 4.9))
    fig.suptitle(
        "Bidirectional (Front & Rear) Closed-Loop PD ADAS Braking Characteristic",
        y=0.99,
    )

    ax.axvspan(
        CONFIG.control.adas_critical_dist_cm,
        10.0,
        color="#FEE2E2",
        alpha=0.55,
        label=f"Hard Directional Block (<= {CONFIG.control.adas_critical_dist_cm:.0f} cm)",
    )
    ax.axvspan(
        CONFIG.control.adas_engage_dist_cm,
        CONFIG.control.adas_critical_dist_cm,
        color="#FEF3C7",
        alpha=0.35,
        label=(
            f"Proportional-Derivative Braking Zone "
            f"({CONFIG.control.adas_critical_dist_cm:.0f}..{CONFIG.control.adas_engage_dist_cm:.0f} cm)"
        ),
    )
    ax.plot(
        dists,
        scales_slow,
        color=PALETTE["navy"],
        linewidth=2.0,
        label="Slow Approach (5 cm/s)",
    )
    ax.plot(
        dists,
        scales_mid,
        color=PALETTE["teal"],
        linewidth=2.0,
        linestyle="-.",
        label="Nominal Approach (30 cm/s)",
    )
    ax.plot(
        dists,
        scales_fast,
        color=PALETTE["crimson"],
        linewidth=2.2,
        label="Fast Approach (55 cm/s)",
    )
    ax.axvline(
        CONFIG.control.adas_engage_dist_cm,
        color=PALETTE["amber"],
        linestyle="--",
        linewidth=1.5,
    )
    ax.axvline(
        CONFIG.control.adas_critical_dist_cm,
        color=PALETTE["crimson"],
        linestyle=":",
        linewidth=1.7,
    )
    ax.invert_xaxis()
    ax.set_title(
        f"Lookahead PD ADAS Throttle Scaling (Kp = {CONFIG.control.adas_kp:.2f}, Kd = {CONFIG.control.adas_kd:.2f}, Hyst = {CONFIG.control.adas_hysteresis_cm:.0f} cm)"
    )
    ax.set_xlabel("Obstacle Distance (cm) [Approaching Obstacle ->]")
    ax.set_ylabel("Permitted Throttle Ratio (%)")
    ax.set_ylim(-4, 108)
    ax.legend(loc="lower left")

    style_axes(ax)
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    safe_savefig(fig, FIG_DIR / "fig3_closed_loop_pd_adas_braking.png")


def plot_fig4_modes_and_failsafe() -> None:
    fsm = VehicleFSM(start_ms=0)
    mgr = GloveButtonManager()
    odom = WheelOdometry()
    t_s: list[float] = []
    pwm_l: list[float] = []
    pwm_r: list[float] = []
    brake_led: list[int] = []
    rev_led: list[int] = []

    for ms in range(0, 12000, 20):
        if ms == 8600:
            mgr.current_mode = DriveMode.MODE_1_CRUISE
            mgr.cruise_speed_pct = 0
        elif ms == 9000:
            mgr.cruise_speed_pct = 50
        elif ms == 9800:
            mgr.current_mode = DriveMode.MODE_2_JOYSTICK

        if 9000 <= ms < 9800:
            odom.on_pulse_isr(False, 1, ms * 1000)
            odom.on_pulse_isr(True, 1, ms * 1000)
            if (ms // 20) % 2 == 0:
                odom.on_pulse_isr(True, 1, ms * 1000 + 5000)
            odom.update(0.02)

        if 8600 <= ms <= 10600:
            pitch = -32.0 if ms >= 9800 else 0.0
            pkt = EspNowControlPacket(ms // 20, mgr.current_mode, mgr.cruise_speed_pct, pitch, 0.0)
            fsm.on_espnow_packet(pkt, ms)

        out = fsm.update(ms, 0.02, 85.0, 0.0, 40.0, 5.0, odom)
        t_s.append(ms * 0.001)
        pwm_l.append(out.pwm_left)
        pwm_r.append(out.pwm_right)
        brake_led.append(1 if out.brake_led_on else 0)
        rev_led.append(1 if out.reverse_led_on else 0)

    fig, axes = plt.subplots(2, 1, figsize=(11.0, 6.2), sharex=True)
    fig.suptitle(
        "End-to-End FSM Lifecycle: Smooth Dual-Servo Self-Test, LM393 Sync, Reverse ADAS & 500 ms Failsafe",
        y=0.99,
    )

    axes[0].axvspan(
        0.0,
        8.4,
        color="#FEF3C7",
        alpha=0.55,
        label="Smooth Dual-Servo Self-Test (10..170 deg, 80 deg/s)",
    )
    axes[0].axvspan(10.6, 11.1, color="#E2E8F0", alpha=0.70, label="500 ms Watchdog Grace Window")
    axes[0].axvspan(11.1, 12.0, color="#FEE2E2", alpha=0.65, label="Failsafe Latch (SINYAL YOK)")
    axes[0].plot(t_s, pwm_l, color=PALETTE["navy"], linewidth=2.0, label="Left Motor PWM (LM393 Trim)")
    axes[0].plot(
        t_s,
        pwm_r,
        color=PALETTE["teal"],
        linewidth=1.6,
        linestyle="--",
        label="Right Motor PWM",
    )
    axes[0].axhline(0.0, color=PALETTE["charcoal"], linewidth=0.8, alpha=0.6)
    axes[0].set_title("(a) Motor PWM Output Across Boot, Mode 1 Cruise (50%), Mode 2 Reverse & ESP-NOW Loss")
    axes[0].set_ylabel("Motor PWM (-999..+999)")
    axes[0].legend(loc="lower left", ncol=2, fontsize=8.4)

    axes[1].step(
        t_s,
        brake_led,
        where="post",
        color=PALETTE["crimson"],
        linewidth=1.9,
        label="Brake Hold Flag",
    )
    axes[1].step(
        t_s,
        rev_led,
        where="post",
        color=PALETTE["emerald"],
        linewidth=1.9,
        linestyle="--",
        label="Reverse State Flag",
    )
    axes[1].set_title("(b) FSM Safety Telemetry Flags (Brake Hold & Reverse State)")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Flag State (0 / 1)")
    axes[1].set_yticks([0, 1])
    axes[1].set_ylim(-0.15, 1.32)
    axes[1].legend(loc="upper left")

    style_axes(list(axes))
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.95))
    safe_savefig(fig, FIG_DIR / "fig4_autonomous_modes_and_failsafe.png")


def main() -> None:
    apply_thesis_style()
    plot_fig1_imu_kalman_and_expo()
    plot_fig2_ultrasonic_median_kalman()
    plot_fig3_pd_adas_braking()
    plot_fig4_modes_and_failsafe()
    print(f"[OK] Publication validation figures generated in {FIG_DIR}")


if __name__ == "__main__":
    main()
