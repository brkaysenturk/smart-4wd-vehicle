"""300 DPI Sinyal Isleme, Cift Yonlu ADAS, LM393 Senkronizasyon ve Durum Makinesi Grafikleri."""

import math
from pathlib import Path
import random
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from smart_4wd_vehicle import (
    CONFIG,
    DriveMode,
    GloveButtonManager,
    KalmanIMU,
    RfControlPacket,
    UltrasonicPipeline,
    VehicleFSM,
    WheelOdometry,
    apply_deadzone_and_expo,
    compute_adas_throttle_scale,
    map_norm_to_pwm,
)

FIG_DIR = Path(__file__).resolve().parent / "figures"


def _save_fig(fig: plt.Figure, filename: str) -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    out_path = FIG_DIR / filename
    fig.savefig(out_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def plot_fig1_imu_kalman_and_expo() -> None:
    rng = random.Random(101)
    kf = KalmanIMU()
    t_list = []
    true_angles = []
    acc_noisy = []
    kf_est = []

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

    angles_x = [i * 0.5 for i in range(-90, 91)]
    pwm_linear = []
    pwm_expo = []
    for a in angles_x:
        norm_expo = apply_deadzone_and_expo(a, 12.0, 45.0, CONFIG.control.expo_factor)
        norm_lin = apply_deadzone_and_expo(a, 12.0, 45.0, 0.0)
        pwm_expo.append(map_norm_to_pwm(norm_expo))
        pwm_linear.append(map_norm_to_pwm(norm_lin))

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6))
    axes[0].plot(t_list, acc_noisy, color="#b0bec5", linewidth=0.9, label="Ham Ivmeolcer Acisi")
    axes[0].plot(t_list, true_angles, color="#1b5e20", linewidth=1.6, linestyle="--", label="Gercek Aci")
    axes[0].plot(t_list, kf_est, color="#0d47a1", linewidth=1.8, label="Kalman Filtresi Ciktisi")
    axes[0].set_title("Eldiven MPU-6050 Kalman Filtresi (100 Hz)")
    axes[0].set_xlabel("Zaman (saniye)")
    axes[0].set_ylabel("Pitch Acisi (derece)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].plot(angles_x, pwm_linear, color="#78909c", linestyle="--", label="Dogrusal Harita (Expo=0)")
    axes[1].plot(angles_x, pwm_expo, color="#d84315", linewidth=2.0, label="Expo=0.45 + MIN/MAX PWM")
    axes[1].axvspan(-12, 12, color="#eceff1", alpha=0.8, label="Olu Bolge (+/-12 derece)")
    axes[1].set_title("Deadzone, Expo ve MIN/MAX PWM Haritalamasi")
    axes[1].set_xlabel("Eldiven Egim Acisi (derece)")
    axes[1].set_ylabel("Hedef Motor PWM (0..999)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper left", fontsize=8)

    _save_fig(fig, "fig1_imu_kalman_and_expo_mapping.png")


def plot_fig2_ultrasonic_median_kalman() -> None:
    rng = random.Random(202)
    pipe = UltrasonicPipeline(initial_cm=110.0)
    t_list = []
    raw_list = []
    med_list = []
    kf_list = []
    vel_list = []

    d_true = 110.0
    for step in range(70):
        t = step * 0.06
        true_v = 32.0 if 10 <= step < 50 else 0.0
        d_true = max(16.0, d_true - true_v * 0.06)
        raw = d_true + rng.gauss(0.0, 1.4)
        if step in (12, 33, 46):
            raw = 0.0
        elif step in (21, 40):
            raw = 310.0

        st = pipe.step(raw, 0.06)
        t_list.append(t)
        raw_list.append(min(160.0, raw))
        med_list.append(st.median_cm)
        kf_list.append(st.filtered_cm)
        vel_list.append(st.approach_speed_cms)

    fig, axes = plt.subplots(2, 1, figsize=(10, 6.2), sharex=True)
    axes[0].scatter(t_list, raw_list, color="#ef5350", s=16, alpha=0.75, label="Ham HC-SR04 (Spike dahil)")
    axes[0].plot(t_list, med_list, color="#fb8c00", linewidth=1.4, label="5-Orneklemli Medyan")
    axes[0].plot(t_list, kf_list, color="#1565c0", linewidth=2.0, label="1D Kalman Mesafe Kestirimi")
    axes[0].set_title("Cift HC-SR04 Medyan + 1D Kalman Mesafe ve Yaklasma Hizi Kestirimi")
    axes[0].set_ylabel("Mesafe (cm)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].plot(t_list, vel_list, color="#2e7d32", linewidth=1.8, label="Kestirilen Yaklasma Hizi (cm/s)")
    axes[1].set_xlabel("Zaman (saniye)")
    axes[1].set_ylabel("Yaklasma Hizi (cm/s)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right", fontsize=8)

    _save_fig(fig, "fig2_ultrasonic_median_kalman_filter.png")


def plot_fig3_pd_adas_braking() -> None:
    dists = [float(d) for d in range(80, 10, -1)]
    scales_slow = []
    scales_fast = []
    for d in dists:
        s0, _, _ = compute_adas_throttle_scale(d, 5.0)
        s1, _, _ = compute_adas_throttle_scale(d, 55.0)
        scales_slow.append(s0 * 100.0)
        scales_fast.append(s1 * 100.0)

    fig, ax = plt.subplots(figsize=(9.5, 4.6))
    ax.plot(dists, scales_slow, color="#1976d2", linewidth=2.0, label="Yavas Yaklasma (5 cm/s)")
    ax.plot(dists, scales_fast, color="#d32f2f", linewidth=2.2, label="Hizli Yaklasma (55 cm/s)")
    ax.axvline(CONFIG.control.adas_engage_dist_cm, color="#fb8c00", linestyle="--", label="ADAS Mudahale Esigi (55 cm)")
    ax.axvline(CONFIG.control.adas_critical_dist_cm, color="#424242", linestyle=":", linewidth=1.8, label="Kritik Blokaj Limiti (18 cm)")
    ax.invert_xaxis()
    ax.set_title("Cift Yonlu (On/Arka) Kapali Cevrim PD ADAS Frenleme Tepkisi")
    ax.set_xlabel("Engel Mesafesi (cm) [Yaklasma Yonu ->]")
    ax.set_ylabel("Izin Verilen Gaz Orani (%)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower left", fontsize=8)

    _save_fig(fig, "fig3_closed_loop_pd_adas_braking.png")


def plot_fig4_modes_and_failsafe() -> None:
    fsm = VehicleFSM(start_ms=0)
    mgr = GloveButtonManager()
    odom = WheelOdometry()
    t_s = []
    pwm_l = []
    pwm_r = []
    brake_led = []
    rev_led = []

    for ms in range(0, 4800, 20):
        if ms == 1500:
            mgr.current_mode = DriveMode.MODE_1_CRUISE
            mgr.cruise_speed_pct = 0
        elif ms == 1900:
            mgr.cruise_speed_pct = 50
        elif ms == 2600:
            mgr.current_mode = DriveMode.MODE_2_JOYSTICK

        if 1900 <= ms < 2600:
            odom.on_pulse_isr(False, 1, ms * 1000)
            odom.on_pulse_isr(True, 1, ms * 1000)
            if (ms // 20) % 2 == 0:
                odom.on_pulse_isr(True, 1, ms * 1000 + 5000)
            odom.update(0.02)

        if 1500 <= ms <= 3400:
            pitch = -32.0 if ms >= 2600 else 0.0
            pkt = RfControlPacket(ms // 20, mgr.current_mode, mgr.cruise_speed_pct, pitch, 0.0)
            fsm.on_rf_packet(pkt, ms)

        out = fsm.update(ms, 0.02, 85.0, 0.0, 40.0, 5.0, odom)
        t_s.append(ms * 0.001)
        pwm_l.append(out.pwm_left)
        pwm_r.append(out.pwm_right)
        brake_led.append(1 if out.brake_led_on else 0)
        rev_led.append(1 if out.reverse_led_on else 0)

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 5.8), sharex=True)
    axes[0].plot(t_s, pwm_l, color="#0d47a1", linewidth=1.8, label="Sol Motor PWM (LM393 Sync)")
    axes[0].plot(t_s, pwm_r, color="#00897b", linewidth=1.4, linestyle="--", label="Sag Motor PWM")
    axes[0].axvspan(0.0, 1.32, color="#fff9c4", alpha=0.6, label="Sirali Cift Servo Self-Test")
    axes[0].axvspan(3.4, 3.9, color="#eceff1", alpha=0.8, label="500 ms Watchdog Penceresi")
    axes[0].axvspan(3.9, 4.8, color="#ffcdd2", alpha=0.6, label="Failsafe (SINYAL YOK)")
    axes[0].set_title("Cift Servo Self-Test, LM393 Senkron Surus, Arka ADAS Geri Vites ve 500 ms Failsafe")
    axes[0].set_ylabel("Motor PWM")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].step(t_s, brake_led, where="post", color="#c62828", linewidth=1.6, label="Arka Fren LED (2x Kirmizi)")
    axes[1].step(t_s, rev_led, where="post", color="#2e7d32", linewidth=1.6, linestyle="--", label="Arka Geri Vites LED (1x Beyaz)")
    axes[1].set_xlabel("Zaman (saniye)")
    axes[1].set_ylabel("LED Durumu (0/1)")
    axes[1].set_ylim(-0.1, 1.3)
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right", fontsize=8)

    _save_fig(fig, "fig4_autonomous_modes_and_failsafe.png")


def main() -> None:
    plot_fig1_imu_kalman_and_expo()
    plot_fig2_ultrasonic_median_kalman()
    plot_fig3_pd_adas_braking()
    plot_fig4_modes_and_failsafe()
    print(f"Grafikler uretildi: {FIG_DIR}")


if __name__ == "__main__":
    main()
