#!/usr/bin/env python3
"""
Automatically regenerates the thesis-grade English vector SVG diagrams for the
Glove-Controlled Smart Autonomous 4WD Vehicle from live `CONFIG` parameters,
matching the publication style of `turret-multimission` and `self-balancing-robot`.

Outputs:
  docs/assets/smart_4wd_vehicle_architecture.svg
  docs/assets/smart_4wd_vehicle_flowchart.svg
  docs/assets/smart_4wd_vehicle_power.svg
"""

from __future__ import annotations

from html import escape
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from smart_4wd_vehicle import CONFIG  # noqa: E402

ASSETS = ROOT / "docs" / "assets"
FONT = "Arial, Helvetica, Segoe UI, sans-serif"

INK = "#0F172A"
MUTED = "#334155"
NOTE = "#64748B"
BG = "#FFFFFF"

LIGHT_BAND_FILLS = {
    "#7c3aed": "#F5F3FF",  # Soft violet (Sensing / UI)
    "#2563eb": "#EFF6FF",  # Soft blue (Glove / Processing)
    "#0ea5e9": "#F0F9FF",  # Soft sky (Wait / ESP-NOW)
    "#0e7490": "#ECFEFF",  # Soft cyan (ESP32 Embedded)
    "#0f766e": "#F0FDFA",  # Soft teal (Vehicle / Verification)
    "#15803d": "#F0FDF4",  # Soft emerald (Active / Healthy)
    "#b45309": "#FFFBEB",  # Soft amber (Control / Self-Test)
    "#ea580c": "#FFF7ED",  # Soft orange (Power / ESP-NOW TX-RX)
    "#dc2626": "#FEF2F2",  # Soft crimson (Failsafe / Battery)
    "#64748b": "#F8FAFC",  # Soft slate (GND / Bus)
}

DEEP_ACCENTS = {
    "#7c3aed": "#5B21B6",
    "#2563eb": "#1B4F72",
    "#0ea5e9": "#0369A1",
    "#0e7490": "#0E7490",
    "#0f766e": "#0F766E",
    "#15803d": "#15803D",
    "#b45309": "#B45309",
    "#ea580c": "#C2410C",
    "#dc2626": "#B91C1C",
    "#64748b": "#475569",
}

BORDER_ACCENTS = {
    "#7c3aed": "#A78BFA",
    "#2563eb": "#93C5FD",
    "#0ea5e9": "#7DD3FC",
    "#0e7490": "#67E8F9",
    "#0f766e": "#5EEAD4",
    "#15803d": "#86EFAC",
    "#b45309": "#FCD34D",
    "#ea580c": "#FDBA74",
    "#dc2626": "#FCA5A5",
    "#64748b": "#CBD5E1",
}


class SVG:
    """Clean white-background IEEE/thesis vector SVG builder."""

    def __init__(self, width: int, height: int, background: str = BG):
        self.width = width
        self.height = height
        self.background = background
        self.parts: list[str] = []
        self.markers: dict[str, str] = {}

    def add(self, value: str) -> None:
        self.parts.append(value)

    def rect(self, x, y, w, h, fill, stroke="none", rx=10, sw=1.2, dash=None, opacity=1.0):
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" ry="{rx}" '
            f'fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{dash_attr} opacity="{opacity}"/>'
        )

    def text(self, x, y, value, size=12, color=INK, weight="normal", anchor="start", opacity=1.0):
        self.add(
            f'<text x="{x}" y="{y}" font-family="{FONT}" font-size="{size}" '
            f'fill="{color}" font-weight="{weight}" text-anchor="{anchor}" opacity="{opacity}">'
            f"{escape(str(value))}</text>"
        )

    def lines(self, x, y, values, size=12, color=INK, leading=17, weight="normal", anchor="start"):
        tspans = []
        for index, value in enumerate(values):
            dy = 0 if index == 0 else leading
            tspans.append(f'<tspan x="{x}" dy="{dy}">{escape(str(value))}</tspan>')
        self.add(
            f'<text x="{x}" y="{y}" font-family="{FONT}" font-size="{size}" fill="{color}" '
            f'font-weight="{weight}" text-anchor="{anchor}">{"".join(tspans)}</text>'
        )

    def marker(self, color: str) -> str:
        key = color.replace("#", "")
        if key not in self.markers:
            self.markers[key] = color
        return f"arrow-{key}"

    def arrow(self, points, color, width=1.8, label=None, label_at=None, dash=None, curve=False, both=False):
        draw_color = DEEP_ACCENTS.get(color, color)
        marker = self.marker(draw_color)
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        start_attr = f' marker-start="url(#{marker})"' if both else ""
        if curve and len(points) == 3:
            (x1, y1), (cx, cy), (x2, y2) = points
            path = f"M {x1} {y1} Q {cx} {cy} {x2} {y2}"
        else:
            path = "M " + " L ".join(f"{x} {y}" for x, y in points)
        self.add(
            f'<path d="{path}" fill="none" stroke="{draw_color}" stroke-width="{width}" '
            f'stroke-linecap="round" stroke-linejoin="round"{dash_attr}{start_attr} '
            f'marker-end="url(#{marker})"/>'
        )
        if label and label_at:
            self.badge(label_at[0], label_at[1], label, color)

    def badge(self, x, y, label, color):
        width = max(56, len(label) * 6.4 + 18)
        border_color = DEEP_ACCENTS.get(color, color)
        self.rect(x - width / 2, y - 10, width, 20, "#FFFFFF", border_color, rx=5, sw=1.1)
        self.text(x, y + 3.6, label, size=9.5, color=border_color, weight="bold", anchor="middle")

    def card(self, x, y, w, h, title, subtitle, bullets, accent, fill=None, tag=None):
        card_fill = fill if fill is not None else "#FFFFFF"
        border_color = BORDER_ACCENTS.get(accent, "#CBD5E1")
        accent_bar = DEEP_ACCENTS.get(accent, accent)
        self.rect(x, y, w, h, card_fill, border_color, rx=10, sw=1.3)
        self.rect(x, y, 5, h, accent_bar, "none", rx=2.5, sw=0)
        self.text(x + 16, y + 25, title, size=13.2, color=INK, weight="bold")
        if subtitle:
            self.text(x + 16, y + 43, subtitle, size=10.2, color=accent_bar, weight="bold")
        start = y + 63 if subtitle else y + 47
        for index, bullet in enumerate(bullets):
            self.text(x + 16, start + index * 17, f"- {bullet}", size=10.5, color=MUTED)
        if tag:
            self.text(x + w - 14, y + h - 10, tag, size=9.0, color=NOTE, anchor="end")

    def band(self, x, y, w, h, title, color, fill=None):
        band_fill = fill if fill is not None else LIGHT_BAND_FILLS.get(color, "#F8FAFC")
        border_color = BORDER_ACCENTS.get(color, "#CBD5E1")
        title_color = DEEP_ACCENTS.get(color, color)
        self.rect(x, y, w, h, band_fill, border_color, rx=14, sw=1.2, dash="6 4")
        self.text(x + 18, y + 26, title, size=12.5, color=title_color, weight="bold")

    def save(self, path: Path) -> None:
        marker_defs = []
        for key, color in self.markers.items():
            marker_defs.append(
                f'<marker id="arrow-{key}" viewBox="0 0 10 10" refX="9" refY="5" '
                f'markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
                f'<path d="M 0 0 L 10 5 L 0 10 z" fill="{color}"/></marker>'
            )
        body = "\n".join(self.parts)
        output = (
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            f'<svg xmlns="http://www.w3.org/2000/svg" '
            f'style="background: {self.background}; background-color: {self.background}; color-scheme: light;" '
            f'width="{self.width}" height="{self.height}" '
            f'viewBox="0 0 {self.width} {self.height}" role="img">\n'
            "<defs>\n" + "\n".join(marker_defs) + "\n</defs>\n"
            f'<rect width="{self.width}" height="{self.height}" fill="{self.background}"/>\n'
            f"{body}\n</svg>\n"
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(output, encoding="utf-8")
        print(f"[OK] {path.relative_to(ROOT)}")


def build_system_architecture() -> None:
    C = CONFIG
    svg = SVG(1580, 960)

    svg.text(
        40,
        36,
        "Glove-Controlled Smart Autonomous 4WD Vehicle - Dual-Node System Architecture (v2.0)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        (
            f"Vehicle: ESP32-WROOM-32 | Glove: ESP32-C3 SuperMini | ESP-NOW Ch {C.modes.espnow_channel} "
            f"({C.modes.espnow_payload_size}-byte Packed, ~1-3 ms) | 2x HC-SR04 ({C.timing.ultrasonic_pingpong_ms} ms Ping-Pong) "
            f"+ 2x SG90 + 2x LM393 ({C.odometry.enc_slots_per_rev} slots/rev)"
        ),
        size=11.6,
        color=NOTE,
    )

    # Left Node: Glove Transmitter
    svg.band(28, 82, 650, 848, "1. WEARABLE GLOVE TRANSMITTER NODE (18650 + TP4056 -> C3 SuperMini 5V)", "#2563eb")

    svg.card(
        52,
        126,
        290,
        158,
        "MPU-6050 6-DoF IMU (GY-521)",
        "I2C: GPIO 6 (SDA) / GPIO 10 (SCL) @ 400 kHz",
        [
            f"100 Hz ({C.timing.imu_sample_period_ms} ms) 14-byte burst + I2C recover",
            f"Stillness-gated {C.timing.glove_calib_duration_ms} ms Tare + gyro bias",
            "Runtime re-tare via Up/Down 1 s hold",
            "+90 deg Z frame remap & atan2f() pitch/roll",
        ],
        "#7c3aed",
        tag="mpu6050_esp32.cpp",
    )

    svg.card(
        364,
        126,
        290,
        158,
        "3x Context-Aware Tactile Buttons",
        f"INPUT_PULLUP + {C.timing.btn_debounce_ms} ms Software Debounce",
        [
            "GPIO 3 (Mode): cycles Mode 1->2->3->4->1",
            "GPIO 1 (Up) / GPIO 4 (Down): M1 +/-10%",
            "M2: 40-100% cap | M3: Run/40-50-65%",
            "M4: Right/Left (B2) | Start/Reset (B3)",
        ],
        "#7c3aed",
        tag="glove_esp32.ino",
    )

    svg.card(
        52,
        344,
        602,
        214,
        "ESP32-C3 SuperMini (Glove Controller — RISC-V, Boost-Free)",
        "5 Safe GPIOs (Strapping 2, 8, 9 Free) | 5 Hz USB Telemetry | 11 dBm TX",
        [
            f"100 Hz Adaptive-R Kalman (Q={C.filters.kf_imu_q_angle}, R={C.filters.kf_imu_r_measure}, 25x R on |a|-1g > {C.filters.kf_imu_accel_gate_g}g)",
            "i2c_bus_recover() auto-retry + IMU fault guard (no TX on sensor error)",
            f"Packs {C.modes.espnow_payload_size}-byte EspNowControlPacket_t (0xA5, seq, mode, cruise%, 0.1 deg, CRC-8)",
            f"Transmits directly at {1000 // C.timing.espnow_tx_period_ms} Hz ({C.timing.espnow_tx_period_ms} ms period) on Ch {C.modes.espnow_channel}",
            "Core C99 unit-tested natively under gcc -std=c99 -Wdouble-promotion -Werror",
        ],
        "#0e7490",
        tag="esp32/glove_esp32/",
    )

    svg.card(
        96,
        626,
        514,
        166,
        "ESP-NOW 2.4 GHz Transmitter + Onboard PCB Antenna",
        f"Wi-Fi STA Ch {C.modes.espnow_channel} (2.412 GHz) | Broadcast Default / Optional MAC Lock",
        [
            "Built-in PCB trace antenna (no external antenna required)",
            "Zero pairing or reconnect delay; ~1-3 ms packet latency",
            f"Sends {C.modes.espnow_payload_size}-byte packed payload (0xA5 + CRC-8, < 250 B limit)",
        ],
        "#ea580c",
        tag="espnow_protocol.h",
    )

    svg.card(
        52,
        822,
        602,
        86,
        "Glove Timing & Safety Contract",
        "Deterministic Real-Time Telemetry",
        [
            f"Always powers up into Mode 1 at 0% cruise speed | Watchdog window on vehicle: {C.timing.failsafe_timeout_ms} ms",
        ],
        "#64748b",
    )

    # Arrows inside Glove
    svg.arrow([(197, 284), (197, 344)], "#7c3aed", label="I2C 100 Hz", label_at=(197, 314))
    svg.arrow([(509, 284), (509, 344)], "#7c3aed", label="GPIO Poll", label_at=(509, 314))
    svg.arrow([(353, 558), (353, 626)], "#ea580c", label="ESP-NOW 50 Hz TX", label_at=(353, 592))

    # Right Node: Smart 4WD Vehicle Receiver
    svg.band(
        764,
        82,
        788,
        848,
        f"2. SMART AUTONOMOUS 4WD VEHICLE RECEIVER NODE (3S LiPo {C.control.battery_nominal_v:.1f}V/{C.control.battery_max_v:.1f}V + 5V Buck)",
        "#0f766e",
    )

    svg.card(
        788,
        126,
        366,
        192,
        "Dual Radar (2x HC-SR04 + 2x SG90) & 2x LM393",
        "Strict 3.3V Pin Safety (NO 5V-Tolerant Inputs on ESP32)",
        [
            "Front ECHO: GPIO 34 (1k/2k divider) | TRIG: GPIO 16",
            "Rear ECHO: GPIO 35 (1k/2k divider) | TRIG: GPIO 17",
            f"{C.timing.ultrasonic_pingpong_ms} ms ping-pong + {C.filters.us_echo_timeout_ms} ms echo timeout unstick",
            f"Front SG90: GPIO 18 | Rear SG90: GPIO 19 ({C.modes.servo_angle_right_deg}..{C.modes.servo_angle_left_deg} deg, {C.modes.servo_slew_deg_per_sec:.0f} deg/s)",
            f"2x LM393 (3.3V, FALLING): GPIO 36/39 ({C.odometry.enc_min_pulse_interval_us} us + idle gate)",
        ],
        "#7c3aed",
        tag="ultrasonic + odometry",
    )

    svg.card(
        1174,
        126,
        354,
        192,
        "OLED Cockpit & Passive Buzzer (17 Safe GPIOs)",
        f"Time-Sliced I2C SH1106/SSD1306 (~6.7 Hz, {C.timing.oled_refresh_period_ms} ms, busy guard)",
        [
            "OLED 128x64: GPIO 21 (SDA) / GPIO 22 (SCL)",
            "I2C 400 kHz with automatic 100 kHz fallback",
            "Live HUD: Mode, ENOW:OK, ON/ARK cm, Speed cm/s",
            "Passive Buzzer: GPIO 23 (LEDC 2.5 kHz alert)",
            "External park/brake/reverse LEDs disabled (v2.0)",
        ],
        "#7c3aed",
        tag="oled_ssd1306.c",
    )

    svg.card(
        788,
        366,
        740,
        214,
        "ESP32-WROOM-32 (CP2102, Vehicle Controller — Dual-Core 240 MHz)",
        "100 Hz Control Loop | IRAM_ATTR ISRs + esp_timer_get_time() | SSOT config.h",
        [
            f"Median-5 + white-accel 1D Kalman (front & rear, {C.filters.us_min_valid_cm:.0f}..{C.filters.us_max_valid_cm:.0f} cm) + servo reset",
            f"Lookahead PD ADAS ({C.control.adas_engage_dist_cm:.0f} cm, Kp={C.control.adas_kp:.2f}, Kd={C.control.adas_kd:.2f}, <= {C.control.adas_critical_dist_cm:.0f}+{C.control.adas_hysteresis_cm:.0f} cm short-brake)",
            f"LM393 M/T (1/T) + PI sync (Kp={C.odometry.enc_sync_kp:.2f}, Ki={C.odometry.enc_sync_ki:.2f}) | track={C.odometry.wheel_track_width_cm:.0f} cm",
            f"4 Modes: Cruise (0% lock), Joystick, Auto ({C.modes.auto_turn_speed_pct}% turn), Park ({C.modes.park_maneuver_speed_pct}%, >= {C.modes.park_min_gap_cm:.0f} cm)",
            f"Soft-knee [0.01..0.08] PWM, slew {C.control.pwm_slew_rate_per_sec:.0f}/s, neutral re-arm, {C.timing.failsafe_timeout_ms} ms watchdog",
        ],
        "#0e7490",
        tag="esp32/vehicle_esp32/",
    )

    svg.card(
        788,
        626,
        340,
        166,
        "ESP-NOW 2.4 GHz Receiver + Onboard PCB Antenna",
        f"Wi-Fi STA Ch {C.modes.espnow_channel} (2.412 GHz) | Instant Link",
        [
            "Built-in 2.4 GHz PCB antenna (no external antenna needed)",
            "Verifies 0xA5, CRC-8 & ESPNOW_FLAG_CALIBRATED",
            "Thread-safe handoff to loop(); resets 500 ms timer",
        ],
        "#ea580c",
        tag="espnow_protocol.h",
    )

    svg.card(
        1150,
        626,
        378,
        166,
        "Dual H-Bridge Driver & 4x TT Gearmotors",
        "LEDC 1 kHz 10-bit: GPIO 25 (PWMA/L) / GPIO 14 (PWMB/R)",
        [
            "Dir: GPIO 26/27 (L), GPIO 13/32 (R), STBY -> 3V3",
            f"Soft-knee + [{C.control.min_pwm}..{C.control.max_pwm}] PWM + TB6612 Short-Brake",
            "4x 100 nF ceramic EMI capacitors across motor terminals",
        ],
        "#15803d",
        tag="drive_control.c",
    )

    svg.card(
        788,
        822,
        740,
        86,
        "Dual-Language Digital Twin & CI Verification",
        "C99 Native GCC (-Wdouble-promotion -Werror) + Python Mirror (smart_4wd_vehicle/)",
        [
            "17 automated pytest suites verify SSOT, mirrors, link, CRC-8, IMU, odometry, ADAS & FSM",
        ],
        "#0f766e",
        tag="tests/{control,firmware,platform}/",
    )

    # Arrows inside Vehicle
    svg.arrow([(971, 318), (971, 366)], "#7c3aed", label="ISR + RingBuf", label_at=(971, 342))
    svg.arrow([(1351, 366), (1351, 318)], "#7c3aed", label="I2C + GPIO", label_at=(1351, 342))
    svg.arrow([(958, 626), (958, 580)], "#ea580c", label="ESP-NOW RX", label_at=(958, 603))
    svg.arrow([(1339, 580), (1339, 626)], "#15803d", label="LEDC PWM + Dir", label_at=(1339, 603))

    # Wireless ESP-NOW bridge across nodes
    svg.arrow(
        [(610, 709), (788, 709)],
        "#dc2626",
        width=2.6,
        dash="8 5",
        label=f"ESP-NOW ({C.modes.espnow_payload_size} B)",
        label_at=(699, 686),
    )
    svg.text(699, 730, "50 Hz | ~1-3 ms", size=9.5, color=DEEP_ACCENTS["#dc2626"], weight="bold", anchor="middle")
    svg.text(699, 745, "Ch 1 | 0xA5 + CRC-8", size=9.2, color=NOTE, anchor="middle")

    svg.save(ASSETS / "smart_4wd_vehicle_architecture.svg")


def build_state_flowchart() -> None:
    C = CONFIG
    svg = SVG(1480, 920)

    svg.text(
        40,
        36,
        "Glove-Controlled Smart Autonomous 4WD Vehicle - State Machine & Control Flow (v2.0)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        (
            f"Independent Boot | Sequential Dual-Servo Self-Test | 4 Driving Modes | "
            f"Bidirectional PD ADAS (<= {C.control.adas_critical_dist_cm:.0f} cm Block) | "
            f"{C.timing.failsafe_timeout_ms} ms Watchdog Failsafe"
        ),
        size=11.6,
        color=NOTE,
    )

    # Top lifecycle band
    svg.band(28, 82, 1424, 244, "1. POWER-ON LIFECYCLE, SAFE HANDSHAKE & WATCHDOG SUPERVISION", "#0ea5e9")

    svg.card(
        54,
        124,
        390,
        176,
        "SYS_BOOT_SELFTEST",
        f"Smooth Stepwise Hardware Check (8 x {C.timing.selftest_step_ms} ms)",
        [
            "Init ESP-NOW, OLED (400/100 kHz), LEDC & ISRs",
            f"Smooth Front SG90 ({C.modes.servo_angle_right_deg}->{C.modes.servo_angle_left_deg}->90) then Rear SG90",
            f"Rate-limited at {C.modes.servo_slew_deg_per_sec:.0f} deg/s to curb 5V Buck inrush",
            "Tests passive buzzer (GPIO 23, 200 ms tone)",
            "Motor outputs remain strictly disabled (PWM = 0)",
        ],
        "#b45309",
        tag="vehicle_esp32.ino",
    )

    svg.card(
        526,
        124,
        400,
        176,
        "SYS_WAIT_SIGNAL",
        'OLED Cockpit: "SINYAL BEKLENIYOR"',
        [
            "Motors locked at PWM = 0; servos centered at 90 deg",
            f"Glove executes ~{C.timing.glove_calib_duration_ms} ms stillness-gated Tare",
            "Accepts independent boot order (Glove or Vehicle first)",
            "Valid 0xA5 + CRC-8 + CALIBRATED packet starts link",
            "Safe neutral re-arming (armed) required before drive",
        ],
        "#2563eb",
        tag="Safe Handshake",
    )

    svg.card(
        1012,
        124,
        414,
        176,
        "SYS_FAILSAFE (500 ms Watchdog)",
        'OLED Cockpit: "SINYAL YOK - FAILSAFE"',
        [
            f"Triggered if > {C.timing.failsafe_timeout_ms} ms elapses without valid ESP-NOW packet",
            "Immediate Short-Brake (PWM = 0) + armed latch cleared",
            "Activates passive buzzer alert (GPIO 23) + OLED banner",
            f"Buzzer alert period: {C.control.failsafe_beep_period_ms} ms",
            "Resumes SYS_RUNNING only after neutral glove re-arming",
        ],
        "#dc2626",
        tag="drive_control.c",
    )

    svg.arrow([(444, 212), (526, 212)], "#b45309", label="Self-Test OK", label_at=(485, 190))

    # Bottom running cluster band
    svg.band(
        28,
        396,
        1424,
        494,
        "2. SYS_RUNNING — 100 Hz CLOSED-LOOP CONTROL & 4 OPERATING MODES (Mode Button GPIO 3 Cycles 1 -> 2 -> 3 -> 4 -> 1)",
        "#15803d",
    )

    svg.card(
        52,
        444,
        326,
        294,
        "MODE 1: CRUISE CONTROL",
        "Starts at 0% Speed | Speed +/- Active",
        [
            f"0% locks steer; GPIO 1/4 step +/-{C.control.cruise_speed_step_pct}% (0..{C.control.cruise_max_speed_pct}%)",
            f"Glove Roll (+/-{C.control.deadzone_roll_deg:.0f} deg DZ) steers smoothly",
            "LM393 dual-healthy PI straight PWM sync",
            f"Front PD ADAS engages < {C.control.adas_engage_dist_cm:.0f} cm",
            f"Hard forward block <= {C.control.adas_critical_dist_cm:.0f} cm (+{C.control.adas_hysteresis_cm:.0f} cm hyst)",
            "Emergency brake bypasses slew + Short-Brake",
            "Brake hold flag stays 300 ms on stop",
        ],
        "#0f766e",
        tag="MODE_1_CRUISE",
    )

    svg.card(
        400,
        444,
        326,
        294,
        "MODE 2: PROPORTIONAL GLOVE",
        "Arcade Joystick | B2/B3: 40-100% Cap",
        [
            f"Pitch: forward/reverse (+/-{C.control.deadzone_pitch_deg:.0f} deg DZ)",
            "Roll: desat-preserved differential turn",
            f"Cubic Expo ({C.control.expo_factor:.2f}) + soft-knee PWM map",
            "Bidirectional Lookahead PD ADAS",
            f"Reverse blocked <= {C.control.adas_critical_dist_cm:.0f} cm (+{C.control.adas_hysteresis_cm:.0f} cm hyst)",
            "Dynamic rear park beep (GPIO 23 buzzer)",
            "Reverse state flag tracks rear ADAS",
        ],
        "#2563eb",
        tag="MODE_2_JOYSTICK",
    )

    svg.card(
        748,
        444,
        330,
        294,
        "MODE 3: AUTONOMOUS COURSE",
        "B2: Start/Pause | B3: 40/50/65% Spd",
        [
            f"Cruises at {C.modes.auto_cruise_speed_pct}% with PD ADAS & PI sync",
            f"Brakes when front <= {C.modes.auto_obstacle_stop_cm:.0f} cm",
            f"SG90 R ({C.modes.auto_servo_settle_ms} ms) & L ({C.modes.auto_servo_sweep180_ms} ms) @ {C.modes.servo_slew_deg_per_sec:.0f} deg/s",
            f"{C.modes.auto_turn_speed_pct}% turn to {C.modes.auto_turn_target_deg:.0f} deg (track={C.odometry.wheel_track_width_cm:.0f} cm)",
            "Both blocked -> reverse escape + 180 deg turn",
            f"Rear HC-SR04 aborts escape <= {C.control.adas_critical_dist_cm:.0f} cm",
            f"Re-centers servo to 90 deg ({C.modes.auto_servo_recenter_ms} ms)",
        ],
        "#7c3aed",
        tag="MODE_3_AUTO_OBSTACLE",
    )

    svg.card(
        1100,
        444,
        326,
        294,
        "MODE 4: PARALLEL PARKING",
        "B2: Right/Left | B3: Start/Reset",
        [
            f"Front SG90 turns to {C.modes.servo_angle_right_deg}/{C.modes.servo_angle_left_deg} deg",
            f"Verifies wall <= {C.modes.park_side_wall_max_cm:.0f} cm, then gap >= {C.modes.park_gap_min_depth_cm:.0f} cm",
            f"LM393 measures >= {C.modes.park_min_gap_cm:.0f} cm (3 cm hysteresis)",
            f"Pre-aims rear SG90; T1 {C.modes.park_turn_target_deg:.0f} deg ({C.modes.park_maneuver_speed_pct}% pwr)",
            "T2 straight -> T3 counter-curve (rear guarded)",
            f"T4 ({C.modes.park_t4_forward_align_ms} ms) forward alignment step",
            "Centers both servos to 90 deg on finish",
        ],
        "#ea580c",
        tag="MODE_4_AUTO_PARK",
    )

    # Bottom shared safety footer inside SYS_RUNNING
    svg.card(
        52,
        762,
        1374,
        104,
        "Shared 100 Hz Actuation Safety & Telemetry Pipeline (Active Across All 4 Modes)",
        "Applied Before Writing LEDC Hardware PWM Channels (GPIO 25/14)",
        [
            (
                f"Slew limiter ({C.control.pwm_slew_rate_per_sec:.0f} PWM/s) on cruise; bypassed on emergency Short-Brake | "
                f"Soft-knee + [{C.control.min_pwm}..{C.control.max_pwm}] PWM protects 6V TT motors on 3S LiPo"
            ),
            (
                f"{C.timing.ultrasonic_pingpong_ms} ms Ping-Pong HC-SR04 -> Median-5 + open-space unstick -> white-accel 1D Kalman -> Lookahead PD ADAS | "
                f"Time-sliced ~6.7 Hz ({C.timing.oled_refresh_period_ms} ms) OLED + flush-busy guard"
            ),
        ],
        "#0e7490",
    )

    # Transitions between top lifecycle and SYS_RUNNING
    svg.arrow([(726, 300), (726, 396)], "#15803d", width=2.4, label="First Valid ESP-NOW Pkt", label_at=(726, 348))
    svg.arrow(
        [(1130, 396), (1130, 300)],
        "#dc2626",
        width=2.4,
        label=f"> {C.timing.failsafe_timeout_ms} ms No Signal",
        label_at=(1130, 348),
    )
    svg.arrow(
        [(1310, 300), (1310, 396)],
        "#15803d",
        width=2.2,
        dash="6 4",
        label="ESP-NOW Link Restored",
        label_at=(1310, 348),
    )

    svg.save(ASSETS / "smart_4wd_vehicle_flowchart.svg")


def build_power_architecture() -> None:
    C = CONFIG
    svg = SVG(1480, 760)

    svg.text(
        40,
        36,
        "Glove-Controlled Smart Autonomous 4WD Vehicle - Power Distribution & Star Grounding (v2.0)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        f"Isolated High-Current Motor Rail (3S LiPo {C.control.battery_nominal_v:.1f}V/{C.control.battery_max_v:.1f}V) vs. Regulated 5V Buck Logic/Servo Rail | Common Star GND | Strict 3.3V GPIO Protection (1k/2k Echo Dividers)",
        size=11.6,
        color=NOTE,
    )

    # Left: Vehicle Power Tree
    svg.band(
        28,
        84,
        886,
        646,
        f"1. VEHICLE POWER DOMAIN (3S LiPo {C.control.battery_nominal_v:.1f}V Nominal / {C.control.battery_max_v:.1f}V Full Charge)",
        "#ea580c",
    )

    svg.card(
        52,
        130,
        244,
        162,
        "3S LiPo Battery Pack",
        f"{C.control.battery_nominal_v:.1f}V Nom / {C.control.battery_max_v:.1f}V Max (20C+)",
        [
            "XT60 + 5A-10A inline fuse",
            "6A-10A main ON/OFF switch",
            "3S balance buzzer (3.5V/cell)",
            f"Cutoff >= {C.control.battery_min_v:.1f}V (3.3V/cell)",
        ],
        "#dc2626",
    )

    svg.card(
        336,
        130,
        250,
        162,
        "Motor Driver Rail (VM)",
        "TB6612FNG / L298N (3S LiPo VM)",
        [
            "Drives 4x 6V yellow TT motors",
            f"MAX_PWM = {C.control.max_pwm}/999 (~6.0V eff)",
            "470 uF 25V VM + 4x 100 nF EMI",
            "Direct 18-20 AWG return to GND",
        ],
        "#ea580c",
    )

    svg.card(
        336,
        326,
        250,
        166,
        "5V Buck Regulator",
        "LM2596 / MP1584 (5.00V Out)",
        [
            f"Steps {C.control.battery_nominal_v:.1f}V-{C.control.battery_max_v:.1f}V down to 5.00V",
            "470-1000 uF (25V) bulk cap",
            "Isolates MCU from motor sag",
            "Feeds 5V perfboard distribution",
        ],
        "#0ea5e9",
    )

    svg.card(
        626,
        130,
        264,
        362,
        "5V Perfboard Distribution",
        "Regulated Logic, Radar & Servos",
        [
            "ESP32 5V pin -> 3.3V LDO -> OLED",
            "2x SG90 Servos (GPIO 18 / 19)",
            "2x HC-SR04 Sensors (TRIG 16/17)",
            "1k/2k divider -> GPIO 34/35 ECHO",
            "2x LM393 powered at 3.3V (GPIO 36/39)",
            "Passive Buzzer (GPIO 23, 2.5 kHz)",
            "External LEDs disabled (17 GPIOs)",
            "Smooth 80 deg/s dual-servo boot",
            "Lowers peak 5V Buck inrush load",
            "TB6612FNG STBY tied directly to 3V3",
        ],
        "#15803d",
        tag="Strict 3.3V GPIO Safety",
    )

    svg.card(
        52,
        554,
        838,
        148,
        "VEHICLE COMMON STAR GROUND BUS (Perfboard Copper Rail)",
        "Single-Point Low-Impedance Reference Eliminating Ground Loops & Reset Brownouts",
        [
            "Ties Battery (-), Motor Driver GND, 5V Buck GND, ESP32 GND, 2x SG90 GND, 2x HC-SR04 GND, 2x LM393 GND, 1k/2k Dividers, OLED & Buzzer",
            "High-current motor return paths routed separately to the star node away from I2C / Echo / Encoder signal ground",
            f"Software slew-rate limiter ({C.control.pwm_slew_rate_per_sec:.0f} PWM/s) prevents 3S LiPo surge brownout dips",
        ],
        "#64748b",
    )

    # Vehicle arrows
    svg.arrow([(296, 210), (336, 210)], "#dc2626", width=2.2)
    svg.arrow([(296, 236), (316, 236), (316, 408), (336, 408)], "#dc2626", width=2.2)
    svg.arrow([(586, 408), (626, 408)], "#0ea5e9", width=2.2, label="5.00V", label_at=(606, 386))
    svg.arrow([(174, 292), (174, 554)], "#64748b", width=1.8, dash="5 4", label="GND", label_at=(174, 424))
    svg.arrow([(461, 492), (461, 554)], "#64748b", width=1.8, dash="5 4")
    svg.arrow([(758, 492), (758, 554)], "#64748b", width=1.8, dash="5 4")

    # Right: Glove Power Tree
    svg.band(944, 84, 508, 646, "2. GLOVE POWER DOMAIN (18650 + TP4056, No Boost)", "#7c3aed")

    svg.card(
        984,
        130,
        428,
        112,
        "1x 18650 Li-ion (3.7V) + Protected TP4056",
        "DW01A + 8205A Protection | ON/OFF Switch + 470 uF",
        [
            "TP4056 OUT+ -> Switch -> 470 uF cap -> C3 5V pin",
            "No MT3608 boost needed (~85-90% linear efficiency)",
        ],
        "#dc2626",
    )

    svg.card(
        984,
        286,
        428,
        112,
        "ESP32-C3 SuperMini (5V Input -> ME6211 LDO)",
        "Low-Dropout 3.3V LDO (~0.3V) | 11 dBm TX Limit",
        [
            "Runs cleanly from 3.7V-4.2V 1S cell down to ~3.4V",
            "Drives MPU-6050 & 3x buttons (GPIO 3/1/4, no LED 8)",
        ],
        "#0ea5e9",
    )

    svg.card(
        970,
        444,
        214,
        124,
        "Onboard 2.4 GHz Antenna",
        "Ceramic Antenna (C3)",
        [
            "Built-in on SuperMini",
            "WiFi.setTxPower(11 dBm)",
            "Low TX peak current",
        ],
        "#ea580c",
    )

    svg.card(
        1206,
        444,
        220,
        124,
        "MPU-6050 (GY-521)",
        "I2C 400 kHz Sensor (3.3V)",
        [
            "Powered from C3 3V3",
            "14-byte burst @ 100 Hz",
            "GPIO 6 (SDA) / 10 (SCL)",
        ],
        "#7c3aed",
    )

    svg.card(
        970,
        604,
        456,
        98,
        "GLOVE COMMON GND BUS (Perfboard)",
        "Shared Reference for Battery (-), ESP32-C3, MPU-6050 & 3x Buttons",
        [
            "GPIO 3 / 1 / 4 tactile buttons pull directly to common GND",
        ],
        "#64748b",
    )

    # Glove arrows
    svg.arrow([(1198, 242), (1198, 286)], "#dc2626", width=2.2, label="3.7-4.2V", label_at=(1198, 264))
    svg.arrow([(1130, 398), (1077, 444)], "#0ea5e9", width=2.0, label="RF/3V3", label_at=(1084, 418))
    svg.arrow([(1266, 398), (1316, 444)], "#0ea5e9", width=2.0, label="3.3V", label_at=(1312, 418))
    svg.arrow([(1077, 568), (1077, 604)], "#64748b", width=1.6, dash="5 4")
    svg.arrow([(1316, 568), (1316, 604)], "#64748b", width=1.6, dash="5 4")

    svg.save(ASSETS / "smart_4wd_vehicle_power.svg")


def build_system_architecture_tr() -> None:
    C = CONFIG
    svg = SVG(1580, 960)

    svg.text(
        40,
        36,
        "Eldiven Kontrollü Akıllı Otonom 4WD Araç - Sistem Mimarisi (v2.0)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        (
            f"Araç: ESP32-WROOM-32 | Eldiven: ESP32-C3 SuperMini | ESP-NOW K{C.modes.espnow_channel} "
            f"({C.modes.espnow_payload_size}-byte, ~1-3 ms) | 2x HC-SR04 ({C.timing.ultrasonic_pingpong_ms} ms Ping-Pong) "
            f"+ 2x SG90 + 2x LM393 ({C.odometry.enc_slots_per_rev} yarık/tur)"
        ),
        size=11.6,
        color=NOTE,
    )

    # Sol Dugum: Eldiven Verici
    svg.band(28, 82, 650, 848, "1. GİYİLEBİLİR ELDİVEN VERİCİ DÜĞÜMÜ (18650 + TP4056 -> C3 SuperMini 5V)", "#2563eb")

    svg.card(
        52,
        126,
        290,
        158,
        "MPU-6050 6-Eksen IMU (GY-521)",
        "I2C: GPIO 6 (SDA) / GPIO 10 (SCL) @ 400 kHz",
        [
            f"100 Hz ({C.timing.imu_sample_period_ms} ms) burst + I2C kurtarma",
            f"Durağanlık kontrollü {C.timing.glove_calib_duration_ms} ms Tare + bias",
            "Yukarı/Aşağı 1 sn basarak yeniden Tare",
            "+90° Z eksen dönüşümü & atan2f()",
        ],
        "#7c3aed",
        tag="mpu6050_esp32.cpp",
    )

    svg.card(
        364,
        126,
        290,
        158,
        "3x Moda Duyarlı Taktik Buton",
        f"INPUT_PULLUP + {C.timing.btn_debounce_ms} ms Yazılımsal Debounce",
        [
            "GPIO 3 (Mod): Mod 1->2->3->4->1 döngüsü",
            "GPIO 1 (Yukarı) / GPIO 4 (Aşağı): M1 +/-%10",
            "M2: %40-100 | M3: Başlat / %40-50-65",
            "M4: Sağ/Sol cep (B2) | Başlat/Sıfırla (B3)",
        ],
        "#7c3aed",
        tag="glove_esp32.ino",
    )

    svg.card(
        52,
        344,
        602,
        214,
        "ESP32-C3 SuperMini (Eldiven Kontrolcü — RISC-V, Boost Yok)",
        "5 Güvenli GPIO (2, 8, 9 Boş) | 5 Hz USB Telemetri | 11 dBm TX",
        [
            f"100 Hz Adaptif Kalman (Q={C.filters.kf_imu_q_angle}, R={C.filters.kf_imu_r_measure}, |a|-1g > {C.filters.kf_imu_accel_gate_g}g ise 25x R)",
            "i2c_bus_recover() kurtarma + IMU arıza koruması (hata varsa TX yok)",
            f"{C.modes.espnow_payload_size}-byte EspNowControlPacket_t (0xA5, sıra, mod, hız%, 0.1°, CRC-8)",
            f"Kanal {C.modes.espnow_channel} üzerinden {1000 // C.timing.espnow_tx_period_ms} Hz ({C.timing.espnow_tx_period_ms} ms periyot) doğrudan yayın",
            "Çekirdek C99 kodu GCC -std=c99 -Wdouble-promotion -Werror ile doğrulandı",
        ],
        "#0e7490",
        tag="esp32/glove_esp32/",
    )

    svg.card(
        96,
        626,
        514,
        166,
        "ESP-NOW 2.4 GHz Verici + Dahili PCB Anten",
        f"Wi-Fi STA Kanal {C.modes.espnow_channel} (2.412 GHz) | Broadcast / Opsiyonel MAC Kilidi",
        [
            "Dahili 2.4 GHz PCB anten (harici anten gerekmez)",
            "Eşleşme veya yeniden bağlanma gecikmesi yok (~1-3 ms)",
            f"{C.modes.espnow_payload_size}-byte paket gönderimi (0xA5 + CRC-8, < 250 B limiti)",
        ],
        "#ea580c",
        tag="espnow_protocol.h",
    )

    svg.card(
        52,
        822,
        602,
        86,
        "Eldiven Zamanlama ve Güvenlik Sözleşmesi",
        "Deterministik Gerçek Zamanlı Telemetri",
        [
            f"Açılışta daima Mod 1 ve %0 hız | Araç watchdog zaman aşımı: {C.timing.failsafe_timeout_ms} ms",
        ],
        "#64748b",
    )

    # Eldiven ic oklar
    svg.arrow([(197, 284), (197, 344)], "#7c3aed", label="I2C 100 Hz", label_at=(197, 314))
    svg.arrow([(509, 284), (509, 344)], "#7c3aed", label="GPIO Okuma", label_at=(509, 314))
    svg.arrow([(353, 558), (353, 626)], "#ea580c", label="ESP-NOW 50 Hz TX", label_at=(353, 592))

    # Sag Dugum: Akilli 4WD Arac Alicisi
    svg.band(
        764,
        82,
        788,
        848,
        f"2. AKILLI OTONOM 4WD ARAÇ ALICI DÜĞÜMÜ (3S LiPo {C.control.battery_nominal_v:.1f}V/{C.control.battery_max_v:.1f}V + 5V Buck)",
        "#0f766e",
    )

    svg.card(
        788,
        126,
        366,
        192,
        "Çift Radar (2x HC-SR04 + 2x SG90) & 2x LM393",
        "Kesin 3.3V Pin Güvenliği (ESP32 5V Toleranslı Değil)",
        [
            "Ön ECHO: GPIO 34 (1k/2k bölücü) | TRIG: GPIO 16",
            "Arka ECHO: GPIO 35 (1k/2k bölücü) | TRIG: GPIO 17",
            f"{C.timing.ultrasonic_pingpong_ms} ms ping-pong + {C.filters.us_echo_timeout_ms} ms timeout açma",
            f"Ön SG90: GPIO 18 | Arka SG90: GPIO 19 ({C.modes.servo_angle_right_deg}..{C.modes.servo_angle_left_deg}°, {C.modes.servo_slew_deg_per_sec:.0f}°/s)",
            f"2x LM393 (3.3V, FALLING): GPIO 36/39 ({C.odometry.enc_min_pulse_interval_us} us + kilit)",
        ],
        "#7c3aed",
        tag="ultrasonic + odometry",
    )

    svg.card(
        1174,
        126,
        354,
        192,
        "OLED Kokpit & Pasif Buzzer (17 Güvenli GPIO)",
        f"Zaman Dilimli I2C SH1106/SSD1306 (~6.7 Hz, {C.timing.oled_refresh_period_ms} ms)",
        [
            "OLED 128x64: GPIO 21 (SDA) / GPIO 22 (SCL)",
            "I2C 400 kHz + otomatik 100 kHz yedek",
            "Canlı Ekran: Mod, ENOW:OK, ÖN/ARK cm, Hız cm/s",
            "Pasif Buzzer: GPIO 23 (LEDC 2.5 kHz ikaz tonu)",
            "Harici park/fren/geri LED'leri devre dışı (v2.0)",
        ],
        "#7c3aed",
        tag="oled_ssd1306.c",
    )

    svg.card(
        788,
        366,
        740,
        214,
        "ESP32-WROOM-32 (CP2102, Araç Kontrolcü — 240 MHz)",
        "100 Hz Kontrol Döngüsü | IRAM_ATTR Kesmeler + esp_timer_get_time() | SSOT config.h",
        [
            f"Medyan-5 + 1D Kalman (ön ve arka, {C.filters.us_min_valid_cm:.0f}..{C.filters.us_max_valid_cm:.0f} cm) + servo sıfırlama",
            f"Öngörülü PD ADAS ({C.control.adas_engage_dist_cm:.0f} cm, Kp={C.control.adas_kp:.2f}, Kd={C.control.adas_kd:.2f}, <= {C.control.adas_critical_dist_cm:.0f}+{C.control.adas_hysteresis_cm:.0f} cm short-brake)",
            f"LM393 M/T (1/T) + PI sync (Kp={C.odometry.enc_sync_kp:.2f}, Ki={C.odometry.enc_sync_ki:.2f}) | iz={C.odometry.wheel_track_width_cm:.0f} cm",
            f"4 Mod: Sabit (%0 kilit), Joystick, Otonom (%{C.modes.auto_turn_speed_pct}), Park (%{C.modes.park_maneuver_speed_pct}, >= {C.modes.park_min_gap_cm:.0f} cm)",
            f"Yumuşak [0.01..0.08] PWM, rampa {C.control.pwm_slew_rate_per_sec:.0f}/s, nötr re-arm, {C.timing.failsafe_timeout_ms} ms failsafe",
        ],
        "#0e7490",
        tag="esp32/vehicle_esp32/",
    )

    svg.card(
        788,
        626,
        340,
        166,
        "ESP-NOW 2.4 GHz Alıcı + Dahili PCB Anten",
        f"Wi-Fi STA Kanal {C.modes.espnow_channel} (2.412 GHz) | Anında Bağlantı",
        [
            "Dahili 2.4 GHz PCB anten (harici anten gerekmez)",
            "0xA5, CRC-8 ve ESPNOW_FLAG_CALIBRATED doğrulaması",
            "loop() içine kilitli güvenli aktarım; 500 ms sayaç reset",
        ],
        "#ea580c",
        tag="espnow_protocol.h",
    )

    svg.card(
        1150,
        626,
        378,
        166,
        "Çift H-Köprüsü Sürücü ve 4x TT Motor",
        "LEDC 1 kHz 10-bit: GPIO 25 (PWMA) / GPIO 14 (PWMB)",
        [
            "Yön: GPIO 26/27 (Sol), GPIO 13/32 (Sağ), STBY -> 3V3",
            f"Yumuşak rampa + [{C.control.min_pwm}..{C.control.max_pwm}] PWM + TB6612 Short-Brake",
            "Motor terminallerinde 4x 100 nF seramik EMI kondansatör",
        ],
        "#15803d",
        tag="drive_control.c",
    )

    svg.card(
        788,
        822,
        740,
        86,
        "Çift Dilli Dijital İkiz ve CI Doğrulaması",
        "Yerel GCC C99 (-Wdouble-promotion -Werror) + Python Eşleniği (smart_4wd_vehicle/)",
        [
            "17 otomatik pytest testi: SSOT, Arduino aynaları, bağımsız link, CRC-8, IMU, odometri, ADAS ve FSM",
        ],
        "#0f766e",
        tag="tests/{control,firmware,platform}/",
    )

    # Arac ic oklar
    svg.arrow([(971, 318), (971, 366)], "#7c3aed", label="ISR + Tampon", label_at=(971, 342))
    svg.arrow([(1351, 366), (1351, 318)], "#7c3aed", label="I2C + GPIO", label_at=(1351, 342))
    svg.arrow([(958, 626), (958, 580)], "#ea580c", label="ESP-NOW RX", label_at=(958, 603))
    svg.arrow([(1339, 580), (1339, 626)], "#15803d", label="LEDC PWM + Yön", label_at=(1339, 603))

    # Kablosuz ESP-NOW koprusu
    svg.arrow(
        [(610, 709), (788, 709)],
        "#dc2626",
        width=2.6,
        dash="8 5",
        label=f"ESP-NOW ({C.modes.espnow_payload_size} B)",
        label_at=(699, 686),
    )
    svg.text(699, 730, "50 Hz | ~1-3 ms", size=9.5, color=DEEP_ACCENTS["#dc2626"], weight="bold", anchor="middle")
    svg.text(699, 745, "K1 | 0xA5 + CRC-8", size=9.2, color=NOTE, anchor="middle")

    svg.save(ASSETS / "smart_4wd_vehicle_architecture_tr.svg")


def build_state_flowchart_tr() -> None:
    C = CONFIG
    svg = SVG(1480, 920)

    svg.text(
        40,
        36,
        "Eldiven Kontrollü Akıllı Otonom 4WD Araç - Durum Makinesi ve Akış Şeması (v2.0)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        (
            f"Bağımsız Açılış | Sıralı Çift Servo Self-Test | 4 Sürüş Modu | "
            f"Çift Yönlü PD ADAS (<= {C.control.adas_critical_dist_cm:.0f} cm Blok) | "
            f"{C.timing.failsafe_timeout_ms} ms Watchdog Failsafe"
        ),
        size=11.6,
        color=NOTE,
    )

    # Ust yasam dongusu bandi
    svg.band(28, 82, 1424, 244, "1. AÇILIŞ YAŞAM DÖNGÜSÜ, GÜVENLİ EL SIKIŞMA VE WATCHDOG DENETİMİ", "#0ea5e9")

    svg.card(
        54,
        124,
        390,
        176,
        "SYS_BOOT_SELFTEST",
        f"Yumuşak Donanım Testi (8 x {C.timing.selftest_step_ms} ms)",
        [
            "ESP-NOW, OLED (400/100 kHz), LEDC ve kesmeleri başlat",
            f"Yumuşak Ön SG90 ({C.modes.servo_angle_right_deg}->{C.modes.servo_angle_left_deg}->90), sonra Arka SG90",
            f"{C.modes.servo_slew_deg_per_sec:.0f}°/s hız sınırı ile 5V Buck akımını korur",
            "Pasif buzzer testi (GPIO 23, 200 ms ikaz tonu)",
            "Motor çıkışları kesinlikle kilitli (PWM = 0)",
        ],
        "#b45309",
        tag="vehicle_esp32.ino",
    )

    svg.card(
        526,
        124,
        400,
        176,
        "SYS_WAIT_SIGNAL",
        'OLED Kokpit: "SINYAL BEKLENIYOR"',
        [
            "Motorlar kilitli (PWM = 0); servolar 90° merkezde",
            f"Eldiven ~{C.timing.glove_calib_duration_ms} ms durağanlık kontrollü Tare yapar",
            "Bağımsız açılış sırası (önce araç veya eldiven)",
            "Geçerli 0xA5 + CRC-8 + CALIBRATED paketi başlatır",
            "Sürüş öncesi nötr konum onayı (armed) şarttır",
        ],
        "#2563eb",
        tag="Güvenli Başlatma",
    )

    svg.card(
        1012,
        124,
        414,
        176,
        "SYS_FAILSAFE (500 ms Watchdog)",
        'OLED Kokpit: "SINYAL YOK - FAILSAFE"',
        [
            f"{C.timing.failsafe_timeout_ms} ms geçerli ESP-NOW paketi gelmezse tetiklenir",
            "Anında Short-Brake (PWM = 0) + armed kilidi sıfırla",
            "Pasif buzzer (GPIO 23) + OLED uyarı ekranı",
            f"Buzzer ikaz periyodu: {C.control.failsafe_beep_period_ms} ms",
            "Sadece eldiven nötr konuma dönünce sürüşe geçer",
        ],
        "#dc2626",
        tag="drive_control.c",
    )

    svg.arrow([(444, 212), (526, 212)], "#b45309", label="Self-Test OK", label_at=(485, 190))

    # Alt calisma modlari bandi
    svg.band(
        28,
        396,
        1424,
        494,
        "2. SYS_RUNNING — 100 Hz KAPALI ÇEVRİM KONTROL VE 4 ÇALIŞMA MODU (Mod Butonu GPIO 3: 1 -> 2 -> 3 -> 4 -> 1)",
        "#15803d",
    )

    svg.card(
        52,
        444,
        326,
        294,
        "MOD 1: SABİT HIZ (CRUISE)",
        "%0 Hızla Başlar | Hız +/- Aktif",
        [
            f"%0'da dönüş kilitli; GPIO 1/4 +/-%{C.control.cruise_speed_step_pct} (0..{C.control.cruise_max_speed_pct})",
            f"Eldiven Roll (+/-{C.control.deadzone_roll_deg:.0f}° ölü bölge) ile dönüş",
            "Çift sağlıklı LM393 PI düz gidiş senkronu",
            f"Ön PD ADAS < {C.control.adas_engage_dist_cm:.0f} cm'de devreye girer",
            f"İleri sert blokaj <= {C.control.adas_critical_dist_cm:.0f} cm (+{C.control.adas_hysteresis_cm:.0f} cm hist.)",
            "Acil frende rampa atlanır + Short-Brake",
            "Duruşta fren bayrağı 300 ms aktif kalır",
        ],
        "#0f766e",
        tag="MODE_1_CRUISE",
    )

    svg.card(
        400,
        444,
        326,
        294,
        "MOD 2: ORANSAL ELDİVEN",
        "Joystick | B2/B3: %40-100 Tavan",
        [
            f"Pitch: ileri/geri hız (+/-{C.control.deadzone_pitch_deg:.0f}° ölü bölge)",
            "Roll: doyum korumalı diferansiyel dönüş",
            f"Kübik Expo ({C.control.expo_factor:.2f}) + yumuşak PWM eğrisi",
            "Çift yönlü (ön + arka) öngörülü PD ADAS",
            f"Geri blokaj <= {C.control.adas_critical_dist_cm:.0f} cm (+{C.control.adas_hysteresis_cm:.0f} cm hist.)",
            "Arka mesafeye bağlı dinamik buzzer bip",
            "Geri vites bayrağı arka ADAS'ı izler",
        ],
        "#2563eb",
        tag="MODE_2_JOYSTICK",
    )

    svg.card(
        748,
        444,
        330,
        294,
        "MOD 3: OTONOM PARKUR",
        "B2: Başlat/Duraklat | B3: %40/50/65",
        [
            f"%{C.modes.auto_cruise_speed_pct} hızla PD ADAS + PI düz gidiş",
            f"Ön engel <= {C.modes.auto_obstacle_stop_cm:.0f} cm olunca fren yapar",
            f"SG90 sağ ({C.modes.auto_servo_settle_ms} ms) ve sol ({C.modes.auto_servo_sweep180_ms} ms) @ {C.modes.servo_slew_deg_per_sec:.0f}°/s",
            f"%{C.modes.auto_turn_speed_pct} güçle {C.modes.auto_turn_target_deg:.0f}° dönüş (iz={C.odometry.wheel_track_width_cm:.0f} cm)",
            "İki yön kapalıysa geri kaçış + 180° dönüş",
            f"Arka HC-SR04 <= {C.control.adas_critical_dist_cm:.0f} cm'de kaçışı keser",
            f"Servoyu 90° merkeze alır ({C.modes.auto_servo_recenter_ms} ms)",
        ],
        "#7c3aed",
        tag="MODE_3_AUTO_OBSTACLE",
    )

    svg.card(
        1100,
        444,
        326,
        294,
        "MOD 4: PARALEL PARK",
        "B2: Sağ/Sol | B3: Başlat/Sıfırla",
        [
            f"Ön SG90 {C.modes.servo_angle_right_deg}°/{C.modes.servo_angle_left_deg}° açıyla tarar",
            f"Duvar <= {C.modes.park_side_wall_max_cm:.0f} cm, boşluk >= {C.modes.park_gap_min_depth_cm:.0f} cm onay",
            f"LM393 en az {C.modes.park_min_gap_cm:.0f} cm cep ölçer (3 cm hist.)",
            f"Arka SG90 hazır; T1 {C.modes.park_turn_target_deg:.0f}° (%{C.modes.park_maneuver_speed_pct} güç)",
            "T2 düz geri -> T3 geri-sol (arka korumalı)",
            f"T4 ({C.modes.park_t4_forward_align_ms} ms) ileri hizalama adımı",
            "Bitişte her iki servo 90° merkeze döner",
        ],
        "#ea580c",
        tag="MODE_4_AUTO_PARK",
    )

    # Ortak guvenlik alt bandi
    svg.card(
        52,
        762,
        1374,
        104,
        "Ortak 100 Hz Sürüş Güvenliği ve Telemetri Hattı (Tüm 4 Modda Aktif)",
        "LEDC PWM Kanallarına (GPIO 25 / 14) Yazılmadan Önce Uygulanır",
        [
            (
                f"Rampa sınırlayıcı ({C.control.pwm_slew_rate_per_sec:.0f} PWM/s), acil Short-Brake'te atlanır | "
                f"Yumuşak geçiş + [{C.control.min_pwm}..{C.control.max_pwm}] PWM (3S LiPo'da 6V motor koruma)"
            ),
            (
                f"{C.timing.ultrasonic_pingpong_ms} ms Ping-Pong HC-SR04 -> Medyan-5 + açık alan kurtarma -> 1D Kalman -> PD ADAS | "
                f"Zaman dilimli ~6.7 Hz ({C.timing.oled_refresh_period_ms} ms) OLED + kilit"
            ),
        ],
        "#0e7490",
    )

    # Gecis oklari
    svg.arrow([(726, 300), (726, 396)], "#15803d", width=2.4, label="İlk Geçerli ESP-NOW", label_at=(726, 348))
    svg.arrow(
        [(1130, 396), (1130, 300)],
        "#dc2626",
        width=2.4,
        label=f"> {C.timing.failsafe_timeout_ms} ms Sinyal Yok",
        label_at=(1130, 348),
    )
    svg.arrow(
        [(1310, 300), (1310, 396)],
        "#15803d",
        width=2.2,
        dash="6 4",
        label="Sinyal Geri Geldi",
        label_at=(1310, 348),
    )

    svg.save(ASSETS / "smart_4wd_vehicle_flowchart_tr.svg")


def build_power_architecture_tr() -> None:
    C = CONFIG
    svg = SVG(1480, 760)

    svg.text(
        40,
        36,
        "Eldiven Kontrollü Akıllı Otonom 4WD Araç - Güç Dağıtımı ve Yıldız Topraklama (v2.0)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        f"İzole Motor Hattı (3S LiPo {C.control.battery_nominal_v:.1f}V/{C.control.battery_max_v:.1f}V) ve Regüleli 5V Buck Mantık/Servo Hattı | Ortak Yıldız GND | 3.3V GPIO Koruması (1k/2k Echo Bölücü)",
        size=11.6,
        color=NOTE,
    )

    # Sol: Arac Guc Alani
    svg.band(
        28,
        84,
        886,
        646,
        f"1. ARAÇ GÜÇ ALANI (3S LiPo {C.control.battery_nominal_v:.1f}V Nominal / {C.control.battery_max_v:.1f}V Tam Şarj)",
        "#ea580c",
    )

    svg.card(
        52,
        130,
        244,
        162,
        "3S LiPo Batarya Paketi",
        f"{C.control.battery_nominal_v:.1f}V Nom / {C.control.battery_max_v:.1f}V Maks (20C+)",
        [
            "XT60 + 5A-10A inline sigorta",
            "6A-10A ana ON/OFF anahtar",
            "3S balans alarmı (3.5V/hücre)",
            f"Kesim >= {C.control.battery_min_v:.1f}V (3.3V/hücre)",
        ],
        "#dc2626",
    )

    svg.card(
        336,
        130,
        250,
        162,
        "Motor Sürücü Hattı (VM)",
        "TB6612FNG / L298N (3S LiPo VM)",
        [
            "4x 6V sarı TT motor sürüşü",
            f"MAX_PWM = {C.control.max_pwm}/999 (~6.0V etkin)",
            "470 uF 25V VM + 4x 100 nF EMI",
            "18-20 AWG direkt GND dönüşü",
        ],
        "#ea580c",
    )

    svg.card(
        336,
        326,
        250,
        166,
        "5V Buck Regülatör",
        "LM2596 / MP1584 (5.00V Çıkış)",
        [
            f"{C.control.battery_nominal_v:.1f}V-{C.control.battery_max_v:.1f}V -> tam 5.00V",
            "470-1000 uF (25V) çıkış filtre",
            "MCU'yu motor gerilim düşümünden korur",
            "5V pertinaks dağıtımını besler",
        ],
        "#0ea5e9",
    )

    svg.card(
        626,
        130,
        264,
        362,
        "5V Pertinaks Dağıtımı",
        "Regüleli Mantık, Radar ve Servo",
        [
            "ESP32 5V pin -> 3.3V LDO -> OLED",
            "2x SG90 Servo (GPIO 18 / 19)",
            "2x HC-SR04 Sensör (TRIG 16/17)",
            "1k/2k bölücü -> GPIO 34/35 ECHO",
            "2x LM393 3.3V besleme (GPIO 36/39)",
            "Pasif Buzzer (GPIO 23, 2.5 kHz)",
            "Harici LED'ler devre dışı (17 GPIO)",
            "Yumuşak 80°/s çift servo açılış",
            "5V Buck tepe akımını düşürür",
            "TB6612FNG STBY -> direkt 3V3",
        ],
        "#15803d",
        tag="Kesin 3.3V Güvenliği",
    )

    svg.card(
        52,
        554,
        838,
        148,
        "ARAÇ ORTAK YILDIZ TOPRAK BARASI (Pertinaks Bakır Hat)",
        "Toprak Döngülerini ve Reset Brownout Riskini Önleyen Tek Nokta Referans",
        [
            "Pil (-), Motor Sürücü GND, 5V Buck GND, ESP32 GND, 2x SG90, 2x HC-SR04, 2x LM393, 1k/2k Bölücü, OLED ve Buzzer burada birleşir",
            "Yüksek akımlı motor dönüş hatları I2C / Echo / Enkoder sinyal toprağından ayrı yıldız noktasına bağlanır",
            f"Yazılımsal rampa sınırlayıcı ({C.control.pwm_slew_rate_per_sec:.0f} PWM/s) ani 3S LiPo akım darbelerini yumuşatır",
        ],
        "#64748b",
    )

    # Arac oklari
    svg.arrow([(296, 210), (336, 210)], "#dc2626", width=2.2)
    svg.arrow([(296, 236), (316, 236), (316, 408), (336, 408)], "#dc2626", width=2.2)
    svg.arrow([(586, 408), (626, 408)], "#0ea5e9", width=2.2, label="5.00V", label_at=(606, 386))
    svg.arrow([(174, 292), (174, 554)], "#64748b", width=1.8, dash="5 4", label="GND", label_at=(174, 424))
    svg.arrow([(461, 492), (461, 554)], "#64748b", width=1.8, dash="5 4")
    svg.arrow([(758, 492), (758, 554)], "#64748b", width=1.8, dash="5 4")

    # Sag: Eldiven Guc Alani
    svg.band(944, 84, 508, 646, "2. ELDİVEN GÜÇ ALANI (18650 + TP4056, Boost Yok)", "#7c3aed")

    svg.card(
        984,
        130,
        428,
        112,
        "1x 18650 Li-ion (3.7V) + Korumalı TP4056",
        "DW01A + 8205A Koruma | ON/OFF Anahtar + 470 uF",
        [
            "TP4056 OUT+ -> Anahtar -> 470 uF -> C3 5V pini",
            "MT3608 boost gerekmez (~%85-90 verimlilik)",
        ],
        "#dc2626",
    )

    svg.card(
        984,
        286,
        428,
        112,
        "ESP32-C3 SuperMini (5V Giriş -> ME6211 LDO)",
        "Düşük Düşümlü 3.3V LDO (~0.3V) | 11 dBm TX Limiti",
        [
            "3.7V-4.2V 1S pilden ~3.4V seviyesine kadar çalışır",
            "MPU-6050 ve 3x buton besler (GPIO 3/1/4, LED 8 yok)",
        ],
        "#0ea5e9",
    )

    svg.card(
        970,
        444,
        214,
        124,
        "Dahili 2.4 GHz Anten",
        "Seramik Anten (C3)",
        [
            "SuperMini üzerinde hazır",
            "WiFi.setTxPower(11 dBm)",
            "Düşük tepe akım tüketimi",
        ],
        "#ea580c",
    )

    svg.card(
        1206,
        444,
        220,
        124,
        "MPU-6050 (GY-521)",
        "I2C 400 kHz Sensör (3.3V)",
        [
            "C3 3V3 pininden beslenir",
            "100 Hz 14-byte burst okuma",
            "GPIO 6 (SDA) / 10 (SCL)",
        ],
        "#7c3aed",
    )

    svg.card(
        970,
        604,
        456,
        98,
        "ELDİVEN ORTAK GND BARASI (Pertinaks)",
        "Pil (-), ESP32-C3, MPU-6050 ve 3x Buton Ortak Referansı",
        [
            "GPIO 3 / 1 / 4 butonları doğrudan ortak GND'ye çeker",
        ],
        "#64748b",
    )

    # Eldiven oklari
    svg.arrow([(1198, 242), (1198, 286)], "#dc2626", width=2.2, label="3.7-4.2V", label_at=(1198, 264))
    svg.arrow([(1130, 398), (1077, 444)], "#0ea5e9", width=2.0, label="RF/3V3", label_at=(1084, 418))
    svg.arrow([(1266, 398), (1316, 444)], "#0ea5e9", width=2.0, label="3.3V", label_at=(1312, 418))
    svg.arrow([(1077, 568), (1077, 604)], "#64748b", width=1.6, dash="5 4")
    svg.arrow([(1316, 568), (1316, 604)], "#64748b", width=1.6, dash="5 4")

    svg.save(ASSETS / "smart_4wd_vehicle_power_tr.svg")


def main() -> None:
    build_system_architecture()
    build_state_flowchart()
    build_power_architecture()
    build_system_architecture_tr()
    build_state_flowchart_tr()
    build_power_architecture_tr()


if __name__ == "__main__":
    main()
