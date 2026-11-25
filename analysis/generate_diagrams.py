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
    "#0ea5e9": "#F0F9FF",  # Soft sky (Wait / RF)
    "#0e7490": "#ECFEFF",  # Soft cyan (STM32 Embedded)
    "#0f766e": "#F0FDFA",  # Soft teal (Vehicle / Verification)
    "#15803d": "#F0FDF4",  # Soft emerald (Active / Healthy)
    "#b45309": "#FFFBEB",  # Soft amber (Control / Self-Test)
    "#ea580c": "#FFF7ED",  # Soft orange (Power / RF TX-RX)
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
        "Glove-Controlled Smart Autonomous 4WD Vehicle - Dual-Node System Architecture (v1.3)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        (
            f"2x STM32F103C8T6 (72 MHz C99 HAL) | nRF24L01+ Ch {C.modes.rf_channel} "
            f"({C.modes.rf_payload_size}-byte Packed) | 2x HC-SR04 ({C.timing.ultrasonic_pingpong_ms} ms Ping-Pong) "
            f"+ 2x SG90 + 2x LM393 ({C.odometry.enc_slots_per_rev} slots/rev)"
        ),
        size=11.6,
        color=NOTE,
    )

    # Left Node: Glove Transmitter
    svg.band(28, 82, 650, 848, "1. WEARABLE GLOVE TRANSMITTER NODE (3xAA 4.5V -> STM32 5V -> 3.3V LDO)", "#2563eb")

    svg.card(
        52,
        126,
        290,
        158,
        "MPU-6050 6-DoF IMU (GY-521)",
        "I2C1: PB6 (SCL) / PB7 (SDA) @ 400 kHz",
        [
            f"100 Hz ({C.timing.imu_sample_period_ms} ms) 14-byte burst reads",
            f"Stillness-gated {C.timing.glove_calib_duration_ms} ms Tare + gyro bias",
            "Runtime re-tare via Speed+/- 1 s hold",
            "Single-precision float atan2f() pitch/roll",
        ],
        "#7c3aed",
        tag="mpu6050.c",
    )

    svg.card(
        364,
        126,
        290,
        158,
        "3x Fixed-Duty Tactile Buttons",
        f"INPUT_PULLUP + {C.timing.btn_debounce_ms} ms Software Debounce",
        [
            "PB12 (Mode): cycles Mode 1->2->3->4->1",
            f"PB13 (Speed +): +{C.control.cruise_speed_step_pct}% in Mode 1 only",
            f"PB14 (Speed -): -{C.control.cruise_speed_step_pct}% in Mode 1 only",
            "Speed buttons locked out in Modes 2, 3, 4",
        ],
        "#7c3aed",
        tag="glove_app.c",
    )

    svg.card(
        52,
        344,
        602,
        214,
        "STM32F103C8T6 Blue Pill (Glove Controller — 72 MHz Cortex-M3)",
        "Non-Blocking HAL_GetTick() Scheduler | Zero HAL_Delay() | Zero double Promotions",
        [
            f"100 Hz Adaptive-R Kalman (Q={C.filters.kf_imu_q_angle}, R={C.filters.kf_imu_r_measure}, 25x R on |a|-1g > {C.filters.kf_imu_accel_gate_g}g)",
            "Independent boot + IMU fault guard (blocks TX if MPU-6050 fails)",
            f"Packs {C.modes.rf_payload_size}-byte RfControlPacket_t (0xA5, seq, mode, cruise%, 0.1 deg, CRC-8)",
            f"Transmits deterministically at {1000 // C.timing.rf_tx_period_ms} Hz ({C.timing.rf_tx_period_ms} ms period) over SPI1",
            "Compiled & unit-tested natively under gcc -std=c99 -Wdouble-promotion -Werror",
        ],
        "#0e7490",
        tag="stm32/glove/ + common/",
    )

    svg.card(
        96,
        626,
        514,
        166,
        "nRF24L01+ 2.4 GHz Transceiver (TX — PCB Antenna)",
        "SPI1: PA4 (CSN), PA5 (SCK), PA6 (MISO), PA7 (MOSI) | PB1 (CE)",
        [
            f"RF Channel {C.modes.rf_channel} (2.476 GHz), 1 Mbps data rate, hardware 16-bit CRC + Auto-ACK",
            "3.3V supply decoupled right at header with 10 uF electrolytic // 100 nF ceramic",
            "Zero dynamic allocation; fixed 11-byte hardware payload width",
        ],
        "#ea580c",
        tag="nrf24l01.c",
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
    svg.arrow([(197, 284), (197, 344)], "#7c3aed", label="I2C1 100 Hz", label_at=(197, 314))
    svg.arrow([(509, 284), (509, 344)], "#7c3aed", label="GPIO EXTI/Poll", label_at=(509, 314))
    svg.arrow([(353, 558), (353, 626)], "#ea580c", label="SPI1 50 Hz TX", label_at=(353, 592))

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
        "All 5V Signals Strictly on STM32 5V-Tolerant (FT) Pins",
        [
            "Front ECHO: PB8 (TIM4_CH3 FT) | TRIG: PB5",
            "Rear ECHO: PB9 (TIM4_CH4 FT) | TRIG: PB4 (SWD-Only)",
            f"{C.timing.ultrasonic_pingpong_ms} ms ping-pong + {C.filters.us_echo_timeout_ms} ms echo timeout unstick",
            "Front SG90: PB0 (TIM3_CH3) | Rear SG90: PB1 (TIM3_CH4)",
            f"2x LM393: PB10/PB11 (32-bit TIM4 us, {C.odometry.enc_min_pulse_interval_us} us glitch filter)",
        ],
        "#7c3aed",
        tag="ultrasonic + odometry",
    )

    svg.card(
        1174,
        126,
        354,
        192,
        "OLED Cockpit, Park Alert & Safety Lights",
        f"Time-Sliced I2C1 SSD1306 ({1000 // C.timing.oled_refresh_period_ms} Hz, 1 page / 10 ms)",
        [
            "OLED 128x64: PB6 (SCL) / PB7 (SDA) non-blocking flush",
            "Live HUD: Mode, ARM?, ON/ARK cm, Speed cm/s, Failsafe",
            f"Park LEDs: PB15 (G>{C.control.park_led_green_cm:.0f}cm), PA8 (Y), PA9 (R<{C.control.park_led_yellow_cm:.0f}cm)",
            "Brake: PA10 (2x Red) | Reverse: PA11 (1x White)",
            "Active Buzzer: PA12 (distance-modulated park/failsafe)",
        ],
        "#7c3aed",
        tag="oled_ssd1306.c",
    )

    svg.card(
        788,
        366,
        740,
        214,
        "STM32F103C8T6 Blue Pill (Vehicle Controller — 72 MHz Cortex-M3)",
        "100 Hz Control Loop | SWD-Only (__HAL_AFIO_REMAP_SWJ_NOJTAG) | SSOT config.h",
        [
            f"Median-5 + white-accel 1D Kalman (front & rear, {C.filters.us_min_valid_cm:.0f}..{C.filters.us_max_valid_cm:.0f} cm) + servo reset",
            f"Lookahead PD ADAS ({C.control.adas_engage_dist_cm:.0f} cm, Kp={C.control.adas_kp:.2f}, Kd={C.control.adas_kd:.2f}, <= {C.control.adas_critical_dist_cm:.0f}+{C.control.adas_hysteresis_cm:.0f} cm short-brake)",
            f"LM393 M/T (1/T) speed + PI straight sync (Kp={C.odometry.enc_sync_kp:.2f}, Ki={C.odometry.enc_sync_ki:.2f}) + dual-health guard",
            f"4 Modes: Cruise (0% steer-lock), Joystick, Auto (<= {C.modes.auto_obstacle_stop_cm:.0f} cm, 90/180 deg), Park (>= {C.modes.park_min_gap_cm:.0f} cm)",
            f"Soft-knee [0.01..0.08] PWM, emergency slew bypass, neutral re-arming, {C.timing.failsafe_timeout_ms} ms RF watchdog",
        ],
        "#0e7490",
        tag="stm32/vehicle/ + common/",
    )

    svg.card(
        788,
        626,
        340,
        166,
        "nRF24L01+ & YL-105 Adapter (RX)",
        "SPI1: PA4..PA7 | PB3 (CE, 5V FT)",
        [
            "YL-105 onboard 5V -> 3.3V clean LDO power",
            "Verifies 0xA5, CRC-8 & RF_FLAG_CALIBRATED",
            "Drains RX FIFO to latest packet; resets 500 ms timer",
        ],
        "#ea580c",
        tag="rf_protocol.h",
    )

    svg.card(
        1150,
        626,
        378,
        166,
        "Dual H-Bridge Driver & 4x TT Gearmotors",
        "TIM2 PWM: PA0 (Left) / PA1 (Right) @ 0..999",
        [
            "Direction pins: PA2/PA3 (L), PB12/PB13 (R), STBY PB14",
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
            "14 automated pytest suites verify SSOT parity, Adaptive-R IMU, M/T odometry, lookahead ADAS, CRC-8, and FSM",
        ],
        "#0f766e",
        tag="tests/{control,firmware,platform}/",
    )

    # Arrows inside Vehicle
    svg.arrow([(971, 318), (971, 366)], "#7c3aed", label="TIM4 + EXTI", label_at=(971, 342))
    svg.arrow([(1351, 366), (1351, 318)], "#7c3aed", label="I2C1 + GPIO", label_at=(1351, 342))
    svg.arrow([(958, 626), (958, 580)], "#ea580c", label="SPI1 RX", label_at=(958, 603))
    svg.arrow([(1339, 580), (1339, 626)], "#15803d", label="TIM2 PWM + Dir", label_at=(1339, 603))

    # Wireless RF bridge across nodes
    svg.arrow(
        [(610, 709), (788, 709)],
        "#dc2626",
        width=2.6,
        dash="8 5",
        label="2.4 GHz RF (11 B)",
        label_at=(699, 686),
    )
    svg.text(699, 730, "50 Hz | Auto-ACK", size=9.5, color=DEEP_ACCENTS["#dc2626"], weight="bold", anchor="middle")
    svg.text(699, 745, "CRC16 + CRC-8", size=9.2, color=NOTE, anchor="middle")

    svg.save(ASSETS / "smart_4wd_vehicle_architecture.svg")


def build_state_flowchart() -> None:
    C = CONFIG
    svg = SVG(1480, 920)

    svg.text(
        40,
        36,
        "Glove-Controlled Smart Autonomous 4WD Vehicle - State Machine & Control Flow (v1.3)",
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
        f"Non-Blocking Stepwise Hardware Check ({C.timing.selftest_step_ms} ms/step)",
        [
            "Init SPI1, I2C1, TIM2/3/4, EXTI10/11 & SWD-Only",
            "Sequential Front SG90 (0->180->90) then Rear SG90",
            "Halves peak 5V Buck inrush current at startup",
            "Verifies park LEDs, brake/reverse LEDs & buzzer",
            "Motor outputs remain strictly disabled (PWM = 0)",
        ],
        "#b45309",
        tag="vehicle_app.c",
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
            f"Triggered if > {C.timing.failsafe_timeout_ms} ms elapses without valid RF packet",
            "Immediate Short-Brake (PWM = 0) + armed latch cleared",
            "Activates 2x Red brake LEDs (PA10) & periodic buzzer",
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
        "2. SYS_RUNNING — 100 Hz CLOSED-LOOP CONTROL & 4 OPERATING MODES (Mode Button PB12 Cycles 1 -> 2 -> 3 -> 4 -> 1)",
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
            f"0% locks steer; PB13/14 step +/-{C.control.cruise_speed_step_pct}% (0..{C.control.cruise_max_speed_pct}%)",
            f"Glove Roll (+/-{C.control.deadzone_roll_deg:.0f} deg DZ) steers smoothly",
            "LM393 dual-healthy PI straight PWM sync",
            f"Front PD ADAS engages < {C.control.adas_engage_dist_cm:.0f} cm",
            f"Hard forward block <= {C.control.adas_critical_dist_cm:.0f} cm (+{C.control.adas_hysteresis_cm:.0f} cm hyst)",
            "Emergency brake bypasses slew + Short-Brake",
            "Rear brake LEDs hold 300 ms on stop",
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
        "Arcade Joystick | Speed +/- Disabled",
        [
            f"Pitch: forward/reverse (+/-{C.control.deadzone_pitch_deg:.0f} deg DZ)",
            "Roll: desat-preserved differential turn",
            f"Cubic Expo ({C.control.expo_factor:.2f}) + soft-knee PWM map",
            "Bidirectional Lookahead PD ADAS",
            f"Reverse blocked <= {C.control.adas_critical_dist_cm:.0f} cm (+{C.control.adas_hysteresis_cm:.0f} cm hyst)",
            "White reverse LED + dynamic rear beep",
            "Park LEDs switch to rear clearance in R",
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
        "Stop-Look-Turn | Speed +/- Disabled",
        [
            f"Cruises at {C.modes.auto_cruise_speed_pct}% with PD ADAS slowdown & PI sync",
            f"Brakes when front <= {C.modes.auto_obstacle_stop_cm:.0f} cm",
            f"SG90 scans R ({C.modes.auto_servo_settle_ms} ms) & L ({C.modes.auto_servo_sweep180_ms} ms) + reset",
            f"Encoder heading turns {C.modes.auto_turn_target_deg:.0f} deg to open side",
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
        "Encoder Gap + Dual-Radar Protection",
        [
            f"Front SG90 turns right ({C.modes.servo_angle_right_deg} deg) to scan curb",
            f"Verifies wall <= {C.modes.park_side_wall_max_cm:.0f} cm, then gap >= {C.modes.park_gap_min_depth_cm:.0f} cm",
            f"LM393 measures >= {C.modes.park_min_gap_cm:.0f} cm (3 cm hysteresis)",
            f"Pre-aims rear SG90; T1 {C.modes.park_turn_target_deg:.0f} deg curve (no sync)",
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
        "Applied Before Writing TIM2 CCR1 / CCR2 Hardware PWM Registers",
        [
            (
                f"Slew limiter ({C.control.pwm_slew_rate_per_sec:.0f} PWM/s) on cruise; bypassed on emergency Short-Brake | "
                f"Soft-knee + [{C.control.min_pwm}..{C.control.max_pwm}] PWM protects 6V TT motors on 3S LiPo"
            ),
            (
                f"{C.timing.ultrasonic_pingpong_ms} ms Ping-Pong HC-SR04 -> Median-5 + open-space unstick -> white-accel 1D Kalman -> Lookahead PD ADAS | "
                f"Time-sliced {1000 // C.timing.oled_refresh_period_ms} Hz OLED (1 page/10 ms)"
            ),
        ],
        "#0e7490",
    )

    # Transitions between top lifecycle and SYS_RUNNING
    svg.arrow([(726, 300), (726, 396)], "#15803d", width=2.4, label="First Valid RF Packet", label_at=(726, 348))
    svg.arrow(
        [(1130, 396), (1130, 300)],
        "#dc2626",
        width=2.4,
        label=f"> {C.timing.failsafe_timeout_ms} ms No RF",
        label_at=(1130, 348),
    )
    svg.arrow(
        [(1310, 300), (1310, 396)],
        "#15803d",
        width=2.2,
        dash="6 4",
        label="RF Link Restored",
        label_at=(1310, 348),
    )

    svg.save(ASSETS / "smart_4wd_vehicle_flowchart.svg")


def build_power_architecture() -> None:
    C = CONFIG
    svg = SVG(1480, 760)

    svg.text(
        40,
        36,
        "Glove-Controlled Smart Autonomous 4WD Vehicle - Power Distribution & Star Grounding (v1.3)",
        size=21,
        color=INK,
        weight="bold",
    )
    svg.text(
        40,
        59,
        f"Isolated High-Current Motor Rail (3S LiPo {C.control.battery_nominal_v:.1f}V/{C.control.battery_max_v:.1f}V) vs. Regulated 5V Buck Logic/Servo Rail | Common Star GND | 5V FT Protection",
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
            "STM32 5V pin -> 3.3V LDO -> OLED",
            "2x SG90 Servos (Front + Rear)",
            "2x HC-SR04 Sensors (5V Vcc)",
            "2x LM393 Optical Encoders",
            "YL-105 Adapter -> 3.3V nRF24L01+",
            "Active 5V Buzzer & Park LEDs",
            "Sequential dual-servo boot test",
            "Halves peak 5V Buck inrush load",
            "ECHO/EXTI strictly on 5V FT pins",
            "PB8, PB9, PB10, PB11, PB3 = FT",
        ],
        "#15803d",
        tag="Zero 3.3V Overvoltage",
    )

    svg.card(
        52,
        554,
        838,
        148,
        "VEHICLE COMMON STAR GROUND BUS (Perfboard Copper Rail)",
        "Single-Point Low-Impedance Reference Eliminating Ground Loops & Reset Brownouts",
        [
            "Ties Battery (-), Motor Driver GND, 5V Buck GND, STM32 GND, 2x SG90 GND, 2x HC-SR04 GND, 2x LM393 GND, YL-105 GND, OLED & LEDs",
            "High-current motor return paths routed separately to the star node away from I2C1 / SPI1 signal ground",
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
    svg.band(944, 84, 508, 646, "2. GLOVE POWER DOMAIN (3xAA Alkaline 4.5V)", "#7c3aed")

    svg.card(
        984,
        130,
        428,
        112,
        "3xAA Alkaline Battery Pack (4.5V)",
        "Wearable Wrist Enclosure",
        [
            "Red (+) wired through physical ON/OFF toggle switch",
            "Low-weight pack sufficient for < 120 mA glove draw",
        ],
        "#dc2626",
    )

    svg.card(
        984,
        286,
        428,
        112,
        "STM32F103C8T6 Blue Pill (5V Input -> 3.3V LDO)",
        "Onboard RT9193 / AMS1117 3.3V Regulator",
        [
            "Regulates 4.5V battery input cleanly to 3.3V logic rail",
            "Drives Cortex-M3 core, PC13 LED & SPI1/I2C1 peripherals",
        ],
        "#0ea5e9",
    )

    svg.card(
        970,
        444,
        214,
        124,
        "nRF24L01+ (3.3V)",
        "Local RF Decoupling",
        [
            "3.3V Vcc from STM32 LDO",
            "10 uF // 100 nF at pins",
            "Prevents TX droop resets",
        ],
        "#ea580c",
    )

    svg.card(
        1206,
        444,
        220,
        124,
        "MPU-6050 (GY-521)",
        "I2C1 400 kHz Sensor",
        [
            "Powered via 3.3V / 4.5V",
            "Onboard GY-521 LDO",
            "PB6 (SCL) / PB7 (SDA)",
        ],
        "#7c3aed",
    )

    svg.card(
        970,
        604,
        456,
        98,
        "GLOVE COMMON GND BUS (Perfboard)",
        "Shared Reference for Battery (-), STM32, nRF24, MPU-6050 & 3x Buttons",
        [
            "PB12 / PB13 / PB14 tactile buttons pull directly to common GND",
        ],
        "#64748b",
    )

    # Glove arrows
    svg.arrow([(1198, 242), (1198, 286)], "#dc2626", width=2.2, label="4.5V", label_at=(1198, 264))
    svg.arrow([(1130, 398), (1077, 444)], "#0ea5e9", width=2.0, label="3.3V", label_at=(1084, 418))
    svg.arrow([(1266, 398), (1316, 444)], "#0ea5e9", width=2.0, label="3.3V", label_at=(1312, 418))
    svg.arrow([(1077, 568), (1077, 604)], "#64748b", width=1.6, dash="5 4")
    svg.arrow([(1316, 568), (1316, 604)], "#64748b", width=1.6, dash="5 4")

    svg.save(ASSETS / "smart_4wd_vehicle_power.svg")


def main() -> None:
    build_system_architecture()
    build_state_flowchart()
    build_power_architecture()


if __name__ == "__main__":
    main()
