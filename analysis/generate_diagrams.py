#!/usr/bin/env python3
"""
================================================================================
MODUL: TEZ TIPI VEKTOREL SVG MIMARI VE AKIS DIYAGRAMI URETECİ
================================================================================
Iki Tekerlekli Denge Robotu icin canli `CONFIG` ve LQI parametrelerinden
`turret-multimission` yayin stiliyle uyumlu Ingilizce vektorel SVG diyagramlarini
otomatik olarak yeniden uretir:
- docs/assets/self_balancing_robot_architecture.svg
- docs/assets/self_balancing_robot_flowchart.svg
================================================================================
"""

from __future__ import annotations

from html import escape
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from self_balancing_robot import CONFIG  # noqa: E402

ASSETS = ROOT / "docs" / "assets"
LQI_JSON = ROOT / "analysis" / "controllers" / "lqi" / "lqi_gains.json"
FONT = "Arial, Helvetica, Segoe UI, sans-serif"

INK = "#0F172A"
MUTED = "#334155"
NOTE = "#64748B"
BG = "#FFFFFF"

LIGHT_BAND_FILLS = {
    "#7c3aed": "#F5F3FF",  # Soft violet (Sensing / Actuation)
    "#2563eb": "#EFF6FF",  # Soft blue (Comms / Processing)
    "#1d4ed8": "#EFF6FF",
    "#0ea5e9": "#F0F9FF",  # Soft sky (Init / Fusion)
    "#0e7490": "#ECFEFF",  # Soft cyan (Embedded ESP32)
    "#0891b2": "#ECFEFF",
    "#0f766e": "#F0FDFA",  # Soft teal (Digital Twin / Verification)
    "#15803d": "#F0FDF4",  # Soft emerald (Start / Healthy)
    "#b45309": "#FFFBEB",  # Soft amber (Control / Safety check)
    "#ea580c": "#FFF7ED",  # Soft orange (Power / Drive)
    "#c2410c": "#FFF7ED",
    "#dc2626": "#FEF2F2",  # Soft crimson (E-Stop / Fault)
    "#64748b": "#F8FAFC",  # Soft slate (Mode routing)
}

DEEP_ACCENTS = {
    "#7c3aed": "#5B21B6",
    "#8b5cf6": "#5B21B6",
    "#2563eb": "#1B4F72",
    "#1d4ed8": "#1B4F72",
    "#3b82f6": "#1B4F72",
    "#0ea5e9": "#0369A1",
    "#0e7490": "#0E7490",
    "#0891b2": "#0E7490",
    "#06b6d4": "#0E7490",
    "#0f766e": "#0F766E",
    "#10b981": "#0F766E",
    "#15803d": "#15803D",
    "#16a34a": "#15803D",
    "#b45309": "#B45309",
    "#f59e0b": "#B45309",
    "#ea580c": "#C2410C",
    "#c2410c": "#C2410C",
    "#f97316": "#C2410C",
    "#dc2626": "#B91C1C",
    "#ef4444": "#B91C1C",
    "#64748b": "#475569",
}

BORDER_ACCENTS = {
    "#7c3aed": "#A78BFA",
    "#2563eb": "#93C5FD",
    "#1d4ed8": "#93C5FD",
    "#0ea5e9": "#7DD3FC",
    "#0e7490": "#67E8F9",
    "#0891b2": "#67E8F9",
    "#0f766e": "#5EEAD4",
    "#15803d": "#86EFAC",
    "#b45309": "#FCD34D",
    "#ea580c": "#FDBA74",
    "#c2410c": "#FDBA74",
    "#dc2626": "#FCA5A5",
    "#64748b": "#CBD5E1",
}


def _load_lqi() -> dict:
    try:
        return json.loads(LQI_JSON.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {
            "k_x": 10.6835,
            "k_v": 19.9004,
            "k_theta": 50.3282,
            "k_theta_dot": 2.6055,
            "k_i": 2.5043,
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
        width = max(52, len(label) * 6.5 + 18)
        border_color = DEEP_ACCENTS.get(color, color)
        self.rect(x - width / 2, y - 10, width, 20, "#FFFFFF", border_color, rx=5, sw=1.1)
        self.text(x, y + 3.6, label, size=9.5, color=border_color, weight="bold", anchor="middle")

    def card(self, x, y, w, h, title, subtitle, bullets, accent, fill=None, tag=None):
        card_fill = fill if fill is not None else "#FFFFFF"
        border_color = BORDER_ACCENTS.get(accent, "#CBD5E1")
        accent_bar = DEEP_ACCENTS.get(accent, accent)
        self.rect(x, y, w, h, card_fill, border_color, rx=10, sw=1.3)
        self.rect(x, y, 5, h, accent_bar, "none", rx=2.5, sw=0)
        self.text(x + 16, y + 25, title, size=13.5, color=INK, weight="bold")
        if subtitle:
            self.text(x + 16, y + 44, subtitle, size=10.5, color=accent_bar, weight="bold")
        start = y + 64 if subtitle else y + 48
        for index, bullet in enumerate(bullets):
            self.text(x + 16, start + index * 17, f"- {bullet}", size=10.8, color=MUTED)
        if tag:
            self.text(x + w - 14, y + h - 10, tag, size=9, color=NOTE, anchor="end")

    def band(self, x, y, w, h, title, color, fill=None):
        band_fill = fill if fill is not None else LIGHT_BAND_FILLS.get(color, "#F8FAFC")
        border_color = BORDER_ACCENTS.get(color, "#CBD5E1")
        title_color = DEEP_ACCENTS.get(color, color)
        self.rect(x, y, w, h, band_fill, border_color, rx=14, sw=1.2, dash="6 4")
        self.text(x + 18, y + 26, title, size=12.5, color=title_color, weight="bold")

    def diamond(self, cx, cy, w, h, lines, fill, stroke):
        border_color = DEEP_ACCENTS.get(stroke, stroke)
        light_fill = LIGHT_BAND_FILLS.get(stroke, fill)
        points = f"{cx},{cy - h / 2} {cx + w / 2},{cy} {cx},{cy + h / 2} {cx - w / 2},{cy}"
        self.add(f'<polygon points="{points}" fill="{light_fill}" stroke="{border_color}" stroke-width="1.6"/>')
        start_y = cy - (len(lines) - 1) * 9
        self.lines(cx, start_y, lines, size=11.5, color=INK, leading=18, weight="bold", anchor="middle")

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
    L = _load_lqi()
    svg = SVG(1600, 1140)

    svg.text(40, 34, "Self-Balancing Medicine Carrier Robot - System Architecture (v3.0)", size=21, color=INK, weight="bold")
    svg.text(
        40,
        57,
        "4-Deck 150x100 mm Dekota Chassis (1100 g / 2.5 cm) | ESP32 FreeRTOS (100 Hz) | PID (#164) & LQI (#111) + DOB (#115) | WebPanel/WS + ESP-NOW",
        size=11.8,
        color=NOTE,
    )

    # Layer 1: Power Distribution and Protection
    svg.band(28, 78, 1544, 198, "1. POWER DISTRIBUTION AND PROTECTION LAYER (Deck 2 - Power Deck & Conduit Riser)", "#ea580c")
    svg.card(
        48, 112, 480, 146,
        "3S 18650 Li-Ion / 12 V Bench Supply",
        "11.1-12.6 V, 2000 mAh, 10 A BMS | XT60",
        [
            "3 A fast-blow glass fuse + KCD11 rocker switch",
            "Field balance load (~1.0 A): ~1.5-2.0 h runtime",
            "Bench PID & sensor testing: 12 V 3-5 A DC adapter",
        ],
        "#ea580c",
        tag="Power Deck (Deck 2)",
    )
    svg.card(
        560, 112, 480, 146,
        "XL4016 8 A Step-Down & 3.3 V LDO",
        "Dual Regulated Logic Rails (5.0 V / 3.3 V)",
        [
            "XL4016 buck converter: 12 V -> 5.0 V to ESP32 VIN",
            "ESP32 LDO 3.3 V: MPU-6050, encoders, TSOP2238 VS",
            "3.3 V mandatory for input-only GPIO 34-39 pins",
        ],
        "#ea580c",
        tag="Voltage Regulation",
    )
    svg.card(
        1072, 112, 482, 146,
        "2x WAGO 221-415 & 36x12 mm Conduit Riser",
        "Star-Point GND & Structural Box-Truss",
        [
            "2x 5-way lever WAGO (+12V, Main GND) + Pertinaks 3.3V/GND rails",
            "36x12 mm internal vertical cable shaft across Decks 1-3",
            "4x M4 rods (8 mm inset) & 3 cm Deck 1 motor VM bus",
        ],
        "#ea580c",
        tag="Chassis & Wiring",
    )
    svg.arrow([(528, 185), (560, 185)], "#ea580c", label="12 V", label_at=(544, 168))
    svg.arrow([(1040, 185), (1072, 185)], "#ea580c", label="rails", label_at=(1056, 168))

    # Layer 2: Processing, Control and Teleoperation
    svg.band(28, 304, 1544, 274, "2. PROCESSING, CONTROL AND TELEOPERATION LAYER (Deck 3 - Bare ESP32 DevKit V1)", "#0e7490")
    svg.card(
        48, 340, 690, 218,
        "ESP32 Core 0 - Teleoperation & Telemetry (20 Hz)",
        "Wi-Fi WebPanel (:80) + WsBridge (:81) + ESP-NOW + Serial",
        [
            "Wi-Fi SoftAP/STA WebPanel (:80) + NVS + 50 Hz RAM CSV + WsBridge (:81)",
            "ESP-NOW 2.4 GHz (1-2 ms): 8-byte GlovePacket_t (XOR + seq dedup)",
            "Serial bridge: W/S/A/D/Space/H/R/E/T + [M]/[O] | 500 ms cmd timeout",
            f"EMA ramp: vel alpha={C.control.cmd_vel_alpha:.2f}, turn alpha={C.control.cmd_turn_alpha:.2f} | VBAT ADC (GPIO 32)",
            "Deck 4 Status LED control (DOCKED = ON, ESTOP = 5 Hz) & Plotter CSV",
        ],
        "#2563eb",
        tag="robot_comm / web_panel / ws_bridge",
    )
    svg.card(
        862, 340, 692, 218,
        "ESP32 Core 1 - Deterministic Stabilization & Homing (100 Hz / 10 ms)",
        "Real-Time Control Priority | FreeRTOS Core 1",
        [
            f"2-State Kalman (#97, capped innov) + arm comp (h={C.fusion.imu_height_m:.3f} m)",
            f"Cascade PID (#164): Kp={C.control.kp_volt:.2f}, Kd={C.control.kd_volt:.2f}, Ki_trim={C.control.ki_vel_trim:.4f} <-> [M]",
            f"5-State LQI (#111): kx={L['k_x']:.2f}, kv={L['k_v']:.2f}, kth={L['k_theta']:.2f}, ki={L['k_i']:.2f}",
            f"Optional Momentum DOB (#115, Default: OFF, [O]): w={C.control.dob_omega:.3f}, wQ={C.control.dob_q_omega:.2f}",
            f"85% Back-EMF FF + PI Turn (#38: Kp={C.control.kp_turn:.2f}, Ki={C.control.ki_turn:.2f}) | {C.mechanics.fall_limit_deg:.1f} deg E-Stop",
        ],
        "#0e7490",
        tag="pid / lqi / dob / main.cpp",
    )
    svg.arrow([(738, 449), (862, 449)], "#0e7490", label="portMUX", label_at=(800, 430), both=True)

    # Power -> Processing arrows
    svg.arrow([(800, 276), (800, 304)], "#ea580c", label="5 V VIN + 3.3 V", label_at=(800, 290))
    # 12V Motor VM bypass path on right
    svg.arrow([(1554, 185), (1584, 185), (1584, 710), (1572, 710)], "#ea580c")
    svg.badge(1524, 594, "12 V Motor VM (3 A Fuse)", "#ea580c")

    # Layer 3: Sensing, Actuation and Payload Subsystems
    svg.band(28, 608, 1544, 246, "3. SENSING, ACTUATION AND PAYLOAD SUBSYSTEMS (Decks 1, 3 & 4)", "#7c3aed")
    svg.card(
        48, 644, 362, 190,
        "TB6612FNG + 2x JGB37-520",
        "Deck 1 Center (3 cm Short PWM Lines)",
        [
            "20 kHz 10-bit LEDC PWM (GPIO 4, 14)",
            "STBY GPIO 25 | 1.2 A cont. / 3.2 A peak",
            f"{C.motor.gear_ratio:.0f}:1 metal gearbox + {C.mechanics.wheel_radius*2000:.0f} mm wheels",
            f"{C.mechanics.track_width*1000:.0f} mm track (2.5 mm side clearance)",
        ],
        "#dc2626",
        tag="motor_driver.cpp",
    )
    svg.card(
        430, 644, 362, 190,
        "4x Encoders + MPU-6050",
        "Odometry & Inertial Measurement",
        [
            "4x quadrature CHANGE ISR: 1320 PPR",
            "GPIO 34/35 (Left), GPIO 36/39 (Right)",
            "MPU-6050 at center (X=0, Y=0 mm)",
            "400 kHz I2C (SDA 21, SCL 22), 300-cal",
        ],
        "#7c3aed",
        tag="encoder_reader / mpu6050",
    )
    svg.card(
        812, 644, 362, 190,
        "2x TSOP2238 + TCRT5000",
        "Sensor-Only Optical Homing (Module C)",
        [
            f"2x TSOP2238 (GPIO 18/33, {C.homing.receiver_spacing_m*1000:.0f} mm span)",
            "Pulse-pair 2x600 us: Left 1.2 ms / Right 2.4 ms",
            "TCRT5000 (GPIO 13 DO, active LOW)",
            "2.5 cm contactless lock (no bumper switch)",
        ],
        "#b45309",
        tag="ir_homing.cpp",
    )
    svg.card(
        1194, 644, 360, 190,
        "Deck 4 Payload & Dock Station",
        "Medicine Holster & 38 kHz Beacon",
        [
            "80x26 mm Aspirin cassette pocket",
            "Status / Charging LED (GPIO 2, 5 mm)",
            "Dock: 2x 38 kHz IR LEDs (Z = 168 mm)",
            "28 mm matte-black septum + 2x 15x6 pads",
        ],
        "#7c3aed",
        tag="Deck 4 & Dock",
    )

    # Processing <-> Subsystems arrows
    svg.arrow([(229, 578), (229, 644)], "#dc2626", label="PWM + STBY", label_at=(229, 594))
    svg.arrow([(611, 644), (611, 578)], "#7c3aed", label="I2C + Encoders", label_at=(611, 594))
    svg.arrow([(993, 644), (993, 578)], "#b45309", label="IR ISR + TCRT", label_at=(993, 594))
    svg.arrow([(1374, 578), (1374, 644)], "#7c3aed", label="Status LED", label_at=(1374, 594))

    # Layer 4: Webots R2025a Digital Twin, Optuna TPE & CI Verification
    svg.band(28, 882, 1544, 194, "4. WEBOTS R2025a DIGITAL TWIN, OPTUNA TPE AND VERIFICATION ECOSYSTEM", "#0f766e")
    svg.card(
        48, 918, 480, 138,
        "Python SSOT Core Package",
        "self_balancing_robot/ (Webots-Independent)",
        [
            "config.py, pid_controller.py, lqi_controller.py",
            "disturbance_observer.py, sensor_fusion.py, ir_homing.py",
            "dc_motor_model.py, hardware_plant.py, telemetry.py",
        ],
        "#0f766e",
        tag="self_balancing_robot/",
    )
    svg.card(
        560, 918, 480, 138,
        "Unified Optuna TPE Suite",
        "optimize_controllers.py (Parallel Webots <extern>)",
        [
            "Targets: pid, lqi, dob, fusion, turning, homing (30*d)",
            "v3.0 Optuna PID (#164), LQI (#111) & Fusion (#97)",
            "Shared Momentum DOB (#115), Turning (#38) & Homing (#19)",
        ],
        "#0f766e",
        tag="analysis/controllers/",
    )
    svg.card(
        1072, 918, 482, 138,
        "Regression & Thesis Figures",
        "Pytest + C++ Parity + PlatformIO CI + 300 DPI",
        [
            "119 tests (113 unit/parity + 6 Webots)",
            "GitHub Actions CI (Python 3.10-3.13 + Ruff + PIO)",
            "15 Python + 9 MATLAB 300 DPI thesis-style figures",
        ],
        "#0f766e",
        tag="tests/ & analysis/",
    )
    svg.arrow([(528, 987), (560, 987)], "#0f766e", both=True)
    svg.arrow([(1040, 987), (1072, 987)], "#0f766e", both=True)
    svg.arrow([(800, 854), (800, 882)], "#0f766e", label="Digital Twin Parity", label_at=(800, 868), both=True)

    svg.text(
        40,
        1112,
        "Note: All numerical parameters are sourced directly from self_balancing_robot/config.py (CONFIG) and analysis/controllers/lqi/lqi_gains.json.",
        size=10.5,
        color=NOTE,
    )
    svg.save(ASSETS / "self_balancing_robot_architecture.svg")


def build_state_flowchart() -> None:
    C = CONFIG
    L = _load_lqi()
    svg = SVG(1440, 1140)

    svg.text(40, 36, "Self-Balancing Medicine Carrier Robot - State Flow and Control Loop (v3.0)", size=21, color=INK, weight="bold")
    svg.text(
        40,
        58,
        "Closed-loop 100 Hz balance stabilization, live [M] PID/LQI & [O] DOB switching, 36.0 deg latched E-Stop, and 5-state 38 kHz IR docking",
        size=11.8,
        color=NOTE,
    )

    # Core 0 Side Panel (Left)
    svg.card(
        34, 240, 266, 256,
        "CORE 0 - COMMS (20 Hz)",
        "Teleoperation & Telemetry",
        [
            "ESP-NOW 2.4 GHz (1-2 ms)",
            "XOR + sequence validation",
            "USB Serial & Webots keys:",
            "W/S/A/D/Space/H",
            "[M] PID <-> LQI | [O] DOB",
            "HTTP WebPanel :80 / WS :81",
            "[E] E-Stop | [R] Reset",
            "500 ms cmd timeout guard",
            "portMUX 20 Hz HUD & CSV",
        ],
        "#2563eb",
        tag="robot_comm.cpp",
    )

    # 1. Start & Initialization
    svg.rect(470, 86, 500, 44, "#ECFDF5", "#15803D", rx=22, sw=1.5)
    svg.text(720, 113, "START: Power-On & Hardware Initialization (setup)", size=12.5, color="#065F46", weight="bold", anchor="middle")

    svg.card(
        410, 150, 620, 102,
        "1. Hardware Init & Gyro Zero Calibration",
        "ESP32 240 MHz | TB6612 Disabled (STBY = LOW)",
        [
            "Upright enable lock: |Pitch| < 10.0 deg required before arming",
            "MPU-6050 300-sample gyro bias zeroing + 4x 1320 PPR quadrature ISR",
            "Initialize 2x TSOP2238 pulse-width ISR + TCRT5000 (2.5 cm DO)",
        ],
        "#15803d",
        tag="main.cpp",
    )

    # 2. Sensor Fusion
    svg.card(
        410, 276, 620, 96,
        "2. Sensor Fusion & Wheel Odometry (Core 1 - 100 Hz / 10 ms)",
        "2-State Kalman [pitch, gyro_bias] + Tangential Arm Compensation",
        [
            f"Q_angle={C.fusion.kf_q_angle:.1e}, Q_bias={C.fusion.kf_q_bias:.1e}, R_accel={C.fusion.kf_r_accel:.3f}, h={C.fusion.imu_height_m:.3f} m",
            "Adaptive Cauchy innovation gate + M/T low-speed velocity estimator (< 80 ms)",
        ],
        "#0ea5e9",
        tag="sensor_fusion.py",
    )

    # 3. Safety Decision Diamond
    svg.diamond(
        720, 446, 360, 102,
        ["3. Safety Check:", f"|Pitch| > {C.mechanics.fall_limit_deg:.1f} deg or E-Stop?"],
        "#FFFBEB",
        "#b45309",
    )

    # E-Stop Card (Right)
    svg.card(
        1096, 386, 310, 120,
        "MODE_ESTOP (LATCHED)",
        "Hardware Torque Cutoff",
        [
            "Motors 0 V (STBY = LOW)",
            "Status LED 5 Hz fast blink",
            "Remains latched upright until [R]",
        ],
        "#dc2626",
        tag="Fall Protection",
    )

    # 4. Control Hub (Center)
    svg.band(350, 524, 740, 204, "4. CONTROL HUB & LIVE SELECTION (100 Hz Voltage Control)", "#2563eb")
    svg.card(
        370, 562, 316, 94,
        "Cascade Voltage PID (Default)",
        f"Optuna TPE #164 (Kp={C.control.kp_volt:.2f}, Kd={C.control.kd_volt:.2f})",
        [
            f"Hysteresis Hold PI + Trim (Ki_trim={C.control.ki_vel_trim:.4f})",
        ],
        "#2563eb",
    )
    svg.card(
        754, 562, 316, 94,
        "5-State Discrete LQI (#111)",
        f"kx={L['k_x']:.2f}, kv={L['k_v']:.2f}, kth={L['k_theta']:.2f}, ki={L['k_i']:.2f}",
        [
            "Conditional 5th state z_int anti-windup",
        ],
        "#0f766e",
    )
    svg.arrow([(686, 609), (754, 609)], "#64748b", label="[M] Bumpless", label_at=(720, 588), both=True)

    # Shared DOB bar inside Hub
    svg.rect(370, 668, 700, 48, "#FFFBEB", "#B45309", rx=8, sw=1.3, dash="6 3")
    svg.text(
        720, 687,
        "[O] Optional Shared Angular-Momentum DOB (Trial #115 - Default: OFF)",
        size=11.5, color="#B45309", weight="bold", anchor="middle",
    )
    svg.text(
        720, 705,
        f"1st-order Q-filtered momentum observer (omega={C.control.dob_omega:.3f}, w_Q={C.control.dob_q_omega:.2f} rad/s) - adds d_theta",
        size=10.2, color=MUTED, anchor="middle",
    )

    # Arrows for top chain
    svg.arrow([(720, 130), (720, 150)], "#15803d")
    svg.arrow([(720, 252), (720, 276)], "#0ea5e9")
    svg.arrow([(720, 372), (720, 395)], "#0ea5e9")
    svg.arrow([(720, 497), (720, 524)], "#15803d", label="NO (<= 36 deg)", label_at=(792, 510))
    svg.arrow([(900, 446), (1096, 446)], "#dc2626", label="YES", label_at=(998, 434))
    svg.arrow([(1251, 386), (1251, 201), (1030, 201)], "#dc2626", label="[R] Reset", label_at=(1140, 189), dash="6 4")
    svg.arrow([(167, 496), (167, 609), (350, 609)], "#2563eb", label="Commands", label_at=(258, 594))

    # Mode distribution bus
    svg.add('<line x1="720" y1="728" x2="720" y2="758" stroke="#475569" stroke-width="1.8"/>')
    svg.add('<line x1="196" y1="758" x2="1244" y2="758" stroke="#475569" stroke-width="1.8"/>')
    svg.arrow([(196, 758), (196, 784)], "#0f766e")
    svg.arrow([(545, 758), (545, 784)], "#2563eb")
    svg.arrow([(895, 758), (895, 784)], "#7c3aed")
    svg.arrow([(1244, 758), (1244, 784)], "#b45309")

    # 5. Operating Modes (4 Cards)
    svg.card(
        36, 784, 320, 178,
        "MODE_BALANCING",
        "Module A: Static Equilibrium",
        [
            "Hysteresis position hold",
            f"Soft re-anchor (v > {C.control.hold_reanchor_vel:.2f} m/s)",
            "1.5 N / 4.0 N push rejection",
            "Aspirin box secured on Deck 4",
            "[Space] Dynamic Brake",
        ],
        "#0f766e",
    )
    svg.card(
        385, 784, 320, 178,
        "DRIVING / TURNING",
        "Module B: Teleoperation",
        [
            f"EMA ramp (+/-{C.mechanics.drive_speed:.2f} m/s)",
            "0.8-1.2 m controlled cruise",
            "Encoder PI turn (~31 deg/s)",
            "Balance-priority voltage cap",
            "[W/S/A/D] or Glove ESP-NOW",
        ],
        "#2563eb",
    )
    svg.card(
        735, 784, 320, 178,
        "MODE_HOMING ([H])",
        "Module C: 38 kHz IR Docking",
        [
            "SCAN -> ALIGN -> APPROACH",
            "-> CREEP -> DOCK (12 s limit)",
            "2x TSOP2238 + ESP32-C3 station",
            "2x600 us @ 1.2 / 2.4 ms",
            "Final 5.5 cm parallax lock",
        ],
        "#7c3aed",
    )
    svg.arrow([(1055, 873), (1084, 873)], "#b45309", label="2.5 cm", label_at=(1070, 853))
    svg.card(
        1084, 784, 320, 178,
        "MODE_DOCKED",
        "Module D: TCRT5000 & Charge",
        [
            "TCRT5000 <= 2.5 cm triggered",
            "+ 1 s settle motor cutoff",
            "(v = 0, omega = 0, upright)",
            "Deck 4 Charge LED = ON",
            "No physical bumper switch",
        ],
        "#b45309",
    )

    # Modes -> Actuator Bus
    for mx in (196, 545, 895, 1244):
        svg.add(f'<line x1="{mx}" y1="962" x2="{mx}" y2="990" stroke="#475569" stroke-width="1.8"/>')
    svg.add('<line x1="196" y1="990" x2="1244" y2="990" stroke="#475569" stroke-width="1.8"/>')
    svg.arrow([(720, 990), (720, 1016)], "#ea580c")

    # 6. Actuator Output
    svg.card(
        140, 1016, 1160, 92,
        "6. ACTUATOR OUTPUT & PHYSICAL MOTOR DRIVE (100 Hz)",
        "Voltage Conditioning, Back-EMF Feedforward & 20 kHz PWM",
        [
            f"{C.control.back_emf_ff_ratio*100:.0f}% Back-EMF Feedforward + 0.65x Deadband Tanh Comp ({C.motor.deadband_volts:.2f} V)  -->  Live V_bat Scaling  -->  10-Bit 20 kHz LEDC PWM",
            f"TB6612FNG (Deck 1, 3 cm Short Bus)  -->  2x JGB37-520 (12 V, {C.motor.gear_ratio:.0f}:1)  -->  {C.mechanics.wheel_radius*2000:.0f} mm Wheels (+ HardwarePlantModel)",
        ],
        "#ea580c",
    )

    svg.save(ASSETS / "self_balancing_robot_flowchart.svg")


def main() -> None:
    build_system_architecture()
    build_state_flowchart()


if __name__ == "__main__":
    main()
