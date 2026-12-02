#!/usr/bin/env python3
"""
================================================================================
MODUL: WEBOTS DIJITAL IKIZ VE SISTEM DINAMIGI GRAFIK URETECİ (PLOT TUNED SYSTEM)
================================================================================
Webots R2025a fizik benzetimcisini tum sartname modullerinde calistirir ve
yayin kalitesinde 300 DPI tez figurleri uretir:
- python_fig1_static_balance_and_push_recovery.png
- python_fig2_driving_and_position_hold.png
- python_fig3_differential_turning_and_slip.png
- python_fig4_sensor_fusion_and_motor_characteristics.png
- python_fig5_ir_homing_docking_response.png
- python_fig6_ir_homing_2d_scurve_map.png
- python_fig7_power_budget_and_current_safety.png
- python_fig8_robustness_domain_randomization.png
================================================================================
"""

import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import matplotlib.pyplot as plt
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if __name__ == "__main__" and str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from analysis.controllers.pid import simulation_runner as simulation  # noqa: E402
from analysis.controllers.pid.simulation_runner import KEYS  # noqa: E402
from analysis.thesis_style import (  # noqa: E402
    PALETTE,
    apply_thesis_style,
    safe_savefig as _thesis_safe_savefig,
    style_axes,
)
from self_balancing_robot import CONFIG, DCMotorModel, IRHomingController, PIDController  # noqa: E402

FIG_DIR = PROJECT_ROOT / "analysis" / "figures" / "python"
FIG_DIR.mkdir(parents=True, exist_ok=True)

apply_thesis_style()

COLOR_PRIMARY = PALETTE["navy"]        # Actual physics / position
COLOR_SECONDARY = PALETTE["teal"]      # Kalman estimate / right wheel
COLOR_ACCENT = PALETTE["crimson"]      # Safety limits / disturbance / target
COLOR_ACTUATOR = PALETTE["amber"]      # Motor voltage / torque
COLOR_PURPLE = PALETTE["purple"]       # Angular velocity / wheel slip
COLOR_REF = PALETTE["charcoal"]        # Reference line


def safe_savefig(fig: plt.Figure, path: Path, dpi: int = 300) -> None:
    """Atomically save figure at publication DPI without file-lock failures."""
    _thesis_safe_savefig(fig, path, dpi=dpi)


def load_csv_columns(path: Path) -> dict[str, np.ndarray]:
    """Load a CSV trace file into column-wise NumPy arrays."""
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run_webots_scenarios() -> dict[str, dict[str, dict[str, np.ndarray]]]:
    """
    Run the baseline, homing, and domain-randomization verification scenarios
    in Webots R2025a and return both evaluation.csv and telemetry.csv traces.
    """
    webots_exe = simulation.get_webots_executable()
    controller = PIDController()
    params = {key: getattr(controller, key) for key in KEYS}

    scenarios = {
        "push": (3000, "", "500:1.5,1700:-1.5"),
        "driving": (2600, "200:W,650:SPACE,1600:S,2050:SPACE", ""),
        "turns": (2200, "200:A,530:SPACE,1000:D,1330:SPACE", ""),
    }

    with tempfile.TemporaryDirectory() as tmp_dir:
        out = Path(tmp_dir) / "webots_plots"
        runner = simulation.Runner(out, webots_exe, 1295)
        cost, metrics = runner.evaluate(params, "nominal", [42], scenarios=scenarios)
        if cost >= 1e6:
            raise RuntimeError(f"Webots scenario run failed: {metrics}")

        traces: dict[str, dict[str, dict[str, np.ndarray]]] = {}
        for name in scenarios:
            run_dir = out / "nominal" / f"seed_42_{name}"
            traces[name] = {
                "eval": load_csv_columns(run_dir / "evaluation.csv"),
                "telem": load_csv_columns(run_dir / "telemetry.csv"),
            }

        def _run_custom_webots(
            tag: str,
            port: int,
            steps: int,
            extra_env: dict[str, str],
        ) -> dict[str, dict[str, np.ndarray]]:
            run_dir = out / "nominal" / tag
            run_dir.mkdir(parents=True, exist_ok=True)
            env = os.environ.copy()
            env.update(
                PYTHONUTF8="1",
                PID_RANDOM_SEED="42",
                PID_LOG_PATH=str(run_dir / "telemetry.csv"),
                PID_EVALUATION_PATH=str(run_dir / "evaluation.csv"),
                WEBOTS_TEST_STEPS=str(steps),
            )
            for key in (
                "TEST_INIT_POSE",
                "TEST_DRIVE_COMMANDS",
                "TEST_PUSH_COMMANDS",
                "DOMAIN_V_BATTERY",
                "DOMAIN_MASS_SCALE",
                "DOMAIN_PITCH_OFFSET_DEG",
            ):
                env.pop(key, None)
            env.update(extra_env)
            subprocess.run(
                [
                    webots_exe,
                    f"--port={port}",
                    "--no-rendering",
                    "--minimize",
                    "--mode=fast",
                    "--stdout",
                    "--stderr",
                    str(runner.world),
                ],
                cwd=runner.project,
                env=env,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=75,
                check=True,
                creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0) if os.name == "nt" else 0,
            )
            return {
                "eval": load_csv_columns(run_dir / "evaluation.csv"),
                "telem": load_csv_columns(run_dir / "telemetry.csv"),
            }

        # Scenario 4: Autonomous 38 kHz Dual-Beam IR Homing (3 Start Poses)
        traces["homing"] = _run_custom_webots(
            "seed_42_homing",
            1296,
            2200,
            {"TEST_INIT_POSE": "-0.10,1.12,-0.22", "TEST_DRIVE_COMMANDS": "100:H"},
        )
        traces["homing_right"] = _run_custom_webots(
            "seed_42_homing_right",
            1297,
            2600,
            {"TEST_INIT_POSE": "0.14,1.12,0.28", "TEST_DRIVE_COMMANDS": "100:H"},
        )
        traces["homing_scan"] = _run_custom_webots(
            "seed_42_homing_scan",
            1298,
            2600,
            {"TEST_INIT_POSE": "-0.14,1.14,0.96", "TEST_DRIVE_COMMANDS": "100:H"},
        )

        # Scenario 5: Robustness / Domain Randomization (Low Battery, +10% Mass, +1.0° IMU Offset)
        traces["rob_low_batt"] = _run_custom_webots(
            "seed_42_rob_low_batt",
            1299,
            2200,
            {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5", "DOMAIN_V_BATTERY": "10.5"},
        )
        traces["rob_heavy_mass"] = _run_custom_webots(
            "seed_42_rob_heavy_mass",
            1300,
            2200,
            {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5", "DOMAIN_MASS_SCALE": "1.10"},
        )
        traces["rob_imu_offset"] = _run_custom_webots(
            "seed_42_rob_imu_offset",
            1301,
            2200,
            {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5", "DOMAIN_PITCH_OFFSET_DEG": "1.0"},
        )
        return traces


def plot_fig1_static_balance_and_push(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 1: 30 s Static Balance and ±1.5 N Push Recovery Response (Module A & E)."""
    ev = data["eval"]
    tm = data["telem"]
    t = ev["time"]

    fig, axes = plt.subplots(4, 1, figsize=(11.2, 10.2), sharex=True)
    fig.suptitle(
        "Module A & E: 30 s Static Balance and ±1.5 N Push Recovery Response (Webots R2025a)",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Body Pitch Angle (Ground Truth vs 2-State Kalman Estimate)
    ax = axes[0]
    ax.plot(t, ev["pitch"], color=COLOR_PRIMARY, lw=1.6, label="Ground-Truth Pitch (pitch_deg)")
    ax.plot(
        tm["time_s"],
        tm["pitch_est_deg"],
        color=COLOR_SECONDARY,
        lw=1.2,
        ls="--",
        label="2-State Kalman Estimate ([pitch, gyro_bias])",
    )
    ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.2, label="+1.5 N Impulse (t = 5.0 s, 80 ms)")
    ax.axvline(17.0, color=COLOR_PURPLE, ls=":", lw=1.2, label="-1.5 N Impulse (t = 17.0 s, 80 ms)")
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    peak_pitch = float(np.max(np.abs(ev["pitch"])))
    ax.set_title(f"Body Pitch Angle | Peak Deviation: {peak_pitch:.2f}°", fontsize=10.2)
    ax.text(
        0.015,
        0.93,
        f"Opt. Bound: ±15.0° | E-Stop: ±{CONFIG.mechanics.fall_limit_deg:.0f}°",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#F8FAFC", edgecolor="#CBD5E1", alpha=0.95),
    )
    ax.legend(loc="upper right", fontsize=8.4, ncol=2)
    style_axes(ax)

    # Panel 2: Pitch Angular Velocity (Gyro X)
    ax = axes[1]
    ax.plot(t, np.degrees(ev["rate"]), color=COLOR_PURPLE, lw=1.4, label="Body Pitch Rate (deg/s)")
    ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.2)
    ax.axvline(17.0, color=COLOR_PURPLE, ls=":", lw=1.2)
    ax.set_ylabel("Pitch Rate (deg/s)", fontweight="bold")
    ax.set_title("MPU-6050 Gyroscope Pitch-Rate Response and Damping", fontsize=10.2)
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 3: Linear Velocity and Position Drift
    ax = axes[2]
    pos_cm = (ev["position"] - ev["position"][0]) * 100.0
    max_pos_cm = float(np.max(np.abs(pos_cm)))
    l1 = ax.plot(t, ev["velocity"], color=COLOR_PRIMARY, lw=1.5, label="Linear Velocity (m/s)")
    l2 = ax.axhline(0.0, color=COLOR_REF, ls="--", lw=0.9, label="Zero Reference (0.0 m/s)")
    ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.2)
    ax.axvline(17.0, color=COLOR_PURPLE, ls=":", lw=1.2)
    ax.set_ylabel("Linear Velocity (m/s)", fontweight="bold", color=COLOR_PRIMARY)
    ax.tick_params(axis="y", colors=COLOR_PRIMARY)
    tail_rms = float(np.sqrt(np.mean(ev["velocity"][t >= 27.0] ** 2)))
    style_axes(ax)

    ax2 = ax.twinx()
    l3 = ax2.plot(t, pos_cm, color=COLOR_SECONDARY, lw=1.3, ls="--", label="Y Position Drift (cm)")
    ax2.set_ylabel("Position Drift (cm)", fontweight="bold", color=COLOR_SECONDARY)
    ax2.tick_params(axis="y", colors=COLOR_SECONDARY)
    ax2.spines["top"].set_visible(False)
    drift_lim = max(5.0, max_pos_cm * 1.35)
    ax2.set_ylim(-drift_lim, drift_lim)

    ax.set_title(
        f"Post-Impulse Velocity & Position Settling | Final 3 s RMS: {tail_rms:.4f} m/s | Max |Y|: {max_pos_cm:.1f} cm",
        fontsize=10.2,
    )
    lines = l1 + [l2] + l3
    ax.legend(lines, [ln.get_label() for ln in lines], loc="upper right", fontsize=8.2, ncol=2)

    # Panel 4: TB6612 Motor Voltage Command
    ax = axes[3]
    ax.plot(t, ev["left_volts"], color=COLOR_ACTUATOR, lw=1.4, label="TB6612 Motor Voltage (V)")
    v_lim = min(13.5, max(2.5, float(np.max(np.abs(ev["left_volts"]))) * 1.35))
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.8)
    ax.set_ylabel("Motor Voltage (V)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_title(
        f"Cascade PD Voltage Command (±{CONFIG.motor.v_battery:.0f} V Rail, KP_VOLT={CONFIG.control.kp_volt:.2f}) | "
        f"Medicine Box Drops: {int(np.max(ev['box_dropped']))}",
        fontsize=10.2,
    )
    ax.set_ylim(-v_lim, v_lim)
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig1_static_balance_and_push_recovery.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig2_driving_and_hold(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 2: Module B & E Forward Drive (0.8–1.2 m), 3 s Hold, and Reverse Drive."""
    ev = data["eval"]
    t = ev["time"]
    pos_rel = ev["position"] - ev["position"][0]

    stop_mask = (t >= 13.0) & (t < 16.0)
    hold_dist = float(np.mean(pos_rel[stop_mask]))
    hold_vel_mean = float(np.mean(np.abs(ev["velocity"][stop_mask])))

    fig, axes = plt.subplots(4, 1, figsize=(11.2, 10.2), sharex=True)
    fig.suptitle(
        "Module B & E: Wireless Teleoperation (0.8–1.2 m Forward Drive, 3 s Hold, and Reverse Drive)",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Travel Distance
    ax = axes[0]
    ax.plot(t, pos_rel, color=COLOR_PRIMARY, lw=1.8, label="Robot Y-Axis Displacement (m)")
    ax.axhspan(0.80, 1.20, color=COLOR_SECONDARY, alpha=0.14, label="Specification Target Band (0.80–1.20 m)")
    ax.axvspan(13.0, 16.0, color=COLOR_ACTUATOR, alpha=0.14, label="3 s Stationary Hold Window (13–16 s)")
    ax.set_ylabel("Distance (m)", fontweight="bold")
    ax.set_title(
        f"Physical Displacement | Mean Hold-Window Distance: {hold_dist:.3f} m (Spec: 0.80–1.20 m)",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 2: Linear Velocity Tracking
    ax = axes[1]
    cmd_step = ev["cmd_target"] if "cmd_target" in ev else ev["target"]
    ax.plot(t, cmd_step, color=COLOR_REF, ls="--", lw=1.3, label="Teleop Velocity Command (desired_v)")
    if "cmd_target" in ev:
        ax.plot(t, ev["target"], color=COLOR_ACTUATOR, ls=":", lw=1.5, label="Ramped Reference Velocity (target_v)")
    ax.plot(t, ev["velocity"], color=COLOR_PRIMARY, lw=1.6, label="Actual Body Linear Velocity (m/s)")
    ax.axvspan(13.0, 16.0, color=COLOR_ACTUATOR, alpha=0.14)
    ax.set_ylabel("Velocity (m/s)", fontweight="bold")
    ax.set_title(
        f"Linear Velocity Tracking and Braking | Mean Hold Speed: {hold_vel_mean:.4f} m/s (< 0.02 m/s)",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 3: Pitch Angle During Drive
    ax = axes[2]
    ax.plot(t, ev["pitch"], color=COLOR_PURPLE, lw=1.5, label="Body Pitch Angle (deg)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    ax.set_title(
        f"Outer-Loop Velocity-to-Pitch Cascade Response (KP_VEL_DRIVE={CONFIG.control.kp_vel_drive:.4f}, KP_POS={CONFIG.control.kp_pos:.4f})",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 4: Motor Voltages & Wheel Slip
    ax = axes[3]
    ax.plot(t, ev["left_volts"], color=COLOR_ACTUATOR, lw=1.3, label="Left Motor Voltage (V)")
    ax.plot(t, ev["right_volts"], color=COLOR_SECONDARY, lw=1.3, ls="--", label="Right Motor Voltage (V)")
    ax.set_ylabel("Voltage (V)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_title(
        f"Wheel Voltage Commands with 85% Back-EMF Feedforward | Peak Wheel Slip: {np.max(ev['slip_speed']):.4f} m/s",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig2_driving_and_position_hold.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig3_turning_and_slip(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 3: Balance-Priority Differential PI Turning Control and Wheel Slip (Module B)."""
    ev = data["eval"]
    t = ev["time"]

    fig, axes = plt.subplots(4, 1, figsize=(11.2, 10.2), sharex=True)
    fig.suptitle(
        "Module B: Encoder-Feedback Differential PI Turning Control and Wheel Slip Analysis",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Yaw Rate Tracking
    ax = axes[0]
    ax.plot(t, ev["yaw_target"], color=COLOR_REF, ls="--", lw=1.5, label="Target Yaw Rate (rad/s)")
    if "turn_omega" in ev:
        enc_yaw = -2.0 * CONFIG.mechanics.wheel_radius / CONFIG.mechanics.track_width * ev["turn_omega"]
        ax.plot(
            t,
            enc_yaw,
            color=COLOR_SECONDARY,
            ls=":",
            lw=1.6,
            label="Encoder Kinematic Yaw (-2R/W · ω_diff)",
        )
    ax.plot(t, ev["yaw_rate"], color=COLOR_PRIMARY, lw=1.6, label="Actual Body Yaw Rate (Gyro Z, rad/s)")
    ax.set_ylabel("Yaw Rate (rad/s)", fontweight="bold")
    left_turn_mean = float(np.mean(ev["yaw_rate"][(t > 4.0) & (t < 6.5)]))
    right_turn_mean = float(np.mean(ev["yaw_rate"][(t > 12.0) & (t < 14.5)]))
    target_yaw = (
        2.0 * CONFIG.mechanics.wheel_radius * CONFIG.mechanics.turn_speed / CONFIG.mechanics.track_width
    )
    ax.set_title(
        f"In-Place Left/Right Yaw Tracking | Mean Left: {left_turn_mean:+.3f} rad/s, "
        f"Mean Right: {right_turn_mean:+.3f} rad/s (Target: ±{target_yaw:.2f} rad/s)",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 2: Differential Wheel Voltages
    ax = axes[1]
    ax.plot(t, ev["left_volts"], color=COLOR_PRIMARY, lw=1.4, label="Left Motor Voltage (V)")
    ax.plot(t, ev["right_volts"], color=COLOR_ACTUATOR, lw=1.4, label="Right Motor Voltage (V)")
    ax.set_ylabel("Motor Voltage (V)", fontweight="bold")
    ax.set_title(
        f"Differential PI Turn Voltages (KP_TURN={CONFIG.control.kp_turn:.2f}, KI_TURN={CONFIG.control.ki_turn:.2f}, "
        f"Turn Cap={CONFIG.control.max_turn_volts:.1f} V)",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 3: Pitch Stability During Turning
    ax = axes[2]
    ax.plot(t, ev["pitch"], color=COLOR_SECONDARY, lw=1.5, label="Body Pitch Angle (deg)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    ax.set_title(
        f"Balance Stability During Differential Turning | Peak Pitch Deviation: {np.max(np.abs(ev['pitch'])):.3f}°",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel 4: Wheel-Ground Slip Speed
    ax = axes[3]
    ax.plot(t, ev["slip_speed"], color=COLOR_PURPLE, lw=1.4, label="Wheel-Ground Slip Speed (m/s)")
    ax.axhline(0.05, color=COLOR_ACCENT, ls="--", lw=1.1, label="Acceptable Slip Threshold (0.05 m/s)")
    ax.set_ylabel("Slip Speed (m/s)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    slip_frac = float(np.mean(np.abs(ev["slip_speed"]) > 0.05)) * 100.0
    ax.set_title(
        f"Tire-Floor Contact Slip (coulombFriction = 1.8) | Fraction > 0.05 m/s: {slip_frac:.2f}%",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig3_differential_turning_and_slip.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig4_fusion_and_motor(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 4: 2-State Kalman Filter Accuracy and JGB37-520 Electromechanical Characteristics."""
    tm = data["push"]["telem"]
    t = tm["time_s"]
    est_err = tm["pitch_est_deg"] - tm["pitch_deg"]
    rmse_deg = float(np.sqrt(np.mean(est_err ** 2)))

    motor = DCMotorModel()
    omegas = np.linspace(-10.0, 36.0, 360)
    volts_list = [3.0, 6.0, 9.0, 12.0]

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.8))
    fig.suptitle(
        "Subsystem Validation: MPU-6050 2-State Kalman Filter and JGB37-520 + TB6612 Motor Model",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel (0,0): Kalman Filter vs Ground Truth (Zoom on Impulse)
    ax = axes[0, 0]
    zoom = (t >= 4.0) & (t <= 10.0)
    ax.plot(t[zoom], tm["pitch_deg"][zoom], color=COLOR_PRIMARY, lw=1.7, label="Ground-Truth Pitch (Webots IMU)")
    ax.plot(
        t[zoom],
        tm["pitch_est_deg"][zoom],
        color=COLOR_SECONDARY,
        ls="--",
        lw=1.5,
        label="2-State [pitch, bias] Kalman Filter",
    )
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    ax.set_title("Filter Tracking During Impulse (4.0 s – 10.0 s Zoom)", fontsize=10.2)
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel (0,1): Filter Estimation Error
    ax = axes[0, 1]
    ax.plot(t, est_err, color=COLOR_PURPLE, lw=1.1, label=f"Estimation Error (RMSE = {rmse_deg:.4f}°)")
    ax.axhline(0.0, color=COLOR_REF, ls="--", lw=0.9)
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Estimation Error (deg)", fontweight="bold")
    ax.set_title(
        f"Pitch Estimation Error Under MPU-6050 Noise (gyro_std={CONFIG.fusion.gyro_noise_std}, accel_std={CONFIG.fusion.accel_noise_std})",
        fontsize=10.0,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel (1,0): JGB37 Torque-Speed Curves
    ax = axes[1, 0]
    palette = [COLOR_SECONDARY, COLOR_PRIMARY, COLOR_ACTUATOR, COLOR_ACCENT]
    torques_12v = None
    for v_cmd, col in zip(volts_list, palette, strict=True):
        torques = [motor.compute_torque(v_cmd, w)[0] for w in omegas]
        if v_cmd == 12.0:
            torques_12v = np.array(torques, dtype=float)
        ax.plot(omegas, torques, color=col, lw=1.6, label=f"V_applied = +{v_cmd:.0f} V")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    if torques_12v is not None:
        stall_12, _ = motor.compute_torque(12.0, 0.0)
        w_noload = float(np.interp(0.0, torques_12v[::-1], omegas[::-1]))
        ax.scatter([0.0, w_noload], [stall_12, 0.0], color=COLOR_ACCENT, s=36, zorder=6)
        ax.annotate(
            f"Stall: {stall_12:.2f} N·m @ 12 V",
            xy=(0.0, stall_12),
            xytext=(4.5, stall_12 + 0.08),
            arrowprops=dict(arrowstyle="->", color=COLOR_ACCENT, lw=0.9),
            fontsize=7.8,
            fontweight="bold",
            color=COLOR_ACCENT,
        )
        ax.annotate(
            f"No-load: ~{w_noload:.0f} rad/s",
            xy=(w_noload, 0.0),
            xytext=(w_noload - 14.5, -0.52),
            arrowprops=dict(arrowstyle="->", color=COLOR_ACCENT, lw=0.9),
            fontsize=7.8,
            fontweight="bold",
            color=COLOR_ACCENT,
        )
    ax.set_xlabel("Wheel Angular Velocity (rad/s)", fontweight="bold")
    ax.set_ylabel("Net Output Torque (N·m)", fontweight="bold")
    ax.set_ylim(-0.78, 1.15)
    ax.set_title(
        f"JGB37-520 (30:1) Torque-Speed Curves (R_total = {motor.r_armature + motor.driver_resistance:.1f} Ω)",
        fontsize=10.2,
    )
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # Panel (1,1): Deadband and Smooth Tanh Friction Compensation
    ax = axes[1, 1]
    u_raw = np.linspace(-3.0, 3.0, 400)
    stiction_scale = 0.65
    u_comp = u_raw + stiction_scale * motor.deadband_volts * np.tanh(CONFIG.control.stiction_tanh_gain * u_raw)
    tau_uncomp = [motor.compute_torque(u, 0.0)[0] for u in u_raw]
    tau_comp = [motor.compute_torque(u, 0.0)[0] for u in u_comp]
    ax.plot(u_raw, tau_uncomp, color=COLOR_ACCENT, ls="--", lw=1.6, label="Uncompensated Breakaway Torque")
    ax.plot(
        u_raw,
        tau_comp,
        color=COLOR_PRIMARY,
        lw=1.7,
        label=f"Tanh-Compensated ({stiction_scale:.2f}x deadband = {stiction_scale * motor.deadband_volts:.2f} V)",
    )
    ax.set_xlabel("Raw Controller Voltage Command u_balance (V)", fontweight="bold")
    ax.set_ylabel("Breakaway Shaft Torque (N·m, ω = 0)", fontweight="bold")
    ax.set_title("Breakaway Voltage Deadband and Smooth Tanh Compensation", fontsize=10.2)
    ax.legend(loc="upper left", fontsize=8.4)
    style_axes(ax)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig4_sensor_fusion_and_motor_characteristics.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig5_ir_homing_docking(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 5: Module C & E Dual-Beam 38 kHz IR Homing Time-Series Response."""
    ev = data["eval"]
    t = ev["time"]

    homing = IRHomingController()
    lat_cm = np.linspace(-15.0, 15.0, 300)
    ir_left_curve = []
    ir_right_curve = []
    ir_diff_curve = []
    corridor_bias_curve = []
    for x_c in lat_cm:
        r = homing.read_receivers(
            robot_xy=(float(x_c) / 100.0, 1.18),
            robot_yaw_rad=0.0,
            beacon_xy=(0.0, 1.462),
        )
        ir_left_curve.append(r.ir_left)
        ir_right_curve.append(r.ir_right)
        ir_diff_curve.append(r.ir_diff)
        corridor_bias_curve.append(r.corridor_bias)

    if "position_x" in ev and "yaw" in ev:
        front_x = ev["position_x"] - np.sin(ev["yaw"]) * CONFIG.homing.receiver_forward_offset_m
        front_y = ev["position"] + np.cos(ev["yaw"]) * CONFIG.homing.receiver_forward_offset_m
        front_dist_cm = np.hypot(0.0 - front_x, 1.462 - front_y) * 100.0
    else:
        front_dist_cm = (1.462 - (ev["position"] + CONFIG.homing.receiver_forward_offset_m)) * 100.0
    final_dist_cm = float(front_dist_cm[-1])
    final_front_y = float(ev["position"][-1] + CONFIG.homing.receiver_forward_offset_m)
    final_x_cm = abs(float(ev["position_x"][-1])) * 100.0 if "position_x" in ev else 0.0
    final_yaw_deg = abs(math.degrees(float(ev["yaw"][-1]))) if "yaw" in ev else 0.0

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.8))
    fig.suptitle(
        "Module C & E: Dual-Beam 38 kHz IR Homing with 2x TSOP2238 and 28 mm Optical Septum",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel (0,0): Lateral IR Profile
    ax = axes[0, 0]
    ax.plot(lat_cm, ir_left_curve, color=COLOR_PRIMARY, lw=1.6, label="Left TSOP2238 (X = -42.5 mm)")
    ax.plot(lat_cm, ir_right_curve, color=COLOR_SECONDARY, lw=1.6, label="Right TSOP2238 (X = +42.5 mm)")
    ax.plot(lat_cm, ir_diff_curve, color=COLOR_ACCENT, ls="--", lw=1.5, label="Normalized Diff (ir_diff)")
    ax.plot(lat_cm, corridor_bias_curve, color=COLOR_PURPLE, ls="-.", lw=1.5, label="28 mm Septum Bias (corridor_bias)")
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_xlabel("Lateral Position X (cm, at Y = 1.18 m)", fontweight="bold")
    ax.set_ylabel("Normalized IR Signal / Bias", fontweight="bold")
    ax.set_title("Dual TSOP2238 + 2x IR LED Optical Septum Lateral Profile", fontsize=10.2)
    ax.legend(loc="upper right", fontsize=7.8)
    style_axes(ax)

    # Panel (0,1): Distance to Dock & Final Alignment
    ax = axes[0, 1]
    ax.plot(t, front_dist_cm, color=COLOR_PRIMARY, lw=1.8, label="Front Bumper to Beacon Distance (cm)")
    ax.axhline(
        CONFIG.homing.dock_stop_distance_m * 100.0,
        color=COLOR_ACCENT,
        ls="--",
        lw=1.3,
        label=f"Braking Threshold ({CONFIG.homing.dock_stop_distance_m * 100:.1f} cm)",
    )
    ax.axhspan(0.0, 30.0, color=COLOR_SECONDARY, alpha=0.12, label="30 cm Approach Cone")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Distance to Beacon (cm)", fontweight="bold")
    ax.set_title(
        f"Final Dist: {final_dist_cm:.1f} cm | Front Y: {final_front_y:.3f} m | "
        f"|X|: {final_x_cm:.2f} cm | |Yaw|: {final_yaw_deg:.1f}°",
        fontsize=9.6,
    )
    ax.legend(loc="upper right", fontsize=8.0)
    style_axes(ax)

    # Panel (1,0): Linear & Angular Velocities (Dual Y-Axis)
    ax = axes[1, 0]
    v_lin = ev["velocity"]
    l1 = ax.plot(t, v_lin, color=COLOR_PRIMARY, lw=1.7, label="Linear Approach Speed (m/s)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Linear Speed (m/s)", fontweight="bold", color=COLOR_PRIMARY)
    ax.tick_params(axis="y", colors=COLOR_PRIMARY)
    vmin = min(float(np.min(v_lin)), 0.0)
    vmax = max(float(np.max(v_lin)), 0.03)
    ax.set_ylim(vmin * 1.25 - 0.004, vmax * 1.45)
    style_axes(ax)

    ax2 = ax.twinx()
    l2 = ax2.plot(t, ev["yaw_rate"], color=COLOR_PURPLE, lw=1.3, ls="--", label="Body Yaw Rate (rad/s)")
    ax2.set_ylabel("Body Yaw Rate (rad/s)", fontweight="bold", color=COLOR_PURPLE)
    ax2.tick_params(axis="y", colors=COLOR_PURPLE)
    ax2.spines["top"].set_visible(False)
    yaw_max = max(0.15, float(np.max(np.abs(ev["yaw_rate"]))) * 1.25)
    ax2.set_ylim(-yaw_max, yaw_max)

    ax.set_title("Angular Alignment, Creep Approach, and TCRT5000 Zero-Velocity Lock", fontsize=10.0)
    lines = l1 + l2
    ax.legend(lines, [ln.get_label() for ln in lines], loc="upper right", fontsize=8.0)

    # Panel (1,1): Pitch Stability & Motor Voltages (Dual Y-Axis)
    ax = axes[1, 1]
    l1 = ax.plot(t, ev["pitch"], color=COLOR_SECONDARY, lw=1.6, label="Body Pitch Angle (deg)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.8)
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Body Pitch Angle (deg)", fontweight="bold", color=COLOR_SECONDARY)
    ax.tick_params(axis="y", colors=COLOR_SECONDARY)
    p_lim = max(0.8, float(np.max(np.abs(ev["pitch"]))) * 1.35)
    ax.set_ylim(-p_lim, p_lim)
    style_axes(ax)

    ax2 = ax.twinx()
    l2 = ax2.plot(t, ev["left_volts"], color=COLOR_ACTUATOR, lw=1.1, alpha=0.88, label="Left Motor Voltage (V)")
    l3 = ax2.plot(t, ev["right_volts"], color=COLOR_PRIMARY, lw=1.1, ls="--", alpha=0.85, label="Right Motor Voltage (V)")
    ax2.set_ylabel("Motor Voltage (V)", fontweight="bold", color=COLOR_PRIMARY)
    ax2.tick_params(axis="y", colors=COLOR_PRIMARY)
    ax2.spines["top"].set_visible(False)
    v_lim = max(1.5, float(np.max(np.abs(ev["left_volts"]))), float(np.max(np.abs(ev["right_volts"])))) * 1.25
    ax2.set_ylim(-v_lim, v_lim)

    ax.set_title(
        f"Balance Stability During Docking | Medicine Box Drops: {int(np.max(ev['box_dropped']))}",
        fontsize=10.2,
    )
    lines = l1 + l2 + l3
    ax.legend(lines, [ln.get_label() for ln in lines], loc="upper right", fontsize=7.8)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig5_ir_homing_docking_response.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig6_ir_homing_2d_scurve_map(traces: dict[str, dict[str, dict[str, np.ndarray]]]) -> Path:
    """Fig 6: Top-Down 2D S-Curve Trajectory and Dual-Beam Optical Corridor Map."""
    beacon_y = 1.462
    bumper_y = 1.453
    fwd_off = CONFIG.homing.receiver_forward_offset_m

    fig = plt.figure(figsize=(14.2, 7.4))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], wspace=0.28, hspace=0.35)
    ax_map = fig.add_subplot(gs[:, 0])
    ax_x = fig.add_subplot(gs[0, 1])
    ax_yaw = fig.add_subplot(gs[1, 1], sharex=ax_x)

    fig.suptitle(
        "Module C & E: Top-Down 2D S-Curve Trajectory and Dual-Beam 38 kHz Optical Corridor Map",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # 1. Optical Corridor Zones (28 mm Matte-Black Septum Shadowing)
    y_grid = np.linspace(1.06, beacon_y, 200)
    half_corr_cm = (0.007 + 0.038 * np.maximum(0.0, beacon_y - y_grid)) * 100.0
    ax_map.fill_betweenx(y_grid, -24.0, -half_corr_cm, color="#BFDBFE", alpha=0.30, label="Left LED Zone (12.5% -> +0.48)")
    ax_map.fill_betweenx(y_grid, -half_corr_cm, half_corr_cm, color="#A7F3D0", alpha=0.35, label="Center Corridor (40% -> 0.0)")
    ax_map.fill_betweenx(y_grid, half_corr_cm, 24.0, color="#FDE68A", alpha=0.28, label="Right LED Zone (27.5% -> -0.48)")

    # 2. Specification 30 cm / ±45° Approach Cone
    angles = np.linspace(-math.pi / 4.0, math.pi / 4.0, 120)
    cone_x = 30.0 * np.sin(angles)
    cone_y = beacon_y - 0.30 * np.cos(angles)
    ax_map.plot(cone_x, cone_y, color=COLOR_ACTUATOR, ls="--", lw=1.3, label="30 cm / ±45° Approach Cone")
    ax_map.plot([0.0, cone_x[0]], [beacon_y, cone_y[0]], color=COLOR_ACTUATOR, ls="--", lw=1.1)
    ax_map.plot([0.0, cone_x[-1]], [beacon_y, cone_y[-1]], color=COLOR_ACTUATOR, ls="--", lw=1.1)

    # 3. Physical Dock Geometry
    ax_map.plot([-14.0, 14.0], [1.480, 1.480], color="#475569", lw=5.0, solid_capstyle="butt")
    ax_map.plot([-7.0, 7.0], [bumper_y, bumper_y], color=COLOR_ACCENT, lw=3.0, label="Dock Bumper Face (Y = 1.453 m)")
    for sign in (-1.0, 1.0):
        cx, cy = sign * 10.4, 1.4025
        ang = sign * 0.3756
        dx = -5.25 * math.sin(ang)
        dy = 0.0525 * math.cos(ang)
        ax_map.plot([cx - dx, cx + dx], [cy - dy, cy + dy], color=COLOR_PRIMARY, lw=3.2)
        ax_map.plot([sign * 8.5, sign * 8.5], [1.450, 1.480], color=COLOR_PRIMARY, lw=3.2)
    ax_map.scatter([-1.2, 1.2], [1.464, 1.464], color=COLOR_ACCENT, s=38, zorder=7, label="2x 38 kHz IR LEDs (X = ±12 mm)")
    ax_map.plot([0.0, 0.0], [1.440, 1.468], color="#0F172A", lw=3.0, zorder=8, label="28 mm Septum (DOCK_IR_SEPTUM)")

    # 4. Three Real Webots 2D Trajectories
    runs = [
        ("homing", "Left Diagonal (-10 cm, -12.6°)", COLOR_PRIMARY, "-"),
        ("homing_right", "Right Boundary (+14 cm, +16.0°)", COLOR_SECONDARY, "-"),
        ("homing_scan", "Margin Cone (-14 cm, +55.0°)", COLOR_PURPLE, "--"),
    ]
    for key, label, col, ls in runs:
        ev = traces[key]["eval"]
        t = ev["time"]
        x_cm = ev["position_x"] * 100.0
        yaw = ev["yaw"]
        front_x_cm = (ev["position_x"] - np.sin(yaw) * fwd_off) * 100.0
        front_y = ev["position"] + np.cos(yaw) * fwd_off

        ax_map.plot(front_x_cm, front_y, color=col, lw=2.0, ls=ls, label=f"{label} -> Y={front_y[-1]:.3f} m")
        ax_map.scatter([front_x_cm[0]], [front_y[0]], color=col, marker="o", s=45, zorder=6)
        ax_map.scatter([front_x_cm[-1]], [front_y[-1]], color=col, marker="*", s=95, zorder=7)

        for idx in np.linspace(150, len(t) - 1, 5, dtype=int):
            u_dir = -math.sin(float(yaw[idx])) * 2.0
            v_dir = math.cos(float(yaw[idx])) * 0.020
            ax_map.annotate(
                "",
                xy=(front_x_cm[idx] + u_dir, front_y[idx] + v_dir),
                xytext=(front_x_cm[idx], front_y[idx]),
                arrowprops={"arrowstyle": "->", "color": col, "lw": 1.2},
            )

        ax_x.plot(t, x_cm, color=col, lw=1.6, ls=ls, label=f"{label} (Final: {abs(x_cm[-1]):.2f} cm)")
        ax_yaw.plot(t, np.degrees(yaw), color=col, lw=1.6, ls=ls, label=f"Final |Yaw|: {abs(math.degrees(float(yaw[-1]))):.1f}°")

    ax_map.set_xlim(-22.0, 22.0)
    ax_map.set_ylim(0.96, 1.50)
    ax_map.set_xlabel("Lateral Position X (cm)", fontweight="bold")
    ax_map.set_ylabel("Longitudinal Position Y (m)", fontweight="bold")
    ax_map.set_title("Front-Edge Trajectory, Funnel Guides, and Optical Corridors", fontsize=10.5)
    ax_map.legend(loc="lower center", fontsize=7.2, ncol=2, framealpha=0.95)
    style_axes(ax_map)

    ax_x.axhspan(-1.40, 1.40, color=COLOR_SECONDARY, alpha=0.14, label="Funnel Safe Corridor (±1.40 cm)")
    ax_x.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax_x.set_ylabel("Lateral Offset X (cm)", fontweight="bold")
    ax_x.set_title("Centerline Convergence (X → 0)", fontsize=10.5)
    ax_x.legend(loc="upper right", fontsize=7.8)
    style_axes(ax_x)

    ax_yaw.axhspan(-6.0, 6.0, color=COLOR_SECONDARY, alpha=0.14, label="Dock Alignment Tolerance (±6.0°)")
    ax_yaw.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax_yaw.set_xlabel("Time (s)", fontweight="bold")
    ax_yaw.set_ylabel("Body Yaw Angle (deg)", fontweight="bold")
    ax_yaw.set_title("Perpendicular Dock Alignment (Yaw → 0°)", fontsize=10.5)
    ax_yaw.legend(loc="upper right", fontsize=7.8)
    style_axes(ax_yaw)

    fig.subplots_adjust(top=0.90, bottom=0.09, left=0.07, right=0.97)
    out_path = FIG_DIR / "python_fig6_ir_homing_2d_scurve_map.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig7_power_budget_and_current(traces: dict[str, dict[str, dict[str, np.ndarray]]]) -> Path:
    """Fig 7: Model-Based Motor Current, TB6612FNG / 3 A Fuse Margin, and 3S 2000 mAh Runtime."""
    motor = DCMotorModel()
    v_batt = CONFIG.motor.v_battery
    w_over_2r = CONFIG.mechanics.track_width / (2.0 * CONFIG.mechanics.wheel_radius)

    def compute_electrical(ev: dict[str, np.ndarray]) -> dict[str, np.ndarray | float]:
        t = ev["time"]
        n = len(t)
        i_chan_peak = np.zeros(n)
        i_batt_bus = np.zeros(n)
        p_total = np.zeros(n)
        for k in range(n):
            w_avg = float(ev["omega"][k])
            dw = float(ev["yaw_rate"][k]) * w_over_2r
            w_l = w_avg + dw
            w_r = w_avg - dw
            v_l = float(ev["left_volts"][k])
            v_r = float(ev["right_volts"][k])
            _, i_l = motor.compute_torque(v_l, w_l)
            _, i_r = motor.compute_torque(v_r, w_r)
            i_chan_peak[k] = max(abs(i_l), abs(i_r))
            i_bus = motor.estimate_battery_current(v_l, i_l, v_r, i_r, v_batt=v_batt)
            i_batt_bus[k] = i_bus
            p_total[k] = v_batt * i_bus
        i_avg = float(np.mean(i_batt_bus))
        return {
            "time": t,
            "i_chan": i_chan_peak,
            "i_bus": i_batt_bus,
            "p_total": p_total,
            "i_avg": i_avg,
            "i_peak": float(np.max(i_batt_bus)),
            "i_chan_max": float(np.max(i_chan_peak)),
            "runtime_h": 2.0 / max(0.05, i_avg),
        }

    scenarios = [
        ("push", "Static Balance\n(±1.5 N Push)"),
        ("driving", "Linear Cruise\n(0.8–1.2 m)"),
        ("turns", "Differential\nPI Turning"),
        ("homing", "Autonomous 38 kHz\nIR Homing"),
    ]
    elec = {key: compute_electrical(traces[key]["eval"]) for key, _ in scenarios}

    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.8))
    fig.suptitle(
        "Model-Based Power Budget: Motor Current, TB6612FNG / 3 A Fuse Margin, and 3S 2000 mAh Runtime",
        fontsize=12.6,
        fontweight="bold",
        y=0.98,
    )

    # Panel (0,0): Channel & Bus Current During Driving
    ax = axes[0, 0]
    d_el = elec["driving"]
    ax.plot(
        d_el["time"],
        d_el["i_bus"],
        color=COLOR_PRIMARY,
        lw=1.5,
        label=f"12 V Battery Bus Current (PWM Buck, Mean: {d_el['i_avg']:.2f} A)",
    )
    ax.plot(
        d_el["time"],
        d_el["i_chan"],
        color=COLOR_ACTUATOR,
        lw=1.2,
        ls="--",
        label=f"Motor Winding Current 1-Ch (Peak: {d_el['i_chan_max']:.2f} A)",
    )
    ax.axhline(1.2, color=COLOR_PURPLE, ls="-.", lw=1.2, label="TB6612FNG Continuous Limit (1.2 A)")
    ax.text(
        0.02,
        0.93,
        "3.0 A Glass Fuse Limit (>5× safety margin)",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=7.9,
        color=COLOR_ACCENT,
        fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#FEF2F2", edgecolor="#FECACA", alpha=0.95),
    )
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Current (A)", fontweight="bold")
    ax.set_ylim(0.0, 1.45)
    ax.set_title("Module B (0.8–1.2 m Drive): Current Profile and Safety Limits", fontsize=10.2)
    ax.legend(loc="upper right", fontsize=7.6)
    style_axes(ax)

    # Panel (0,1): Total Power Consumption
    ax = axes[0, 1]
    p_el = elec["push"]
    h_el = elec["homing"]
    ax.plot(p_el["time"], p_el["p_total"], color=COLOR_PRIMARY, lw=1.4, label=f"Static + ±1.5 N Push (Mean: {np.mean(p_el['p_total']):.2f} W)")
    ax.plot(h_el["time"], h_el["p_total"], color=COLOR_SECONDARY, lw=1.4, ls="--", label=f"Autonomous IR Homing (Mean: {np.mean(h_el['p_total']):.2f} W)")
    max_p = max(float(np.max(p_el["p_total"])), float(np.max(h_el["p_total"])))
    ax.text(
        0.02,
        0.93,
        "3 A Fuse Power Limit: 36 W @ 12 V (>10× margin)",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=7.9,
        color=COLOR_ACCENT,
        fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#FEF2F2", edgecolor="#FECACA", alpha=0.95),
    )
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylabel("Instantaneous Power (W)", fontweight="bold")
    ax.set_ylim(0.0, max(6.0, max_p * 1.45))
    ax.set_title("12 V Battery Bus Total Power Draw (Logic + 2x JGB37)", fontsize=10.2)
    ax.legend(loc="upper right", fontsize=8.0)
    style_axes(ax)

    # Panel (1,0): Average vs Peak Current Across All Modes
    ax = axes[1, 0]
    x_pos = np.arange(len(scenarios))
    w_bar = 0.28
    avg_vals = [float(elec[k]["i_avg"]) for k, _ in scenarios]
    peak_vals = [float(elec[k]["i_peak"]) for k, _ in scenarios]
    chan_vals = [float(elec[k]["i_chan_max"]) for k, _ in scenarios]
    ax.bar(x_pos - w_bar, avg_vals, width=w_bar, color=COLOR_PRIMARY, label="Mean 12 V Bus Current (A)")
    ax.bar(x_pos, peak_vals, width=w_bar, color=COLOR_ACTUATOR, label="Peak 12 V Bus Current (A)")
    ax.bar(x_pos + w_bar, chan_vals, width=w_bar, color=COLOR_PURPLE, label="Peak 1-Ch Motor Winding* (A)")
    ax.axhline(1.2, color=PALETTE["slate"], ls=":", lw=1.2, label="TB6612 Cont. Limit (1.2 A)")
    ax.text(
        0.02,
        0.64,
        "3.0 A Glass Fuse Limit (>5× margin)\n*PWM buck effect: I_bus ≈ (|V|/12)·I_motor + I_logic",
        transform=ax.transAxes,
        ha="left",
        va="center",
        fontsize=7.4,
        color="#334155",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#F8FAFC", edgecolor="#CBD5E1", alpha=0.95),
    )
    ax.set_xticks(x_pos)
    ax.set_xticklabels([lbl for _, lbl in scenarios], fontsize=8.6)
    ax.set_ylabel("Current (A)", fontweight="bold")
    ax.set_ylim(0.0, 1.55)
    ax.set_title("Current Safety Margins Across All Operating Modes", fontsize=10.2)
    ax.legend(loc="upper right", fontsize=7.3, ncol=2)
    style_axes(ax, grid_axis="y")

    # Panel (1,1): Estimated 3S 18650 (2000 mAh) Runtime
    ax = axes[1, 1]
    runtimes = [float(elec[k]["runtime_h"]) for k, _ in scenarios]
    bars = ax.barh(x_pos, runtimes, color=COLOR_SECONDARY, alpha=0.88, height=0.52)
    ax.axvline(2.0, color=COLOR_ACCENT, ls="--", lw=1.3, label="Field Load Est. (~1.0 A: 1.5–2.0 h)")
    ax.set_yticks(x_pos)
    ax.set_yticklabels([lbl for _, lbl in scenarios], fontsize=8.8)
    ax.invert_yaxis()
    ax.set_xlim(0.0, max(runtimes) * 1.58)
    ax.set_xlabel("Estimated Continuous Runtime (h, 2000 mAh Ideal Floor Model)", fontweight="bold")
    ax.set_title("3S 18650 (2000 mAh) Theoretical Runtime Estimate", fontsize=10.2)
    for bar, rt, i_a in zip(bars, runtimes, avg_vals, strict=True):
        ax.text(
            bar.get_width() + 0.15,
            bar.get_y() + bar.get_height() / 2.0,
            f"{rt:.1f} h (I_mean = {i_a:.2f} A)",
            va="center",
            fontsize=8.5,
            fontweight="bold",
            color="#0F4C3A",
        )
    ax.legend(loc="lower right", fontsize=7.9)
    style_axes(ax, grid_axis="x")

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig7_power_budget_and_current_safety.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig8_robustness_domain_randomization(traces: dict[str, dict[str, dict[str, np.ndarray]]]) -> Path:
    """Fig 8: Robustness Under Hardware Domain Randomization (Low Battery, +10% Mass, +1.0° IMU Offset)."""
    cases = [
        ("push", "Nominal (12.0 V, 1.00x Mass, 0.0°)", COLOR_PRIMARY, "-"),
        ("rob_low_batt", "Low Battery (10.5 V)", COLOR_ACTUATOR, "--"),
        ("rob_heavy_mass", "Heavy Chassis (+10% Mass)", COLOR_SECONDARY, "-."),
        ("rob_imu_offset", "MPU-6050 Mounting Offset (+1.0°)", COLOR_PURPLE, ":"),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(13.2, 9.0))
    fig.suptitle(
        "Robustness Analysis: ±1.5 N Push Recovery Under Hardware Domain Randomization",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    peak_pitches = []
    tail_rms_vels = []
    max_drifts_cm = []
    dropped_counts = []
    short_labels = ["Nominal\n(12.0 V)", "Low Battery\n(10.5 V)", "Heavy Body\n(+10% Mass)", "IMU Offset\n(+1.0°)"]

    for key, label, col, ls in cases:
        ev = traces[key]["eval"]
        mask = ev["time"] <= 22.0
        t = ev["time"][mask]
        pitch = ev["pitch"][mask]
        vel = ev["velocity"][mask]
        pos = ev["position"][mask]
        volts = ev["left_volts"][mask]

        axes[0, 0].plot(t, pitch, color=col, lw=1.4, ls=ls, label=label)
        axes[0, 1].plot(t, vel, color=col, lw=1.4, ls=ls, label=label)
        axes[1, 0].plot(t, volts, color=col, lw=1.3, ls=ls, label=label)

        peak_pitches.append(float(np.max(np.abs(pitch))))
        tail_mask = t >= 19.5
        tail_rms_vels.append(float(np.sqrt(np.mean(vel[tail_mask] ** 2))))
        max_drifts_cm.append(float(np.max(np.abs(pos)) * 100.0))
        dropped_counts.append(int(np.max(ev["box_dropped"][mask])))

    if max_drifts_cm[-1] >= 30.0 or tail_rms_vels[-1] >= 0.03:
        raise RuntimeError(
            f"IMU mounting offset (+1.0°) stability bound exceeded: "
            f"Max|Y|={max_drifts_cm[-1]:.1f} cm (limit 30.0 cm), "
            f"tail_rms={tail_rms_vels[-1]:.3f} m/s (limit 0.030 m/s)"
        )

    for ax in (axes[0, 0], axes[0, 1], axes[1, 0]):
        ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.0, alpha=0.7)
        ax.axvline(17.0, color=COLOR_ACCENT, ls=":", lw=1.0, alpha=0.7)
        style_axes(ax)

    axes[0, 0].set_ylabel("Pitch Angle (deg)", fontweight="bold")
    axes[0, 0].set_xlabel("Time (s)", fontweight="bold")
    axes[0, 0].set_title("Body Pitch Angle Stability (±1.5 N Impulse @ 5 s, 17 s)", fontsize=10.2)
    axes[0, 0].legend(loc="upper right", fontsize=8.0)

    axes[0, 1].set_ylabel("Linear Velocity (m/s)", fontweight="bold")
    axes[0, 1].set_xlabel("Time (s)", fontweight="bold")
    axes[0, 1].set_title("Post-Impulse Velocity Damping Response", fontsize=10.2)
    axes[0, 1].legend(loc="upper right", fontsize=8.0)

    axes[1, 0].set_ylabel("Left Motor Voltage (V)", fontweight="bold")
    axes[1, 0].set_xlabel("Time (s)", fontweight="bold")
    axes[1, 0].set_title("Battery-Scaled Controller Output Voltage (V)", fontsize=10.2)
    axes[1, 0].legend(loc="upper right", fontsize=8.0)

    # Panel (1,1): Summary Metrics
    ax = axes[1, 1]
    x_pos = np.arange(len(cases))
    bars = ax.bar(
        x_pos,
        peak_pitches,
        width=0.50,
        color=[COLOR_PRIMARY, COLOR_ACTUATOR, COLOR_SECONDARY, COLOR_PURPLE],
        alpha=0.90,
    )
    ax.set_xticks(x_pos)
    ax.set_xticklabels(short_labels, fontsize=8.8)
    ax.set_ylabel("Peak Pitch Deviation (deg)", fontweight="bold")
    ax.set_ylim(0.0, max(peak_pitches) * 1.52)
    ax.set_title(f"Peak Tilt, Max |Y| Drift & Box Safety (Total Drops: {sum(dropped_counts)})", fontsize=10.2)
    for bar, pp, trms, md in zip(bars, peak_pitches, tail_rms_vels, max_drifts_cm, strict=True):
        ax.text(
            bar.get_x() + bar.get_width() / 2.0,
            bar.get_height() + 0.05,
            f"{pp:.2f}°\n(RMS: {trms:.3f} m/s)\nMax|Y|: {md:.1f} cm",
            ha="center",
            va="bottom",
            fontsize=7.8,
            fontweight="bold",
        )
    style_axes(ax, grid_axis="y")

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig8_robustness_domain_randomization.png"
    safe_savefig(fig, out_path)
    return out_path


def main() -> None:
    print("=" * 72)
    print("Webots Digital Twin Validation & Thesis Figure Generator...")
    print("=" * 72)
    traces = run_webots_scenarios()

    paths = [
        plot_fig1_static_balance_and_push(traces["push"]),
        plot_fig2_driving_and_hold(traces["driving"]),
        plot_fig3_turning_and_slip(traces["turns"]),
        plot_fig4_fusion_and_motor(traces),
        plot_fig5_ir_homing_docking(traces["homing"]),
        plot_fig6_ir_homing_2d_scurve_map(traces),
        plot_fig7_power_budget_and_current(traces),
        plot_fig8_robustness_domain_randomization(traces),
    ]
    for p in paths:
        print(f"[OK] Saved figure: {p.relative_to(PROJECT_ROOT)}")
    print("=" * 72)


if __name__ == "__main__":
    main()
