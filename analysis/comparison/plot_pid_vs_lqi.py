#!/usr/bin/env python3
"""
================================================================================
MODULE: CASCADE PID vs. 5-STATE LQI WEBOTS COMPARISON PLOTTER
================================================================================
Runs the active Cascade PID (#15) and DARE-synthesized 5-state discrete LQI (#0)
controllers head-to-head across 5 scenarios (push, driving, turns, imu_offset,
homing) in Webots R2025a (Seed=42) and produces the 300 DPI thesis figure:
- Output: `analysis/figures/python/pid_vs_lqi_comparison.png`
================================================================================
"""

import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import matplotlib.pyplot as plt
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
PID_DIR = PROJECT_ROOT / "analysis" / "controllers" / "pid"
COMP_DIR = Path(__file__).resolve().parent
for p in (str(PROJECT_ROOT), str(PID_DIR), str(COMP_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from analysis.thesis_style import PALETTE, apply_thesis_style, style_axes  # noqa: E402
from plot_tuned_system import (  # noqa: E402
    COLOR_REF,
    FIG_DIR,
    load_csv_columns,
    safe_savefig,
)
from self_balancing_robot import CONFIG, DCMotorModel  # noqa: E402
import simulation_runner as simulation  # noqa: E402

apply_thesis_style()

COLOR_PID = PALETTE["navy"]
COLOR_LQI = PALETTE["teal"]


def run_controller_suite(mode: str, base_port: int) -> dict[str, dict[str, np.ndarray]]:
    """Run all 5 Webots benchmark scenarios for a controller mode ('pid' or 'lqi')."""
    webots_exe = simulation.get_webots_executable()
    world_path = PROJECT_ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"

    specs = {
        "push": (3000, {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5"}),
        "driving": (2600, {"TEST_DRIVE_COMMANDS": "200:W,650:SPACE,1600:S,2050:SPACE"}),
        "turns": (2200, {"TEST_DRIVE_COMMANDS": "200:A,530:SPACE,1000:D,1330:SPACE"}),
        "rob_imu_offset": (
            2200,
            {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5", "DOMAIN_PITCH_OFFSET_DEG": "1.0"},
        ),
        "homing": (
            2200,
            {"TEST_INIT_POSE": "-0.10,1.12,-0.22", "TEST_DRIVE_COMMANDS": "100:H"},
        ),
    }

    traces: dict[str, dict[str, np.ndarray]] = {}
    with tempfile.TemporaryDirectory() as td:
        out_root = Path(td)
        for idx, (name, (steps, extra_env)) in enumerate(specs.items()):
            run_dir = out_root / f"{mode}_{name}"
            run_dir.mkdir(parents=True, exist_ok=True)
            ev_path = run_dir / "evaluation.csv"
            tl_path = run_dir / "telemetry.csv"

            env = os.environ.copy()
            env.update(
                PYTHONUTF8="1",
                PID_RANDOM_SEED="42",
                ROBOT_CONTROLLER=mode,
                WEBOTS_TEST_STEPS=str(steps),
                PID_EVALUATION_PATH=str(ev_path),
                PID_LOG_PATH=str(tl_path),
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
                    f"--port={base_port + idx}",
                    "--no-rendering",
                    "--minimize",
                    "--mode=fast",
                    "--stdout",
                    "--stderr",
                    str(world_path),
                ],
                cwd=PROJECT_ROOT,
                env=env,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=75,
                check=True,
                creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0) if os.name == "nt" else 0,
            )
            traces[name] = load_csv_columns(ev_path)
    return traces


def plot_pid_vs_lqi(
    pid_tr: dict[str, dict[str, np.ndarray]],
    lqi_tr: dict[str, dict[str, np.ndarray]],
) -> Path:
    """Generate the 6-panel Cascade PID vs. 5-State LQI thesis comparison figure."""
    motor = DCMotorModel(
        v_battery=CONFIG.motor.v_battery,
        r_armature=CONFIG.motor.r_armature,
        gear_ratio=CONFIG.motor.gear_ratio,
        kt_motor=CONFIG.motor.kt_motor,
        ke_motor=CONFIG.motor.ke_motor,
        efficiency=CONFIG.motor.efficiency,
        coulomb_friction=CONFIG.motor.coulomb_friction,
        viscous_friction=CONFIG.motor.viscous_friction,
        driver_resistance=CONFIG.motor.driver_resistance,
        deadband_volts=CONFIG.motor.deadband_volts,
        breakaway_omega=CONFIG.motor.breakaway_omega,
        coulomb_tanh_gain=CONFIG.motor.coulomb_tanh_gain,
        zoh_friction_slope=CONFIG.motor.zoh_friction_slope,
        i_no_load=CONFIG.motor.i_no_load,
        max_torque=CONFIG.motor.max_torque,
        max_pwm=CONFIG.motor.max_pwm,
    )

    fig, axes = plt.subplots(3, 2, figsize=(14.2, 12.4))
    fig.suptitle(
        "Controller Comparison: Cascade PID (#100) vs. 5-State Discrete LQI (DARE #71, Webots Seed = 42)",
        fontsize=13.5,
        fontweight="bold",
        y=0.985,
    )

    # ------------------------------------------------------------------
    # Panel (0, 0): ±1.5 N Push Recovery - Body Pitch Angle
    # ------------------------------------------------------------------
    ax = axes[0, 0]
    p_psh = pid_tr["push"]
    l_psh = lqi_tr["push"]
    p_peak = float(np.max(np.abs(p_psh["pitch"])))
    l_peak = float(np.max(np.abs(l_psh["pitch"])))
    p_tail_vel = float(np.sqrt(np.mean(p_psh["velocity"][p_psh["time"] >= 27.0] ** 2)))
    l_tail_vel = float(np.sqrt(np.mean(l_psh["velocity"][l_psh["time"] >= 27.0] ** 2)))

    ax.plot(
        p_psh["time"],
        p_psh["pitch"],
        color=COLOR_PID,
        lw=1.3,
        ls="--",
        alpha=0.9,
        label=f"Cascade PID (Peak: {p_peak:.2f}°, Final 3 s RMS: {p_tail_vel*1000:.2f} mm/s)",
    )
    ax.plot(
        l_psh["time"],
        l_psh["pitch"],
        color=COLOR_LQI,
        lw=1.6,
        label=f"5-State LQI (Peak: {l_peak:.2f}°, Final 3 s RMS: {l_tail_vel*1000:.2f} mm/s)",
    )
    ax.axvline(5.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.axvline(17.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ymax = max(p_peak, l_peak, 2.0)
    ax.set_ylim(-ymax * 1.25, ymax * 1.42)
    ax.set_title("Module A: Body Pitch Response During ±1.5 N Impulses", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.0)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (0, 1): Module B Drive & Post-Brake Position Hold
    # ------------------------------------------------------------------
    ax = axes[0, 1]
    p_drv = pid_tr["driving"]
    l_drv = lqi_tr["driving"]
    p_pos = p_drv["position"] - p_drv["position"][0]
    l_pos = l_drv["position"] - l_drv["position"][0]

    p_stop = (p_drv["time"] >= 13.0) & (p_drv["time"] < 16.0)
    l_stop = (l_drv["time"] >= 13.0) & (l_drv["time"] < 16.0)
    p_hold_dist = float(np.mean(p_pos[p_stop]))
    l_hold_dist = float(np.mean(l_pos[l_stop]))
    p_hold_vel_rms = float(np.sqrt(np.mean(p_drv["velocity"][p_stop] ** 2))) * 1000.0
    l_hold_vel_rms = float(np.sqrt(np.mean(l_drv["velocity"][l_stop] ** 2))) * 1000.0

    ax.axhspan(0.80, 1.20, color=PALETTE["teal"], alpha=0.12, label="Spec Target Band (0.80–1.20 m)")
    ax.axvspan(13.0, 16.0, color=PALETTE["amber"], alpha=0.14, label="3 s Hold Window (13–16 s)")
    ax.plot(
        p_drv["time"],
        p_pos,
        color=COLOR_PID,
        lw=1.4,
        ls="--",
        label=f"PID ({p_hold_dist:.3f} m | Hold RMS: {p_hold_vel_rms:.2f} mm/s)",
    )
    ax.plot(
        l_drv["time"],
        l_pos,
        color=COLOR_LQI,
        lw=1.7,
        label=f"LQI ({l_hold_dist:.3f} m | Hold RMS: {l_hold_vel_rms:.2f} mm/s)",
    )
    ax.set_ylabel("Travel Distance (m)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylim(-0.15, max(float(np.max(p_pos)), float(np.max(l_pos)), 1.25) * 1.30)
    ax.set_title("Module B: Forward/Reverse Cruise and Post-Brake Position Hold", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=7.9)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 0): Position Stability Under +1.0° IMU Mounting Offset
    # ------------------------------------------------------------------
    ax = axes[1, 0]
    p_off = pid_tr["rob_imu_offset"]
    l_off = lqi_tr["rob_imu_offset"]
    p_drift_cm = p_off["position"] * 100.0
    l_drift_cm = l_off["position"] * 100.0
    p_max_drift = float(np.max(np.abs(p_drift_cm)))
    l_max_drift = float(np.max(np.abs(l_drift_cm)))

    ax.plot(
        p_off["time"],
        p_drift_cm,
        color=COLOR_PID,
        lw=1.4,
        ls="--",
        label=f"Cascade PID (Max |Y|: {p_max_drift:.1f} cm)",
    )
    ax.plot(
        l_off["time"],
        l_drift_cm,
        color=COLOR_LQI,
        lw=1.7,
        label=f"5-State LQI (Max |Y|: {l_max_drift:.1f} cm)",
    )
    ax.axhline(15.0, color=PALETTE["slate"], ls=":", lw=1.0, label="Soft Position Leash (±15 cm)")
    ax.axhline(-15.0, color=PALETTE["slate"], ls=":", lw=1.0)
    ax.set_ylabel("Position Drift Y (cm)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ymax_off = max(p_max_drift, l_max_drift, 16.0)
    ax.set_ylim(-ymax_off * 1.15, ymax_off * 1.40)
    ax.set_title("Robustness: +1.0° IMU Mounting Offset Compensation", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.4)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 1): Battery Current Efficiency During Cruise
    # ------------------------------------------------------------------
    ax = axes[1, 1]
    w_over_2r = CONFIG.mechanics.track_width / (2.0 * CONFIG.mechanics.wheel_radius)

    def _compute_ibatt(ev: dict[str, np.ndarray]) -> np.ndarray:
        vals = []
        for vl, vr, om, yr in zip(
            ev["left_volts"], ev["right_volts"], ev["omega"], ev["yaw_rate"], strict=True
        ):
            dw = float(yr) * w_over_2r
            _, i_l = motor.compute_torque(float(vl), float(om) + dw)
            _, i_r = motor.compute_torque(float(vr), float(om) - dw)
            vals.append(motor.estimate_battery_current(float(vl), i_l, float(vr), i_r))
        return np.array(vals, dtype=float)

    p_ibatt = _compute_ibatt(p_drv)
    l_ibatt = _compute_ibatt(l_drv)
    p_i_mean = float(np.mean(p_ibatt))
    l_i_mean = float(np.mean(l_ibatt))

    ax.plot(
        p_drv["time"],
        p_ibatt,
        color=COLOR_PID,
        lw=1.2,
        ls="--",
        alpha=0.88,
        label=f"Cascade PID (Mean Current: {p_i_mean:.3f} A)",
    )
    ax.plot(
        l_drv["time"],
        l_ibatt,
        color=COLOR_LQI,
        lw=1.5,
        label=f"5-State LQI (Mean Current: {l_i_mean:.3f} A)",
    )
    ax.set_ylabel("Total Battery Current (A)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    imax = max(float(np.max(p_ibatt)), float(np.max(l_ibatt)), 0.5)
    ax.set_ylim(0.0, imax * 1.28)
    ax.set_title("Energy Efficiency: Instantaneous Battery Current During Cruise (12 V)", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.3)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (2, 0): Module C Autonomous 38 kHz IR Homing
    # ------------------------------------------------------------------
    ax = axes[2, 0]
    p_hom = pid_tr["homing"]
    l_hom = lqi_tr["homing"]
    p_fx = (p_hom["position_x"] - 0.050 * np.sin(p_hom["yaw"])) * 100.0
    p_fy = p_hom["position"] + 0.050 * np.cos(p_hom["yaw"])
    l_fx = (l_hom["position_x"] - 0.050 * np.sin(l_hom["yaw"])) * 100.0
    l_fy = l_hom["position"] + 0.050 * np.cos(l_hom["yaw"])

    p_yaw_fin = abs(math.degrees(float(p_hom["yaw"][-1])))
    l_yaw_fin = abs(math.degrees(float(l_hom["yaw"][-1])))

    ax.plot(
        p_fx,
        p_fy,
        color=COLOR_PID,
        lw=1.5,
        ls="--",
        label=f"PID (Front Y={float(p_fy[-1]):.3f} m, |Yaw|={p_yaw_fin:.1f}°)",
    )
    ax.plot(
        l_fx,
        l_fy,
        color=COLOR_LQI,
        lw=1.8,
        label=f"LQI (Front Y={float(l_fy[-1]):.3f} m, |Yaw|={l_yaw_fin:.1f}°)",
    )
    ax.axhline(1.453, color=PALETTE["crimson"], ls="-", lw=2.0, alpha=0.70, label="Dock Bumper Face (Y = 1.453 m)")
    ax.scatter([0.0], [1.453], color=PALETTE["teal"], marker="s", s=65, zorder=6)
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Front Bumper Y (m)", fontweight="bold")
    ax.set_xlabel("Front Bumper X (cm)", fontweight="bold")
    ax.set_xlim(-14.0, 14.0)
    ax.set_ylim(1.13, 1.49)
    ax.set_title("Module C: Sensor-Only 2.5 cm TCRT5000 Autonomous IR Docking", fontsize=10.5)
    ax.legend(loc="lower right", fontsize=8.0)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (2, 1): Quantitative Comparison Summary (PID = 100% Baseline)
    # ------------------------------------------------------------------
    ax = axes[2, 1]
    metric_labels = [
        "Post-1.5 N Push\nFinal 3 s Speed RMS",
        "±1.5 N Impulse\nPeak Pitch Angle",
        "Post-Drive 3 s\nHold Speed RMS",
        "Cruise Mean\nBattery Current",
        "+1.0° IMU Offset\nMax |Y| Drift",
    ]
    pid_vals = [p_tail_vel * 1000.0, p_peak, p_hold_vel_rms, p_i_mean * 1000.0, p_max_drift]
    lqi_vals = [l_tail_vel * 1000.0, l_peak, l_hold_vel_rms, l_i_mean * 1000.0, l_max_drift]
    units = [" mm/s", "°", " mm/s", " mA", " cm"]

    pct_lqi = [(lv / pv * 100.0) if pv > 1e-9 else 100.0 for pv, lv in zip(pid_vals, lqi_vals, strict=True)]
    y_idx = np.arange(len(metric_labels))

    ax.barh(y_idx + 0.17, [100.0] * len(metric_labels), height=0.30, color=COLOR_PID, alpha=0.50, label="Cascade PID (100% Ref.)")
    bars = ax.barh(
        y_idx - 0.17,
        pct_lqi,
        height=0.30,
        color=[COLOR_LQI if p <= 100.0 else PALETTE["amber"] for p in pct_lqi],
        alpha=0.90,
        label="5-State LQI (% of PID; Lower = Better)",
    )
    ax.axvline(100.0, color=COLOR_REF, ls="--", lw=1.0)
    ax.set_yticks(y_idx)
    ax.set_yticklabels(metric_labels, fontsize=8.3)
    ax.set_ylim(4.65, -1.25)
    max_pct = max([100.0, *pct_lqi])
    ax.set_xlim(0.0, max_pct * 1.58)
    ax.set_xlabel("Relative Metric Value vs. Cascade PID (%)", fontweight="bold")
    ax.set_title("Quantitative Performance Summary (Webots: PID → LQI)", fontsize=10.5)
    ax.legend(loc="upper center", ncol=2, fontsize=7.8)
    style_axes(ax, grid_axis="x")

    for bar, pv, lv, u, pct in zip(bars, pid_vals, lqi_vals, units, pct_lqi, strict=True):
        fmt = ".0f" if u == " mA" else ".2f"
        txt = f"{pv:{fmt}}{u} -> {lv:{fmt}}{u} ({pct:.0f}%)"
        txt_x = max(bar.get_width(), 100.0) + max_pct * 0.03
        ax.text(
            txt_x,
            bar.get_y() + bar.get_height() / 2.0 + 0.15,
            txt,
            va="center",
            ha="left",
            fontsize=7.8,
            fontweight="bold",
        )

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    out_path = FIG_DIR / "pid_vs_lqi_comparison.png"
    safe_savefig(fig, out_path)
    return out_path


def main() -> None:
    print("Running Webots Cascade PID vs. 5-State LQI benchmark...")
    pid_traces = run_controller_suite("pid", 1350)
    lqi_traces = run_controller_suite("lqi", 1360)
    out = plot_pid_vs_lqi(pid_traces, lqi_traces)
    print(f"[OK] Saved PID vs. LQI figure: {out}")


if __name__ == "__main__":
    main()
