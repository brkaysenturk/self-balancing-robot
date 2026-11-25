#!/usr/bin/env python3
"""
================================================================================
MODULE: CONTROLLER UPGRADE BEFORE / AFTER WEBOTS COMPARISON PLOTTER
================================================================================
Captures or loads pre-upgrade Webots validation traces (`--capture-only` /
`--before-dir`) and compares them against live Webots runs of the upgraded
PID, LQI, DOB, stiction, heading-hold, and bumpless-transfer controllers to
produce `analysis/figures/python/controller_upgrade_before_after.png`.
================================================================================
"""

import argparse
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
    COLOR_ACCENT,
    COLOR_REF,
    COLOR_SECONDARY,
    FIG_DIR,
    load_csv_columns,
    safe_savefig,
)
import simulation_runner as simulation  # noqa: E402

apply_thesis_style()

COLOR_BEFORE = PALETTE["crimson"]
COLOR_AFTER = PALETTE["navy"]

CLEARED_ENV_KEYS: tuple[str, ...] = (
    "TEST_INIT_POSE",
    "TEST_DRIVE_COMMANDS",
    "TEST_PUSH_COMMANDS",
    "DOMAIN_V_BATTERY",
    "DOMAIN_MASS_SCALE",
    "DOMAIN_PITCH_OFFSET_DEG",
    "DOMAIN_ENCODER_PPR",
    "PID_PARAMS_FILE",
    "PID_TRIM_GAIN",
    "LQI_GAINS_FILE",
    "DOB_PARAMS_FILE",
    "ROBOT_CONTROLLER",
    "ROBOT_ENABLE_DOB",
)

SCENARIOS: dict[str, tuple[int, dict[str, str]]] = {
    "pid_push": (
        2400,
        {
            "ROBOT_CONTROLLER": "pid",
            "ROBOT_ENABLE_DOB": "0",
            "TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5",
        },
    ),
    "lqi_drive_offset": (
        2200,
        {
            "ROBOT_CONTROLLER": "lqi",
            "ROBOT_ENABLE_DOB": "0",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "TEST_INIT_POSE": "0.0,-0.80,0.0",
            "TEST_DRIVE_COMMANDS": "250:W,750:SPACE,1250:S,1750:SPACE",
        },
    ),
    "mode_switch": (
        2200,
        {
            "ROBOT_CONTROLLER": "pid",
            "ROBOT_ENABLE_DOB": "0",
            "DOMAIN_PITCH_OFFSET_DEG": "1.5",
            "TEST_DRIVE_COMMANDS": "1200:M,1210:SPACE,1800:M,1810:SPACE",
        },
    ),
    "lqi_dob_offset": (
        2200,
        {
            "ROBOT_CONTROLLER": "lqi",
            "ROBOT_ENABLE_DOB": "1",
            "DOMAIN_PITCH_OFFSET_DEG": "2.0",
            "TEST_PUSH_COMMANDS": "600:1.5,1400:-1.5",
        },
    ),
    "pid_turns": (
        2200,
        {
            "ROBOT_CONTROLLER": "pid",
            "ROBOT_ENABLE_DOB": "0",
            "TEST_DRIVE_COMMANDS": "200:A,700:SPACE,1000:D,1500:SPACE",
        },
    ),
}


def run_suite_to_dir(out_dir: Path, base_port: int = 1330) -> dict[str, dict[str, dict[str, np.ndarray]]]:
    """Run all 5 Webots scenarios (Seed=42) and store eval + telemetry CSVs in out_dir."""
    webots_exe = simulation.get_webots_executable()
    world_path = PROJECT_ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"
    out_dir.mkdir(parents=True, exist_ok=True)

    traces: dict[str, dict[str, dict[str, np.ndarray]]] = {}
    for idx, (name, (steps, extra_env)) in enumerate(SCENARIOS.items()):
        ev_path = out_dir / f"{name}_eval.csv"
        tl_path = out_dir / f"{name}_telem.csv"
        env = os.environ.copy()
        for key in CLEARED_ENV_KEYS:
            env.pop(key, None)
        env.update(
            PYTHONDONTWRITEBYTECODE="1",
            PYTHONUTF8="1",
            PID_RANDOM_SEED="42",
            WEBOTS_TEST_STEPS=str(steps),
            PID_EVALUATION_PATH=str(ev_path),
            PID_LOG_PATH=str(tl_path),
        )
        env.update(extra_env)

        print(f"[WEBOTS] Running scenario '{name}' ({steps} steps)...", flush=True)
        res = subprocess.run(
            [
                webots_exe,
                f"--port={base_port + idx}",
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
            timeout=90,
        )
        if res.returncode != 0:
            raise RuntimeError(
                f"Webots scenario '{name}' failed (code={res.returncode}):\n"
                f"{res.stdout}\n{res.stderr}"
            )
        traces[name] = {
            "eval": load_csv_columns(ev_path),
            "telem": load_csv_columns(tl_path),
        }
    return traces


def load_traces_from_dir(trace_dir: Path) -> dict[str, dict[str, dict[str, np.ndarray]]]:
    """Load saved Webots evaluation and telemetry CSV traces from trace_dir."""
    if not trace_dir.is_dir():
        raise FileNotFoundError(f"Trace directory not found: {trace_dir}")
    traces: dict[str, dict[str, dict[str, np.ndarray]]] = {}
    for name in SCENARIOS:
        ev_path = trace_dir / f"{name}_eval.csv"
        tl_path = trace_dir / f"{name}_telem.csv"
        if not ev_path.is_file():
            raise FileNotFoundError(f"Missing evaluation trace: {ev_path}")
        entry: dict[str, dict[str, np.ndarray]] = {"eval": load_csv_columns(ev_path)}
        if tl_path.is_file():
            entry["telem"] = load_csv_columns(tl_path)
        traces[name] = entry
    return traces


def _voltage_slew_rms(ev: dict[str, np.ndarray]) -> float:
    dv = np.diff(np.column_stack([ev["left_volts"], ev["right_volts"]]), axis=0) / 0.01
    return float(np.sqrt(np.mean(dv**2))) if len(dv) else 0.0


def _cruise_vel_err_rms_mms(ev: dict[str, np.ndarray]) -> float:
    t = ev["time"]
    mask = ((t >= 4.0) & (t <= 7.5)) | ((t >= 14.0) & (t <= 17.5))
    err = ev["velocity"][mask] - ev["target"][mask]
    return float(np.sqrt(np.mean(err**2))) * 1000.0


def _tail_drift_rms_cm(ev: dict[str, np.ndarray]) -> float:
    t = ev["time"]
    mask = t >= 18.0
    return float(np.sqrt(np.mean((ev["position"][mask] * 100.0) ** 2)))


def _mode_switch_peak_step_v(ev: dict[str, np.ndarray]) -> float:
    t = ev["time"]
    v_avg = 0.5 * (ev["left_volts"] + ev["right_volts"])
    dv = np.abs(np.diff(v_avg))
    t_mid = t[1:]
    win = ((t_mid >= 11.85) & (t_mid <= 12.15)) | ((t_mid >= 17.85) & (t_mid <= 18.15))
    return float(np.max(dv[win])) if np.any(win) else 0.0


def plot_before_after(
    before: dict[str, dict[str, dict[str, np.ndarray]]],
    after: dict[str, dict[str, dict[str, np.ndarray]]],
) -> Path:
    """Create the 6-panel 300 DPI Before vs. After controller upgrade comparison figure."""
    fig, axes = plt.subplots(3, 2, figsize=(14.4, 12.6))
    fig.suptitle(
        "PID & LQI Controller Upgrades: Before vs. After Webots Comparison (Seed = 42)",
        fontsize=14,
        fontweight="bold",
        y=0.985,
    )

    # ------------------------------------------------------------------
    # Panel (0, 0): PID Push Recovery (Pitch Angle & Voltage Slew)
    # ------------------------------------------------------------------
    ax = axes[0, 0]
    b_psh = before["pid_push"]["eval"]
    a_psh = after["pid_push"]["eval"]
    b_slew = _voltage_slew_rms(b_psh)
    a_slew = _voltage_slew_rms(a_psh)
    b_peak = float(np.max(np.abs(b_psh["pitch"])))
    a_peak = float(np.max(np.abs(a_psh["pitch"])))

    ax.plot(
        b_psh["time"],
        b_psh["pitch"],
        color=COLOR_BEFORE,
        lw=1.3,
        ls="--",
        alpha=0.9,
        label=f"Before (Peak: {b_peak:.2f}°, Slew RMS: {b_slew:.1f} V/s)",
    )
    ax.plot(
        a_psh["time"],
        a_psh["pitch"],
        color=COLOR_AFTER,
        lw=1.55,
        label=f"After (Peak: {a_peak:.2f}°, Slew RMS: {a_slew:.1f} V/s)",
    )
    ax.axvline(5.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.axvline(14.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ymax = max(b_peak, a_peak, 2.0)
    ax.set_ylim(-ymax * 1.28, ymax * 1.45)
    ax.set_title("PID Push Recovery (±1.5 N Impulses, Speed-Gated Stiction)", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.1)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (0, 1): LQI Cruise Under +1.0° IMU Offset
    # ------------------------------------------------------------------
    ax = axes[0, 1]
    b_drv = before["lqi_drive_offset"]["eval"]
    a_drv = after["lqi_drive_offset"]["eval"]
    b_vel_rms = _cruise_vel_err_rms_mms(b_drv)
    a_vel_rms = _cruise_vel_err_rms_mms(a_drv)

    ax.plot(
        a_drv["time"],
        a_drv["target"],
        color=COLOR_REF,
        ls=":",
        lw=1.3,
        label="Target Velocity (m/s)",
    )
    ax.plot(
        b_drv["time"],
        b_drv["velocity"],
        color=COLOR_BEFORE,
        lw=1.35,
        ls="--",
        alpha=0.9,
        label=f"Before: No Drive Trim (Cruise Err RMS: {b_vel_rms:.1f} mm/s)",
    )
    ax.plot(
        a_drv["time"],
        a_drv["velocity"],
        color=COLOR_AFTER,
        lw=1.6,
        label=f"After: Drive Integral Active (Cruise Err RMS: {a_vel_rms:.1f} mm/s)",
    )
    ax.set_ylabel("Linear Velocity (m/s)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylim(-0.28, 0.30)
    ax.set_title("LQI Cruise Tracking Under +1.0° IMU Offset", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.0)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 0): Live PID <-> LQI Mode Switch Under +1.5° Offset
    # ------------------------------------------------------------------
    ax = axes[1, 0]
    b_sw = before["mode_switch"]["eval"]
    a_sw = after["mode_switch"]["eval"]
    b_step = _mode_switch_peak_step_v(b_sw)
    a_step = _mode_switch_peak_step_v(a_sw)

    b_mask = (b_sw["time"] >= 11.2) & (b_sw["time"] <= 19.2)
    a_mask = (a_sw["time"] >= 11.2) & (a_sw["time"] <= 19.2)
    b_v = 0.5 * (b_sw["left_volts"][b_mask] + b_sw["right_volts"][b_mask])
    a_v = 0.5 * (a_sw["left_volts"][a_mask] + a_sw["right_volts"][a_mask])

    ax.plot(
        b_sw["time"][b_mask],
        b_v,
        color=COLOR_BEFORE,
        lw=1.35,
        ls="--",
        alpha=0.9,
        label=f"Before: KP_VOLT Mismatch (Max |dV| Step: {b_step:.2f} V)",
    )
    ax.plot(
        a_sw["time"][a_mask],
        a_v,
        color=COLOR_AFTER,
        lw=1.6,
        label=f"After: Exact Bumpless Sync (Max |dV| Step: {a_step:.2f} V)",
    )
    ax.axvline(12.0, color=COLOR_SECONDARY, ls=":", lw=1.1, label="PID -> LQI (12.0 s) & LQI -> PID (18.0 s)")
    ax.axvline(18.0, color=COLOR_SECONDARY, ls=":", lw=1.1)
    ax.set_ylabel("Mean Motor Voltage (V)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    v_lim = max(float(np.max(np.abs(b_v))), float(np.max(np.abs(a_v))), 1.5)
    ax.set_ylim(-v_lim * 1.25, v_lim * 1.40)
    ax.set_title("Live PID <-> LQI Bumpless Transfer Under +1.5° Offset", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=7.9)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 1): LQI + DOB Under +2.0° IMU Offset
    # ------------------------------------------------------------------
    ax = axes[1, 1]
    b_dob = before["lqi_dob_offset"]["eval"]
    a_dob = after["lqi_dob_offset"]["eval"]
    b_drift_cm = b_dob["position"] * 100.0
    a_drift_cm = a_dob["position"] * 100.0
    b_max_drift = float(np.max(np.abs(b_drift_cm)))
    a_max_drift = float(np.max(np.abs(a_drift_cm)))
    b_tail_drift = _tail_drift_rms_cm(b_dob)
    a_tail_drift = _tail_drift_rms_cm(a_dob)

    ax.plot(
        b_dob["time"],
        b_drift_cm,
        color=COLOR_BEFORE,
        lw=1.4,
        ls="--",
        alpha=0.9,
        label=f"Before (Peak |Y|: {b_max_drift:.1f} cm, Final 4 s RMS: {b_tail_drift:.2f} cm)",
    )
    ax.plot(
        a_dob["time"],
        a_drift_cm,
        color=COLOR_AFTER,
        lw=1.65,
        label=f"After: Offset-Rel QSteady + 0.50x DOB Coord (Peak: {a_max_drift:.1f} cm, Final 4 s: {a_tail_drift:.2f} cm)",
    )
    ax.axvline(6.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.axvline(14.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Position Drift Y (cm)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    y_abs = max(b_max_drift, a_max_drift, 12.0)
    ax.set_ylim(-y_abs * 1.25, y_abs * 1.35)
    ax.set_title("LQI + DOB Position Stability Under +2.0° IMU Offset & ±1.5 N Push", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=7.8)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (2, 0): Differential PI Turning & Post-Turn Hold
    # ------------------------------------------------------------------
    ax = axes[2, 0]
    b_trn = before["pid_turns"]["eval"]
    a_trn = after["pid_turns"]["eval"]
    b_yaw_deg = np.degrees(b_trn["yaw_rate"])
    a_yaw_deg = np.degrees(a_trn["yaw_rate"])
    a_tgt_deg = np.degrees(a_trn["yaw_target"])
    b_yaw_rms = float(np.sqrt(np.mean((b_yaw_deg - np.degrees(b_trn["yaw_target"])) ** 2)))
    a_yaw_rms = float(np.sqrt(np.mean((a_yaw_deg - a_tgt_deg) ** 2)))

    ax.plot(a_trn["time"], a_tgt_deg, color=COLOR_REF, ls=":", lw=1.3, label="Reference Yaw Rate (deg/s)")
    ax.plot(
        b_trn["time"],
        b_yaw_deg,
        color=COLOR_BEFORE,
        lw=1.3,
        ls="--",
        alpha=0.9,
        label=f"Before (Yaw RMS Err: {b_yaw_rms:.2f} deg/s)",
    )
    ax.plot(
        a_trn["time"],
        a_yaw_deg,
        color=COLOR_AFTER,
        lw=1.6,
        label=f"After: Heading Hold + Headroom Fix (Yaw RMS Err: {a_yaw_rms:.2f} deg/s)",
    )
    ax.set_ylabel("Yaw Rate (deg/s)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    y_max_yaw = max(float(np.max(np.abs(b_yaw_deg))), float(np.max(np.abs(a_yaw_deg))), 40.0)
    ax.set_ylim(-y_max_yaw * 1.30, y_max_yaw * 1.35)
    ax.set_title("Differential PI Turning & Straight-Line Heading Hold", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=7.9)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (2, 1): Quantitative Improvement Summary (Before = 100%)
    # ------------------------------------------------------------------
    ax = axes[2, 1]
    metric_labels = [
        "PID Push\nVoltage Slew RMS",
        "LQI +1.0° Drive\nCruise Vel Err RMS",
        "PID<->LQI Switch\nPeak Voltage Step",
        "LQI+DOB +2.0°\nFinal 4 s |Y| RMS",
    ]
    before_vals = [b_slew, b_vel_rms, b_step, b_tail_drift]
    after_vals = [a_slew, a_vel_rms, a_step, a_tail_drift]
    units = [" V/s", " mm/s", " V", " cm"]

    pct_after = [
        (av / bv * 100.0) if bv > 1e-9 else 100.0
        for bv, av in zip(before_vals, after_vals, strict=True)
    ]

    y_idx = np.arange(len(metric_labels))
    bar_colors = [COLOR_AFTER if pct <= 100.0 else COLOR_ACCENT for pct in pct_after]
    ax.barh(
        y_idx + 0.17,
        [100.0] * len(metric_labels),
        height=0.30,
        color=COLOR_BEFORE,
        alpha=0.55,
        label="Before (100% Baseline)",
    )
    bars = ax.barh(
        y_idx - 0.17,
        pct_after,
        height=0.30,
        color=bar_colors,
        alpha=0.90,
        label="After (% of Before; Lower = Better)",
    )
    ax.axvline(100.0, color=COLOR_REF, ls="--", lw=1.0)
    ax.set_yticks(y_idx)
    ax.set_yticklabels(metric_labels, fontsize=8.6)
    ax.set_ylim(3.6, -1.15)
    max_pct = max([100.0, *pct_after])
    ax.set_xlim(0.0, max_pct * 2.05)
    ax.set_xlabel("Relative Error / Effort vs. Before (%)", fontweight="bold")
    ax.set_title("Quantitative Improvement Summary (Real Webots: Before -> After)", fontsize=10.5)
    ax.legend(loc="upper center", ncol=2, fontsize=7.9)
    style_axes(ax, grid_axis="x")

    print("\n=== BEFORE vs. AFTER WEBOTS QUANTITATIVE SUMMARY ===", flush=True)
    peak_pct = (a_max_drift / b_max_drift * 100.0) if b_max_drift > 1e-9 else 100.0
    print(
        f"  {'LQI+DOB +2.0° Peak |Y| Drift (info)':36s}: "
        f"{b_max_drift:.2f} cm -> {a_max_drift:.2f} cm ({peak_pct:.1f}%)",
        flush=True,
    )
    for bar, lbl, bv, av, u, pct in zip(
        bars, metric_labels, before_vals, after_vals, units, pct_after, strict=True
    ):
        fmt = ".2f" if u in (" V", " cm") else ".1f"
        clean_lbl = lbl.replace("\n", " ")
        print(f"  {clean_lbl:36s}: {bv:{fmt}}{u} -> {av:{fmt}}{u} ({pct:.1f}%)", flush=True)
        txt = f"{bv:{fmt}}{u} -> {av:{fmt}}{u} ({pct:.0f}%)"
        txt_x = max(bar.get_width(), 100.0) + max_pct * 0.03
        ax.text(
            txt_x,
            bar.get_y() + bar.get_height() / 2.0 + 0.15,
            txt,
            va="center",
            ha="left",
            fontsize=8.0,
            fontweight="bold",
        )

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    out_path = FIG_DIR / "controller_upgrade_before_after.png"
    safe_savefig(fig, out_path)
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Controller Upgrade Before/After Webots Comparison")
    parser.add_argument(
        "--capture-only",
        type=Path,
        default=None,
        help="Capture current Webots traces into this directory and exit",
    )
    parser.add_argument(
        "--before-dir",
        type=Path,
        default=None,
        help="Directory containing pre-upgrade ('before') Webots traces",
    )
    args = parser.parse_args()

    if args.capture_only:
        run_suite_to_dir(args.capture_only, base_port=1330)
        print(f"[OK] Captured baseline traces to: {args.capture_only}")
        return

    if not args.before_dir:
        parser.error("Provide either --capture-only <dir> or --before-dir <dir>.")

    before = load_traces_from_dir(args.before_dir)
    with tempfile.TemporaryDirectory(prefix="after_traces_") as td:
        after_dir = Path(td)
        after = run_suite_to_dir(after_dir, base_port=1340)
        out_path = plot_before_after(before, after)
        print(f"[OK] Saved before/after figure: {out_path}")


if __name__ == "__main__":
    main()
