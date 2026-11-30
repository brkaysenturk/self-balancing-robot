#!/usr/bin/env python3
"""
================================================================================
MODULE: BEFORE / AFTER WEBOTS PERFORMANCE COMPARISON PLOTTER
================================================================================
Compares pre-upgrade Webots validation traces (`--before-dir`, `BEFORE_TRACES_DIR`,
or `--before-git-ref` e.g. `5b7b70c`) against live Webots runs of the current
system to produce the 300 DPI thesis figure `before_after_comparison.png`.
================================================================================
"""

import argparse
import io
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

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
    run_webots_scenarios,
    safe_savefig,
)
import simulation_runner as simulation  # noqa: E402

apply_thesis_style()

COLOR_BEFORE = PALETTE["crimson"]
COLOR_AFTER = PALETTE["navy"]


def load_before_traces(before_dir: Path) -> dict[str, dict[str, dict[str, np.ndarray]]]:
    """Load baseline ('before') Webots traces from the specified directory."""
    if not before_dir.exists():
        raise FileNotFoundError(
            f"Before-traces directory not found: {before_dir}. "
            "Specify --before-dir, --before-git-ref, or BEFORE_TRACES_DIR."
        )

    required = {
        "push": ("push_eval.csv", "push_telem.csv"),
        "driving": ("driving_eval.csv", None),
        "turns": ("turns_eval.csv", None),
        "rob_imu_offset": ("rob_imu_offset_eval.csv", None),
        "homing": ("homing_eval.csv", None),
    }
    traces: dict[str, dict[str, dict[str, np.ndarray]]] = {}
    for key, (eval_name, telem_name) in required.items():
        eval_path = before_dir / eval_name
        if not eval_path.exists():
            raise FileNotFoundError(f"Missing baseline evaluation trace: {eval_path}")
        entry: dict[str, dict[str, np.ndarray]] = {
            "eval": load_csv_columns(eval_path),
        }
        if telem_name is not None:
            telem_path = before_dir / telem_name
            if not telem_path.exists():
                raise FileNotFoundError(f"Missing baseline telemetry trace: {telem_path}")
            entry["telem"] = load_csv_columns(telem_path)
        traces[key] = entry
    return traces


def run_before_git_ref(git_ref: str, base_port: int = 1320) -> dict[str, dict[str, dict[str, np.ndarray]]]:
    """Materialize a historical git revision in a temp directory and run its Webots traces."""
    webots_exe = simulation.get_webots_executable()
    archive_bytes = subprocess.check_output(
        ["git", "-C", str(PROJECT_ROOT), "archive", "--format=zip", git_ref],
    )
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

    traces: dict[str, dict[str, dict[str, np.ndarray]]] = {}
    with tempfile.TemporaryDirectory() as td:
        repo_dir = Path(td) / "baseline_repo"
        repo_dir.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(archive_bytes)) as zf:
            zf.extractall(repo_dir)

        world_path = repo_dir / "webots" / "worlds" / "self_balancing_robot.wbt"
        if not world_path.exists():
            world_path = repo_dir / "webots" / "worlds" / "webots_self_balancing_robot.wbt"
        out_root = Path(td) / "traces"
        out_root.mkdir(parents=True, exist_ok=True)

        for idx, (name, (steps, extra_env)) in enumerate(specs.items()):
            ev_path = out_root / f"{name}_eval.csv"
            tl_path = out_root / f"{name}_telem.csv"
            env = os.environ.copy()
            env.update(
                PYTHONUTF8="1",
                PID_RANDOM_SEED="42",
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
                "ROBOT_CONTROLLER",
                "ROBOT_ENABLE_DOB",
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
                cwd=repo_dir,
                env=env,
                capture_output=True,
                text=True,
                encoding="utf-8",
                errors="replace",
                timeout=90,
                check=True,
                creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0) if os.name == "nt" else 0,
            )
            entry: dict[str, dict[str, np.ndarray]] = {"eval": load_csv_columns(ev_path)}
            if name == "push":
                entry["telem"] = load_csv_columns(tl_path)
            traces[name] = entry
    return traces


def plot_before_after_comparison(
    before: dict[str, dict[str, dict[str, np.ndarray]]],
    after: dict[str, dict[str, dict[str, np.ndarray]]],
) -> Path:
    """Plot the 6-panel Webots Before vs. After engineering upgrade comparison figure."""
    fig, axes = plt.subplots(3, 2, figsize=(14.2, 12.4))
    fig.suptitle(
        "System Engineering Upgrades: Before vs. After Real Webots Comparison (Seed = 42)",
        fontsize=14,
        fontweight="bold",
        y=0.985,
    )

    # ------------------------------------------------------------------
    # Panel (0, 0): Sensor Fusion (Estimation Error Under ±1.5 N Push)
    # ------------------------------------------------------------------
    ax = axes[0, 0]
    b_tm = before["push"]["telem"]
    a_tm = after["push"]["telem"]
    b_mask = b_tm["time_s"] <= 22.0
    a_mask = a_tm["time_s"] <= 22.0
    b_err = np.abs(b_tm["pitch_deg"][b_mask] - b_tm["pitch_est_deg"][b_mask])
    a_err = np.abs(a_tm["pitch_deg"][a_mask] - a_tm["pitch_est_deg"][a_mask])
    b_rmse = float(np.sqrt(np.mean(b_err**2)))
    a_rmse = float(np.sqrt(np.mean(a_err**2)))

    ax.plot(
        b_tm["time_s"][b_mask],
        b_err,
        color=COLOR_BEFORE,
        lw=1.3,
        ls="--",
        alpha=0.9,
        label=f"Before: Complementary Filter (RMSE: {b_rmse:.4f}°)",
    )
    ax.plot(
        a_tm["time_s"][a_mask],
        a_err,
        color=COLOR_AFTER,
        lw=1.5,
        label=f"After: 2-State Kalman + Arm Comp (RMSE: {a_rmse:.4f}°)",
    )
    ax.axvline(5.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.axvline(17.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("|Actual - Estimated| (deg)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylim(0.0, max(float(np.max(b_err)), float(np.max(a_err)), 0.1) * 1.32)
    ax.set_title("Sensor Fusion: Pitch Estimation Error During ±1.5 N Push", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.3)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (0, 1): Position Drift Under +1.0° IMU Mounting Offset
    # ------------------------------------------------------------------
    ax = axes[0, 1]
    b_off = before["rob_imu_offset"]["eval"]
    a_off = after["rob_imu_offset"]["eval"]
    b_drift_cm = b_off["position"] * 100.0
    a_drift_cm = a_off["position"] * 100.0
    b_max_drift = float(np.max(np.abs(b_drift_cm)))
    a_max_drift = float(np.max(np.abs(a_drift_cm)))

    ax.plot(
        b_off["time"],
        b_drift_cm,
        color=COLOR_BEFORE,
        lw=1.5,
        ls="--",
        label=f"Before: Hard Position Anchor (Max |Y|: {b_max_drift:.1f} cm)",
    )
    ax.plot(
        a_off["time"],
        a_drift_cm,
        color=COLOR_AFTER,
        lw=1.7,
        label=f"After: Hysteresis + Pitch Trim (Max |Y|: {a_max_drift:.1f} cm)",
    )
    ax.axhline(15.0, color=COLOR_SECONDARY, ls=":", lw=1.0, alpha=0.8)
    ax.axhline(-15.0, color=COLOR_SECONDARY, ls=":", lw=1.0, alpha=0.8)
    ax.set_ylabel("Position Drift Y (cm)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    y_max = max(b_max_drift, a_max_drift, 20.0)
    ax.set_ylim(-y_max * 0.18, y_max * 1.25)
    ax.set_title("Robustness: Position Stability Under +1.0° IMU Offset", fontsize=10.5)
    ax.legend(loc="upper left", fontsize=8.3)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 0): Module B Cruise and 3 s Stationary Position Hold
    # ------------------------------------------------------------------
    ax = axes[1, 0]
    b_drv = before["driving"]["eval"]
    a_drv = after["driving"]["eval"]
    b_pos_rel = b_drv["position"] - b_drv["position"][0]
    a_pos_rel = a_drv["position"] - a_drv["position"][0]

    b_stop = (b_drv["time"] >= 13.0) & (b_drv["time"] < 16.0)
    a_stop = (a_drv["time"] >= 13.0) & (a_drv["time"] < 16.0)
    b_hold_vel_rms = float(np.sqrt(np.mean(b_drv["velocity"][b_stop] ** 2)))
    a_hold_vel_rms = float(np.sqrt(np.mean(a_drv["velocity"][a_stop] ** 2)))
    b_hold_dist = float(np.mean(b_pos_rel[b_stop]))
    a_hold_dist = float(np.mean(a_pos_rel[a_stop]))

    ax.axhspan(0.80, 1.20, color=COLOR_SECONDARY, alpha=0.14, label="Spec Target Band (0.80–1.20 m)")
    ax.axvspan(13.0, 16.0, color=PALETTE["amber"], alpha=0.14, label="3 s Hold Window (13–16 s)")
    ax.plot(
        b_drv["time"],
        b_pos_rel,
        color=COLOR_BEFORE,
        lw=1.5,
        ls="--",
        label=f"Before ({b_hold_dist:.3f} m | Hold RMS: {b_hold_vel_rms * 1000:.1f} mm/s)",
    )
    ax.plot(
        a_drv["time"],
        a_pos_rel,
        color=COLOR_AFTER,
        lw=1.7,
        label=f"After ({a_hold_dist:.3f} m | Hold RMS: {a_hold_vel_rms * 1000:.1f} mm/s)",
    )
    ax.set_ylabel("Travel Distance (m)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    ax.set_ylim(-0.15, max(float(np.max(b_pos_rel)), float(np.max(a_pos_rel)), 1.25) * 1.28)
    ax.set_title("Module B: Forward/Reverse Cruise and 3 s Stationary Hold", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=7.9)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 1): In-Place Differential PI Turning Control
    # ------------------------------------------------------------------
    ax = axes[1, 1]
    b_trn = before["turns"]["eval"]
    a_trn = after["turns"]["eval"]
    b_yaw_tgt_deg = np.degrees(b_trn["yaw_target"])
    b_yaw_deg = np.degrees(b_trn["yaw_rate"])
    a_yaw_tgt_deg = np.degrees(a_trn["yaw_target"])
    a_yaw_deg = np.degrees(a_trn["yaw_rate"])

    b_yaw_rms = float(np.sqrt(np.mean((b_yaw_deg - b_yaw_tgt_deg) ** 2)))
    a_yaw_rms = float(np.sqrt(np.mean((a_yaw_deg - a_yaw_tgt_deg) ** 2)))

    ax.plot(a_trn["time"], a_yaw_tgt_deg, color=COLOR_REF, ls=":", lw=1.3, label="Reference Yaw Rate (deg/s)")
    ax.plot(
        b_trn["time"],
        b_yaw_deg,
        color=COLOR_BEFORE,
        lw=1.3,
        ls="--",
        alpha=0.9,
        label=f"Before: Kp=0.45, Ki=2.50 (RMS: {b_yaw_rms:.2f} deg/s)",
    )
    from self_balancing_robot import CONFIG

    ax.plot(
        a_trn["time"],
        a_yaw_deg,
        color=COLOR_AFTER,
        lw=1.6,
        label=f"After: Kp={CONFIG.control.kp_turn:.2f}, Ki={CONFIG.control.ki_turn:.2f} (RMS: {a_yaw_rms:.2f} deg/s)",
    )
    ax.set_ylabel("Yaw Rate (deg/s)", fontweight="bold")
    ax.set_xlabel("Time (s)", fontweight="bold")
    y_abs = max(float(np.max(np.abs(b_yaw_deg))), float(np.max(np.abs(a_yaw_deg))), 40.0)
    ax.set_ylim(-y_abs * 1.30, y_abs * 1.30)
    ax.set_title("In-Place Differential Yaw Tracking (Left / Right PI)", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.2)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (2, 0): Autonomous IR Homing (2D S-Curve Trajectory)
    # ------------------------------------------------------------------
    ax = axes[2, 0]
    b_hom = before["homing"]["eval"]
    a_hom = after["homing"]["eval"]

    b_fx = (b_hom["position_x"] - 0.050 * np.sin(b_hom["yaw"])) * 100.0
    b_fy = b_hom["position"] + 0.050 * np.cos(b_hom["yaw"])
    a_fx = (a_hom["position_x"] - 0.050 * np.sin(a_hom["yaw"])) * 100.0
    a_fy = a_hom["position"] + 0.050 * np.cos(a_hom["yaw"])

    b_front_y = float(b_fy[-1])
    a_front_y = float(a_fy[-1])
    b_yaw_fin = abs(math.degrees(float(b_hom["yaw"][-1])))
    a_yaw_fin = abs(math.degrees(float(a_hom["yaw"][-1])))

    ax.plot(
        b_fx,
        b_fy,
        color=COLOR_BEFORE,
        lw=1.5,
        ls="--",
        label=f"Before: Legacy Homing (Front Y={b_front_y:.3f} m, |Yaw|={b_yaw_fin:.1f}°)",
    )
    ax.plot(
        a_fx,
        a_fy,
        color=COLOR_AFTER,
        lw=1.8,
        label=f"After: Sensor-Only TSOP2238 + TCRT5000 (Y={a_front_y:.3f} m, |Yaw|={a_yaw_fin:.1f}°)",
    )
    ax.axhline(1.453, color=COLOR_BEFORE, ls="-", lw=2.2, alpha=0.65, label="Dock Bumper Face (Y = 1.453 m)")
    ax.scatter([float(a_fx[0])], [float(a_fy[0])], color=COLOR_REF, marker="o", s=45, zorder=5, label="Initial Front Edge")
    ax.scatter([0.0], [1.453], color=COLOR_SECONDARY, marker="s", s=65, zorder=6, label="Dock Center (X=0, Y=1.453 m)")
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Front Bumper Y (m)", fontweight="bold")
    ax.set_xlabel("Front Bumper X (cm)", fontweight="bold")
    ax.set_xlim(-14.0, 14.0)
    ax.set_ylim(1.13, 1.49)
    ax.set_title("Module C: Sensor-Only 4-Bit S-Curve IR Docking (Zero Ground-Truth)", fontsize=10.5)
    ax.legend(loc="lower right", fontsize=7.5)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (2, 1): Quantitative Improvement Summary (Before = 100%)
    # ------------------------------------------------------------------
    ax = axes[2, 1]
    metric_labels = [
        "Sensor Fusion\nPitch RMSE",
        "+1.0° IMU Offset\nMax |Y| Drift",
        "3 s Stationary Hold\nSpeed RMS Jitter",
        "Differential Turn\nYaw RMS Error",
    ]
    before_vals = [b_rmse, b_max_drift, b_hold_vel_rms * 1000.0, b_yaw_rms]
    after_vals = [a_rmse, a_max_drift, a_hold_vel_rms * 1000.0, a_yaw_rms]
    units = ["°", " cm", " mm/s", " °/s"]

    pct_after = [
        (av / bv * 100.0) if bv > 1e-9 else 100.0
        for bv, av in zip(before_vals, after_vals, strict=True)
    ]

    y_idx = np.arange(len(metric_labels))
    bar_colors = [
        COLOR_AFTER if pct <= 100.0 else COLOR_ACCENT for pct in pct_after
    ]
    ax.barh(y_idx + 0.17, [100.0] * len(metric_labels), height=0.30, color=COLOR_BEFORE, alpha=0.55, label="Before (100% Baseline)")
    bars = ax.barh(y_idx - 0.17, pct_after, height=0.30, color=bar_colors, alpha=0.90, label="After (% of Before; Lower = Better)")
    ax.axvline(100.0, color=COLOR_REF, ls="--", lw=1.0)
    ax.set_yticks(y_idx)
    ax.set_yticklabels(metric_labels, fontsize=8.6)
    ax.set_ylim(3.6, -1.15)
    max_pct = max([100.0, *pct_after])
    ax.set_xlim(0.0, max_pct * 1.92)
    ax.set_xlabel("Relative Error / Drift vs. Before (%)", fontweight="bold")
    ax.set_title("Quantitative Improvement Summary (Real Webots: Before → After)", fontsize=10.5)
    ax.legend(loc="upper center", ncol=2, fontsize=7.9)
    style_axes(ax, grid_axis="x")

    for bar, bv, av, u, pct in zip(bars, before_vals, after_vals, units, pct_after, strict=True):
        fmt = ".3f" if u == "°" else (".1f" if u == " cm" else ".2f")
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
    out_path = FIG_DIR / "before_after_comparison.png"
    safe_savefig(fig, out_path)
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Before/After Webots thesis comparison plotter")
    parser.add_argument(
        "--before-dir",
        default=os.environ.get("BEFORE_TRACES_DIR"),
        help="Directory containing baseline ('before') Webots CSV traces",
    )
    parser.add_argument(
        "--before-git-ref",
        default=None,
        help="Optional git ref (e.g., 5b7b70c) to run live Webots baseline traces automatically",
    )
    args = parser.parse_args()
    if not args.before_dir and not args.before_git_ref:
        parser.error("Provide --before-dir, --before-git-ref, or BEFORE_TRACES_DIR.")

    if args.before_dir:
        before = load_before_traces(Path(args.before_dir))
    else:
        before = run_before_git_ref(args.before_git_ref)
    after = run_webots_scenarios()
    out_path = plot_before_after_comparison(before, after)
    print(f"[OK] Saved before/after figure: {out_path}")


if __name__ == "__main__":
    main()
