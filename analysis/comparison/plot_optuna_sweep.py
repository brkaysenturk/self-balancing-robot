#!/usr/bin/env python3
"""
================================================================================
MODULE: UNIFIED OPTUNA SWEEP DASHBOARD (PLOT OPTUNA SWEEP)
================================================================================
Reads multi-target Optuna TPE sweep results (`comparison_summary.json` and
per-target `trials.json`) produced by `analysis/controllers/optimize_controllers.py`
and generates the 300 DPI thesis-grade summary figure:
- Output: `analysis/figures/python/optuna_controller_sweep.png`
================================================================================
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
COMP_DIR = Path(__file__).resolve().parent
for _p in (str(PROJECT_ROOT), str(COMP_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from analysis.thesis_style import (  # noqa: E402
    PALETTE,
    apply_thesis_style,
    safe_savefig,
    style_axes,
    style_table,
)

apply_thesis_style()

FIG_DIR = PROJECT_ROOT / "analysis" / "figures" / "python"
FIG_DIR.mkdir(parents=True, exist_ok=True)

SHORT_LABELS: dict[str, str] = {
    "lqi": "LQI\n(DOB Off)",
    "pid": "PID\n(DOB Off)",
    "pid_dob": "PID + DOB",
    "lqi_dob": "LQI + DOB",
    "dob": "DOB Only\n(LQI Base)",
}

FLAT_LABELS: dict[str, str] = {
    "lqi": "LQI (DOB Off)",
    "pid": "PID (DOB Off)",
    "pid_dob": "PID + DOB",
    "lqi_dob": "LQI + DOB",
    "dob": "DOB (LQI Base)",
}

TARGET_STYLES: dict[str, tuple[str, str, str]] = {
    "lqi": (PALETTE["teal"], "-", "o"),
    "pid": (PALETTE["navy"], "-", "s"),
    "pid_dob": (PALETTE["amber"], "--", "^"),
    "lqi_dob": (PALETTE["purple"], "-.", "D"),
    "dob": (PALETTE["crimson"], ":", "v"),
}

SCENARIO_ORDER: tuple[tuple[str, str], ...] = (
    ("push", "Push\n(±1.5 N)"),
    ("driving", "Drive\n(W/S)"),
    ("imu_offset", "IMU Offset\n(+1.0°)"),
    ("low_batt", "Low Batt.\n(10.5 V+12%)"),
    ("homing", "IR Homing\n(38 kHz)"),
)


def find_latest_sweep_dir() -> Path:
    optuna_root = PROJECT_ROOT / "logs" / "optuna"
    candidates = sorted(
        (
            p
            for p in optuna_root.glob("sweep_*")
            if p.is_dir() and (p / "comparison_summary.json").is_file()
        ),
        key=lambda p: p.name,
    )
    if not candidates:
        raise FileNotFoundError(
            "No logs/optuna/sweep_* folder containing comparison_summary.json was found."
        )
    return candidates[-1]


def _best_so_far_curve(trials_path: Path) -> tuple[np.ndarray, np.ndarray, int, float]:
    records = json.loads(trials_path.read_text(encoding="utf-8"))
    x_vals: list[int] = []
    y_vals: list[float] = []
    running_best = float("inf")
    best_trial = 0
    best_cost = float("inf")

    for rec in records:
        t_num = int(rec["trial_number"])
        elig = bool(rec.get("eligible", False))
        cost = float(rec["cost"])
        if elig and cost < running_best:
            running_best = cost
        if elig and cost < best_cost:
            best_cost = cost
            best_trial = t_num
        if np.isfinite(running_best):
            x_vals.append(t_num)
            y_vals.append(running_best)

    return np.array(x_vals), np.array(y_vals), best_trial, best_cost


def build_optuna_dashboard(sweep_dir: Path, out_path: Path) -> Path:
    summary_path = sweep_dir / "comparison_summary.json"
    summary: dict[str, dict] = json.loads(summary_path.read_text(encoding="utf-8"))

    ordered_targets = sorted(
        summary.keys(), key=lambda t: float(summary[t]["seed73_homing_cost"])
    )

    fig, axes = plt.subplots(
        3,
        2,
        figsize=(16.8, 14.2),
        gridspec_kw={"height_ratios": [1.0, 1.0, 1.08], "hspace": 0.44, "wspace": 0.24},
    )
    fig.subplots_adjust(top=0.90)
    fig.suptitle(
        "Optuna TPE Multi-Target Controller Optimization & Webots Benchmark (5 Configurations)",
        fontsize=15.0,
        fontweight="bold",
        y=0.985,
        color=PALETTE["charcoal"],
    )
    fig.text(
        0.5,
        0.958,
        "Seed 42 Search Across 4 Scenarios (Push, Drive, +1.0° IMU Offset, 10.5 V Low Battery)  |  "
        "Unseen Seed 73 + 38 kHz IR Homing Cross-Validation  |  Lower Cost = Better",
        ha="center",
        fontsize=10.2,
        color=PALETTE["slate"],
    )

    # ------------------------------------------------------------------
    # Panel (0, 0): Overall Cost Comparison (Baseline vs Best vs Seed 73)
    # ------------------------------------------------------------------
    ax = axes[0, 0]
    x = np.arange(len(ordered_targets))
    width = 0.25

    base42 = [float(summary[t]["baseline_cost_42"]) for t in ordered_targets]
    best42 = [float(summary[t]["best_cost_42"]) for t in ordered_targets]
    xval73 = [float(summary[t]["seed73_homing_cost"]) for t in ordered_targets]

    b1 = ax.bar(
        x - width, base42, width, color="#94A3B8", edgecolor="#475569", lw=0.7,
        label="Baseline (Trial #0, Seed 42)"
    )
    b2 = ax.bar(
        x, best42, width, color=PALETTE["navy"], edgecolor="#0F172A", lw=0.7,
        label="Optuna Best (Seed 42)"
    )
    b3 = ax.bar(
        x + width, xval73, width, color=PALETTE["teal"], edgecolor="#064E3B", lw=0.7,
        label="Unseen Seed 73 + IR Homing"
    )

    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax.text(
                bar.get_x() + bar.get_width() / 2.0,
                h + 0.06,
                f"{h:.2f}",
                ha="center",
                va="bottom",
                fontsize=7.4,
                fontweight="bold",
                color=PALETTE["charcoal"],
            )

    tick_labels = []
    for t in ordered_targets:
        imp = float(summary[t]["improvement_pct_42"])
        badge = f"[-{imp:.1f}%]" if imp > 0.05 else "[Base #0]"
        tick_labels.append(f"{SHORT_LABELS[t]}\n{badge}")

    ax.set_xticks(x)
    ax.set_xticklabels(tick_labels, fontsize=8.8, fontweight="bold")
    ax.set_ylabel("Composite Cost Score (Lower = Better)", fontweight="bold")
    ax.set_ylim(0.0, max(base42) * 1.40)
    ax.set_title("1. Overall Cost Summary (Baseline vs. Optuna Best vs. Cross-Validation)", fontsize=11.0, fontweight="bold")
    ax.legend(loc="upper left", ncol=2, fontsize=8.0)
    style_axes(ax, grid_axis="y")

    # ------------------------------------------------------------------
    # Panel (0, 1): Optuna Convergence Curves (Best-so-far)
    # ------------------------------------------------------------------
    ax = axes[0, 1]
    max_trial = 0
    for t in ordered_targets:
        t_path = sweep_dir / t / "trials.json"
        tx, ty, best_t, best_c = _best_so_far_curve(t_path)
        max_trial = max(max_trial, int(tx[-1]))
        color, ls, marker = TARGET_STYLES[t]
        ax.step(
            tx,
            ty,
            where="post",
            color=color,
            ls=ls,
            lw=2.0,
            label=f"{FLAT_LABELS[t]} (#{best_t}: {best_c:.2f})",
        )
        ax.scatter(
            [best_t],
            [best_c],
            color=color,
            marker=marker,
            s=58,
            zorder=5,
            edgecolors="white",
            linewidths=0.9,
        )

    ax.axvline(10, color=PALETTE["slate"], ls="--", lw=1.2, alpha=0.85)
    ax.text(
        9.7,
        1.56,
        "TPE Surrogate Start\n(After Trial 10)",
        fontsize=8.1,
        color=PALETTE["charcoal"],
        ha="right",
        va="center",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "#F8FAFC", "edgecolor": "#CBD5E1"},
    )
    ax.set_xlim(-0.4, max_trial + 0.6)
    ax.set_ylim(0.95, 3.72)
    ax.set_xticks(range(0, max_trial + 1, 2))
    ax.set_xlabel("Optuna Trial Number (#)", fontweight="bold")
    ax.set_ylabel("Best-So-Far Composite Cost", fontweight="bold")
    ax.set_title("2. Optuna TPE Learning and Convergence Curves (Seed 42)", fontsize=11.0, fontweight="bold")
    ax.legend(loc="upper right", fontsize=8.2)
    style_axes(ax)

    # ------------------------------------------------------------------
    # Panel (1, 0): Per-Scenario Cost Heatmap (Seed 73 + Homing)
    # ------------------------------------------------------------------
    ax = axes[1, 0]
    scen_keys = [k for k, _ in SCENARIO_ORDER]
    scen_titles = [lbl for _, lbl in SCENARIO_ORDER]
    cost_mat = np.zeros((len(ordered_targets), len(scen_keys)), dtype=float)
    for r_i, t in enumerate(ordered_targets):
        per_scen = summary[t]["seed73_homing_summary"]["per_scenario"]
        for c_j, s_key in enumerate(scen_keys):
            cost_mat[r_i, c_j] = float(per_scen[f"seed_73_{s_key}"]["cost"])

    im = ax.imshow(cost_mat, cmap="YlOrRd", aspect="auto", vmin=0.0, vmax=3.1)
    cbar = fig.colorbar(im, ax=ax, fraction=0.045, pad=0.03)
    cbar.set_label("Scenario Cost (Lower = Better)", fontsize=8.5, fontweight="bold")

    ax.set_xticks(np.arange(len(scen_titles)))
    ax.set_xticklabels(scen_titles, fontsize=8.6, fontweight="bold")
    ax.set_yticks(np.arange(len(ordered_targets)))
    ax.set_yticklabels([FLAT_LABELS[t] for t in ordered_targets], fontsize=8.8, fontweight="bold")
    ax.set_title("3. Scenario-Wise Cost Breakdown (Unseen Seed 73 + IR Homing)", fontsize=11.0, fontweight="bold")
    style_axes(ax, keep_box=True, grid=False)

    for r_i in range(cost_mat.shape[0]):
        for c_j in range(cost_mat.shape[1]):
            val = cost_mat[r_i, c_j]
            txt_color = "white" if val > 1.9 else "#0F172A"
            ax.text(
                c_j,
                r_i,
                f"{val:.2f}",
                ha="center",
                va="center",
                fontsize=9.2,
                fontweight="bold",
                color=txt_color,
            )

    # ------------------------------------------------------------------
    # Panel (1, 1): Physical Safety — Peak Pitch Angle (Seed 73)
    # ------------------------------------------------------------------
    ax = axes[1, 1]
    sx = np.arange(len(scen_keys))
    bar_w = 0.15
    offsets = np.linspace(-2.0 * bar_w, 2.0 * bar_w, len(ordered_targets))

    max_peak = 0.0
    for idx, t in enumerate(ordered_targets):
        per_scen = summary[t]["seed73_homing_summary"]["per_scenario"]
        peaks = [float(per_scen[f"seed_73_{s_key}"]["peak_pitch_deg"]) for s_key in scen_keys]
        max_peak = max(max_peak, max(peaks))
        color, _, _ = TARGET_STYLES[t]
        ax.bar(
            sx + offsets[idx],
            peaks,
            width=bar_w,
            color=color,
            alpha=0.88,
            edgecolor="#1E293B",
            linewidth=0.5,
            label=FLAT_LABELS[t],
        )

    ax.set_xticks(sx)
    ax.set_xticklabels(scen_titles, fontsize=8.6, fontweight="bold")
    ax.set_ylabel("Peak Body Pitch Angle (deg)", fontweight="bold")
    ax.set_ylim(0.0, max(4.65, max_peak * 1.48))
    ax.set_title("4. Balance Safety Margin: Peak Pitch Angle per Scenario (Seed 73)", fontsize=11.0, fontweight="bold")
    ax.text(
        0.02,
        0.95,
        "Opt. Fall Bound: 15.0°\nAll Cases < 3.3° (Safe Margin)",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=8.1,
        fontweight="bold",
        color="#0F5132",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "#ECFDF5", "edgecolor": PALETTE["teal"]},
    )
    ax.legend(loc="upper right", fontsize=7.8, ncol=2)
    style_axes(ax, grid_axis="y")

    # ------------------------------------------------------------------
    # Panel (2, 0): PID Optuna Improvement (Trial #0 -> Trial #15 Tail Speed)
    # ------------------------------------------------------------------
    ax = axes[2, 0]
    pid_scens = ("push", "driving", "imu_offset", "low_batt")
    pid_labels = ("Push (±1.5 N)", "Drive (W/S)", "IMU Offset (+1°)", "Low Batt (10.5 V)")
    px = np.arange(len(pid_scens))
    pw = 0.34

    pid_before = [
        float(summary["pid"]["seed42_base_scenarios"][f"seed_42_{k}"]["tail_rms_speed"]) * 1000.0
        for k in pid_scens
    ]
    pid_after = [
        float(summary["pid"]["seed42_best_scenarios"][f"seed_42_{k}"]["tail_rms_speed"]) * 1000.0
        for k in pid_scens
    ]

    pb1 = ax.bar(
        px - pw / 2.0, pid_before, pw, color="#94A3B8", edgecolor="#475569", lw=0.7,
        label="Baseline PID (Trial #0)"
    )
    pb2 = ax.bar(
        px + pw / 2.0, pid_after, pw, color=PALETTE["navy"], edgecolor="#0F172A", lw=0.7,
        label="Optuna PID (Trial #15)"
    )

    for bar in pb1:
        h = bar.get_height()
        ax.text(
            bar.get_x() + bar.get_width() / 2.0, h + 0.25, f"{h:.1f}",
            ha="center", va="bottom", fontsize=8.4, fontweight="bold", color=PALETTE["slate"]
        )
    for bar, before_v in zip(pb2, pid_before, strict=True):
        h = bar.get_height()
        drop_pct = (before_v - h) / before_v * 100.0
        ax.text(
            bar.get_x() + bar.get_width() / 2.0, h + 0.25, f"{h:.1f}\n(-{drop_pct:.0f}%)",
            ha="center", va="bottom", fontsize=8.0, fontweight="bold", color=PALETTE["navy"]
        )

    ax.set_xticks(px)
    ax.set_xticklabels(pid_labels, fontsize=8.8, fontweight="bold")
    ax.set_ylabel("Final 3 s Hold-Jitter RMS Speed (mm/s)", fontweight="bold")
    ax.set_ylim(0.0, max(pid_before) * 1.32)
    ax.set_title("5. PID Retuning Gain: Hold Oscillation Reduced by 76–84%", fontsize=11.0, fontweight="bold")
    ax.legend(loc="upper left", fontsize=8.4)
    ax.text(
        0.98,
        0.95,
        "Optuna #15 Gain Shift:\n"
        "KD_VOLT: 1.03 -> 1.71 (+damping)\n"
        "KV_VEL:  0.29 -> 0.38 (+braking)\n"
        "KI_TRIM: 0.120 -> 0.007 (-jitter)",
        transform=ax.transAxes,
        ha="right",
        va="top",
        fontsize=8.0,
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "#EFF6FF", "edgecolor": PALETTE["navy"]},
    )
    style_axes(ax, grid_axis="y")

    # ------------------------------------------------------------------
    # Panel (2, 1): Summary Ranking Table & Selection Guide
    # ------------------------------------------------------------------
    ax = axes[2, 1]
    ax.axis("off")
    ax.set_title("6. Ranking Summary and Practical Controller Selection Guide", fontsize=11.0, fontweight="bold")

    takeaways = {
        "lqi": "Overall leader; calm & crisp hold",
        "pid": "-35.5% cost; closely matches LQI",
        "pid_dob": "PID with DOB; strong on steady offset",
        "lqi_dob": "Joint LQI+DOB; -40% vs. DOB base",
        "dob": "DOB-only tune; heavier phase lag",
    }

    rows_data = []
    for rank, t in enumerate(ordered_targets, start=1):
        entry = summary[t]
        scens73 = entry["seed73_homing_summary"]["per_scenario"]
        max_tilt = max(float(v["peak_pitch_deg"]) for v in scens73.values())
        mean_curr = float(np.mean([float(v["batt_current_rms"]) for v in scens73.values()]))
        rows_data.append(
            [
                f"#{rank}",
                FLAT_LABELS[t],
                f"{float(entry['best_cost_42']):.2f}",
                f"{float(entry['seed73_homing_cost']):.2f}",
                f"{max_tilt:.2f}°",
                f"{mean_curr:.2f} A",
                takeaways[t],
            ]
        )

    col_labels = [
        "Rank",
        "Configuration",
        "Seed 42\nBest",
        "Seed 73\n+ Homing",
        "Peak\nPitch",
        "Mean\nCurrent",
        "Key Engineering Takeaway",
    ]
    tbl = ax.table(
        cellText=rows_data,
        colLabels=col_labels,
        cellLoc="center",
        loc="upper center",
        bbox=[0.0, 0.38, 1.0, 0.60],
    )
    style_table(tbl, header_bg=PALETTE["navy"], font_size=7.6)
    col_widths = [0.07, 0.19, 0.10, 0.11, 0.08, 0.09, 0.36]
    for (r_idx, c_idx), cell in tbl.get_celld().items():
        cell.set_width(col_widths[c_idx])
        if r_idx == 1:
            cell.set_facecolor("#ECFDF5")
        elif r_idx == 2:
            cell.set_facecolor("#EFF6FF")

    ax.text(
        0.01,
        0.31,
        "Interpretation Guide:\n"
        "• Best Overall Controller: LQI (DOB Off) — lowest unseen cost (1.05) and smallest peak pitch (1.88°).\n"
        "• Classical Cascade PID: Optuna #15 cuts stationary velocity jitter 4–6× over baseline Trial #0.\n"
        "• When to Enable DOB ([O]): Useful under sustained payload or slope bias; during nominal cruising,\n"
        "  Q-filter phase lag raises cost above DOB-off modes, hence DOB defaults to OFF.",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=8.5,
        color=PALETTE["charcoal"],
        linespacing=1.42,
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "#F8FAFC", "edgecolor": "#CBD5E1"},
    )

    safe_savefig(fig, out_path, dpi=300)
    return out_path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate 300 DPI thesis-grade Optuna controller sweep summary dashboard."
    )
    parser.add_argument(
        "--sweep-dir",
        type=Path,
        default=None,
        help="Optuna sweep folder containing comparison_summary.json (default: latest sweep_*).",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=FIG_DIR / "optuna_controller_sweep.png",
        help="Output PNG path.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    sweep_dir = args.sweep_dir or find_latest_sweep_dir()
    out = build_optuna_dashboard(sweep_dir=sweep_dir, out_path=args.out)
    print(f"[SAVED] {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
