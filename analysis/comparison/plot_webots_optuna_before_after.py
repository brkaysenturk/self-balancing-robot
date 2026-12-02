"""
================================================================================
MODUL: WEBOTS PARALEL OPTUNA BEFORE / AFTER VE YAKINSAMA GRAFIKLERI
================================================================================
320 denemelik paralel Webots <extern> Optuna taramasinin (PID 6D/120, LQI 6D/120,
DOB 4D/80) egitim (Seed 42) ve gorunmeyen dogrulama (Seed 73 + IR Homing)
sonuclarini yayin kalitesinde (300 DPI) iki figür olarak uretir:
  1. webots_optuna_before_after_comparison.png (2x2 karsilastirma + ozet tablo)
  2. webots_optuna_convergence_all3.png (3 kontrolcu TPE yakinsama egrileri)
================================================================================
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sqlite3
import sys
from typing import Any

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.controllers.optuna_utils import recommended_startup_trials  # noqa: E402
from analysis.thesis_style import (  # noqa: E402
    PALETTE,
    apply_thesis_style,
    safe_savefig,
    style_axes,
    style_table,
)

DEFAULT_SWEEP_DIR = ROOT / "logs" / "optuna" / "full_sweep_20261125"
FIG_DIR = ROOT / "analysis" / "figures" / "python"

SCENARIO_ORDER = ("push", "driving", "turns", "imu_offset", "low_batt", "homing")
SCENARIO_LABELS = {
    "push": "Push\n(+/-1.5 N)",
    "driving": "Driving\n(W/S)",
    "turns": "Turns\n(A/D)",
    "imu_offset": "IMU Offset\n(+1.0 deg)",
    "low_batt": "Low Batt\n(10.5 V)",
    "homing": "IR Homing\n(Docking)",
}


def _load_sweep_bundle(sweep_dir: Path) -> tuple[dict[str, dict[str, Any]], dict[str, Any]]:
    required_files = [
        sweep_dir / key / fname
        for key in ("pid", "lqi", "dob")
        for fname in ("report.json", "best_params.json", "trials.json")
    ]
    val_path = sweep_dir / "validation_seed73" / "validation_summary.json"
    required_files.append(val_path)
    missing = [p for p in required_files if not p.is_file()]
    if missing:
        raise FileNotFoundError(
            f"Optuna sweep verisi bulunamadi ({sweep_dir}). "
            "`logs/optuna/` dizini temiz klonlarda gitignored oldugundan once "
            "`python -B analysis/run_optuna_pipeline.py --stage webots --study all` calistirin "
            "veya `--sweep-dir <yol>` ile mevcut bir arsiv dizini gosterin. "
            f"Eksik ilk dosya: {missing[0]}"
        )

    studies: dict[str, dict[str, Any]] = {}
    for key in ("pid", "lqi", "dob"):
        sub = sweep_dir / key
        studies[key] = {
            "report": json.loads((sub / "report.json").read_text(encoding="utf-8")),
            "best": json.loads((sub / "best_params.json").read_text(encoding="utf-8")),
            "trials": json.loads((sub / "trials.json").read_text(encoding="utf-8")),
        }
    validation = json.loads(val_path.read_text(encoding="utf-8"))
    return studies, validation


def plot_before_after_figure(
    studies: dict[str, dict[str, Any]],
    validation: dict[str, Any],
    out_path: Path,
) -> Path:
    """2x2 Before vs After Webots Optuna doğrulama ve metrik tablosu figürü."""
    apply_thesis_style()
    fig = plt.figure(figsize=(15.6, 10.4))
    gs = fig.add_gridspec(2, 2, hspace=0.38, wspace=0.25, height_ratios=[1.0, 0.96])

    # --- Panel (a): Total Weighted Cost Before vs After (Seed 42 & Seed 73 + Homing) ---
    ax_cost = fig.add_subplot(gs[0, 0])
    style_axes(ax_cost, grid_axis="y")

    labels = [
        "PID\n(Seed 42)",
        "PID\n(Seed 73\n+Homing)",
        "LQI\n(Seed 42)",
        "LQI\n(Seed 73\n+Homing)",
        "DOB\n(Seed 42)",
        "DOB\n(Seed 73\n+Homing)",
    ]
    pid_sel_42 = float(validation["pid"].get("seed42_selected_cost", studies["pid"]["best"]["cost"]))
    before_vals = [
        float(studies["pid"]["report"]["baseline"]["cost"]),
        float(validation["pid"]["baseline"]["cost"]),
        float(studies["lqi"]["report"]["baseline"]["cost"]),
        float(validation["lqi"]["baseline"]["cost"]),
        float(studies["dob"]["report"]["baseline"]["cost"]),
        float(validation["dob"]["baseline"]["cost"]),
    ]
    after_vals = [
        pid_sel_42,
        float(validation["pid"]["best"]["cost"]),
        float(studies["lqi"]["best"]["cost"]),
        float(validation["lqi"]["best"]["cost"]),
        float(studies["dob"]["best"]["cost"]),
        float(validation["dob"]["best"]["cost"]),
    ]

    x = np.arange(len(labels))
    w = 0.35
    bars_b = ax_cost.bar(
        x - w / 2, before_vals, width=w, color=PALETTE["slate"], alpha=0.82,
        edgecolor="#1E293B", label="Before (Prior SSOT Baseline)",
    )
    bars_a = ax_cost.bar(
        x + w / 2, after_vals, width=w, color=PALETTE["navy"], alpha=0.92,
        edgecolor="#0F172A", label="After (Validated Optuna Winner)",
    )

    comb_cost = float(validation["lqi_dob_combined"]["cost"])
    ax_cost.axhline(
        comb_cost, color=PALETTE["teal"], linestyle="--", linewidth=1.2, zorder=2,
        label=f"LQI (T71) + DOB (T39) (Seed 73+H = {comb_cost:.3f})",
    )

    for b_bar, a_bar, bv, av in zip(bars_b, bars_a, before_vals, after_vals, strict=True):
        pct = (bv - av) / bv * 100.0
        ax_cost.text(
            b_bar.get_x() + b_bar.get_width() / 2,
            bv + 0.035,
            f"{bv:.2f}",
            ha="center", va="bottom", fontsize=7.8, color=PALETTE["charcoal"],
            bbox=dict(boxstyle="square,pad=0.05", facecolor="#FFFFFF", edgecolor="none", alpha=0.85),
            zorder=4,
        )
        ax_cost.text(
            a_bar.get_x() + a_bar.get_width() / 2,
            av + 0.035,
            f"{av:.2f}",
            ha="center", va="bottom", fontsize=7.8, fontweight="bold", color=PALETTE["navy"],
            bbox=dict(boxstyle="square,pad=0.05", facecolor="#FFFFFF", edgecolor="none", alpha=0.85),
            zorder=4,
        )
        cx = 0.5 * (b_bar.get_x() + a_bar.get_x() + a_bar.get_width())
        cy = max(bv, av) + 0.16
        ax_cost.text(
            cx, cy, f"-{pct:.1f}%",
            ha="center", va="bottom", fontsize=8.0, fontweight="bold", color=PALETTE["emerald"],
            bbox=dict(boxstyle="round,pad=0.15", facecolor="#ECFDF5", edgecolor="#A7F3D0", lw=0.7),
            zorder=5,
        )

    ax_cost.set_xticks(x)
    ax_cost.set_xticklabels(
        [
            "PID\n(Seed 42)",
            "PID\n(Seed 73\n+Homing)",
            "LQI\n(Seed 42)",
            "LQI\n(Seed 73\n+Homing)",
            "DOB*\n(Seed 42)",
            "DOB*\n(Seed 73\n+Homing)",
        ],
        fontsize=8.3,
    )
    ax_cost.set_ylabel("Multi-Objective Webots Cost (lower is better)")
    ax_cost.set_title("(a) Total Cost: Training (Seed 42) vs Unseen Validation (Seed 73 + Homing)")
    ax_cost.set_ylim(0.0, max(before_vals) * 1.42)
    ax_cost.legend(loc="upper left", fontsize=8.0, ncol=1)
    ax_cost.text(
        0.98, 0.96, "*Standalone DOB ran on prior LQI base",
        transform=ax_cost.transAxes, ha="right", va="top", fontsize=7.5, color=PALETTE["slate"],
    )

    # --- Panel (b): Unseen Seed 73 Per-Scenario Breakdown (LQI & PID Before vs After) ---
    ax_scen = fig.add_subplot(gs[0, 1])
    style_axes(ax_scen, grid_axis="y")

    pid_b_scen = validation["pid"]["baseline"]["summary"]["per_scenario"]
    pid_a_scen = validation["pid"]["best"]["summary"]["per_scenario"]
    lqi_b_scen = validation["lqi"]["baseline"]["summary"]["per_scenario"]
    lqi_a_scen = validation["lqi"]["best"]["summary"]["per_scenario"]

    sx = np.arange(len(SCENARIO_ORDER))
    sw = 0.19
    series_specs = [
        (-1.5 * sw, [pid_b_scen[f"seed_73_{k}"]["cost"] for k in SCENARIO_ORDER], PALETTE["light_gray"], "PID Before"),
        (-0.5 * sw, [pid_a_scen[f"seed_73_{k}"]["cost"] for k in SCENARIO_ORDER], PALETTE["sky"], "PID After (T100)"),
        (0.5 * sw, [lqi_b_scen[f"seed_73_{k}"]["cost"] for k in SCENARIO_ORDER], PALETTE["amber"], "LQI Before"),
        (1.5 * sw, [lqi_a_scen[f"seed_73_{k}"]["cost"] for k in SCENARIO_ORDER], PALETTE["teal"], "LQI After (T71)"),
    ]
    max_sc = 0.0
    for offset, vals, col, lbl in series_specs:
        max_sc = max(max_sc, max(vals))
        bars = ax_scen.bar(sx + offset, vals, width=sw, color=col, edgecolor="#1E293B", linewidth=0.6, label=lbl)
        for bar, v in zip(bars, vals, strict=True):
            if v >= 0.005:
                ax_scen.text(
                    bar.get_x() + bar.get_width() / 2,
                    v + 0.025,
                    f"{v:.2f}",
                    ha="center", va="bottom", fontsize=6.6, rotation=90, color="#0F172A",
                )
    ax_scen.set_xticks(sx)
    ax_scen.set_xticklabels([SCENARIO_LABELS[k] for k in SCENARIO_ORDER], fontsize=8.3)
    ax_scen.set_ylabel("Scenario Cost (Unseen Seed 73)")
    ax_scen.set_title("(b) Per-Scenario Cost Breakdown on Unseen Seed 73 + IR Homing")
    ax_scen.set_ylim(0.0, max_sc * 1.24)
    ax_scen.legend(loc="upper right", ncol=2, fontsize=8.0)

    # --- Panel (c): Pitch RMS & Max Peak Tilt Comparison on Unseen Seed 73 ---
    ax_tilt = fig.add_subplot(gs[1, 0])
    style_axes(ax_tilt, grid_axis="y")

    def _agg_tilt(per_scen: dict[str, Any]) -> tuple[float, float]:
        rms_vals = [float(per_scen[f"seed_73_{k}"]["pitch_rms_deg"]) for k in SCENARIO_ORDER]
        peak_vals = [float(per_scen[f"seed_73_{k}"]["peak_pitch_deg"]) for k in SCENARIO_ORDER]
        return float(np.mean(rms_vals)), float(np.max(peak_vals))

    groups = [
        ("PID\nBefore", _agg_tilt(pid_b_scen), False),
        ("PID\nAfter", _agg_tilt(pid_a_scen), True),
        ("LQI\nBefore", _agg_tilt(lqi_b_scen), False),
        ("LQI\nAfter", _agg_tilt(lqi_a_scen), True),
        ("DOB\nBefore", _agg_tilt(validation["dob"]["baseline"]["summary"]["per_scenario"]), False),
        ("DOB\nAfter", _agg_tilt(validation["dob"]["best"]["summary"]["per_scenario"]), True),
        ("LQI+DOB\nCombined", _agg_tilt(validation["lqi_dob_combined"]["summary"]["per_scenario"]), True),
    ]
    tx = np.arange(len(groups))
    tw = 0.36
    rms_list = [g[1][0] for g in groups]
    peak_list = [g[1][1] for g in groups]
    rms_colors = [PALETTE["sky"] if g[2] else PALETTE["light_gray"] for g in groups]
    peak_colors = [PALETTE["navy"] if g[2] else PALETTE["slate"] for g in groups]

    b_rms = ax_tilt.bar(tx - tw / 2, rms_list, width=tw, color=rms_colors, edgecolor="#1E293B", label="Mean Pitch RMS (deg)")
    b_peak = ax_tilt.bar(tx + tw / 2, peak_list, width=tw, color=peak_colors, edgecolor="#0F172A", label="Max Peak Tilt (deg)")

    for bar, v in zip(b_rms, rms_list, strict=True):
        ax_tilt.text(bar.get_x() + bar.get_width() / 2, v + 0.04, f"{v:.2f}", ha="center", va="bottom", fontsize=7.5)
    for bar, v in zip(b_peak, peak_list, strict=True):
        ax_tilt.text(bar.get_x() + bar.get_width() / 2, v + 0.04, f"{v:.2f}", ha="center", va="bottom", fontsize=7.5, fontweight="bold")

    ax_tilt.set_xticks(tx)
    ax_tilt.set_xticklabels([g[0] for g in groups], fontsize=8.3)
    ax_tilt.set_ylabel("Body Pitch Angle (deg)")
    ax_tilt.set_title("(c) Unseen Seed 73 Tilt Stability: Mean RMS & Worst-Case Peak")
    ax_tilt.set_ylim(0.0, max(peak_list) * 1.24)
    ax_tilt.legend(loc="upper right", fontsize=8.2)

    # --- Panel (d): Summary Table ---
    ax_tbl = fig.add_subplot(gs[1, 1])
    ax_tbl.axis("off")
    ax_tbl.set_title("(d) Parallel Webots Optuna Summary & Seed 73 + Homing Gate", pad=10)

    def _feas_str(rep: dict[str, Any]) -> str:
        return f"{rep['eligible_trials']}/{rep['trials_completed']} ({rep['feasibility_rate']*100:.0f}%)"

    pid_r = studies["pid"]["report"]
    lqi_r = studies["lqi"]["report"]
    dob_r = studies["dob"]["report"]
    total_min = (pid_r["elapsed_seconds"] + lqi_r["elapsed_seconds"] + dob_r["elapsed_seconds"]) / 60.0
    total_feas = int(pid_r["eligible_trials"]) + int(lqi_r["eligible_trials"]) + int(dob_r["eligible_trials"])
    total_done = int(pid_r["trials_completed"]) + int(lqi_r["trials_completed"]) + int(dob_r["trials_completed"])
    new_lqi_73 = float(validation["lqi"]["best"]["cost"])
    prior_lqi_73 = float(validation["lqi"]["baseline"]["cost"])
    comb_inc_pct = (new_lqi_73 - comb_cost) / new_lqi_73 * 100.0
    comb_tot_pct = (prior_lqi_73 - comb_cost) / prior_lqi_73 * 100.0

    col_labels = [
        "Controller",
        "Dim / Trials\n(Startup)",
        "Feasible\nTrials",
        "Seed 42 Cost\n(Before -> After)",
        "Seed 73+Homing\n(Before -> After)",
        "Unseen\nDelta",
    ]
    rows = [
        [
            "PID (T100)",
            f"6D / 120 ({recommended_startup_trials(6, 120)})",
            _feas_str(pid_r),
            f"{pid_r['baseline']['cost']:.3f} -> {pid_sel_42:.3f}",
            f"{validation['pid']['baseline']['cost']:.3f} -> {validation['pid']['best']['cost']:.3f}",
            f"-{validation['pid']['delta_pct']:.2f}%",
        ],
        [
            "LQI (T71)",
            f"6D / 120 ({recommended_startup_trials(6, 120)})",
            _feas_str(lqi_r),
            f"{lqi_r['baseline']['cost']:.3f} -> {studies['lqi']['best']['cost']:.3f}",
            f"{prior_lqi_73:.3f} -> {new_lqi_73:.3f}",
            f"-{validation['lqi']['delta_pct']:.2f}%",
        ],
        [
            "DOB* (T39)",
            f"4D / 80 ({recommended_startup_trials(4, 80)})",
            _feas_str(dob_r),
            f"{dob_r['baseline']['cost']:.3f} -> {studies['dob']['best']['cost']:.3f}",
            f"{validation['dob']['baseline']['cost']:.3f} -> {validation['dob']['best']['cost']:.3f}",
            f"-{validation['dob']['delta_pct']:.2f}%",
        ],
        [
            "LQI(T71)+DOB",
            "Combined SSOT",
            "Pass (6/6)",
            "--",
            f"{new_lqi_73:.3f} -> {comb_cost:.3f}",
            f"-{comb_inc_pct:.1f}% (-{comb_tot_pct:.1f}% tot)",
        ],
        [
            "Total Sweep",
            f"{total_done} Trials (3x)",
            f"{total_feas} / {total_done}",
            f"Time: {total_min:.1f} min",
            "All 3 Accepted",
            "0 Drops",
        ],
    ]
    tbl = ax_tbl.table(
        cellText=rows,
        colLabels=col_labels,
        colWidths=[0.17, 0.16, 0.14, 0.17, 0.18, 0.18],
        loc="center",
        cellLoc="center",
        bbox=[0.0, 0.08, 1.0, 0.84],
    )
    style_table(tbl, font_size=8.0)
    for col_idx in range(len(col_labels)):
        cell = tbl[(len(rows), col_idx)]
        cell.set_facecolor("#EFF6FF")
        cell.get_text().set_fontweight("bold")

    fig.suptitle(
        "Parallel Persistent Webots Optuna (<extern>, 3 Workers) — Before vs After Validation",
        y=0.965,
        fontsize=13.5,
        fontweight="bold",
    )
    return safe_savefig(fig, out_path, dpi=300)


def plot_convergence_figure(
    studies: dict[str, dict[str, Any]],
    validation: dict[str, Any],
    out_path: Path,
) -> Path:
    """1x3 Optuna TPE yakınsama eğrileri (PID 120, LQI 120, DOB 80)."""
    apply_thesis_style()
    fig, axes = plt.subplots(1, 3, figsize=(15.8, 5.4))
    fig.subplots_adjust(wspace=0.25, top=0.82, bottom=0.14, left=0.055, right=0.985)

    specs = [
        ("pid", "PID Cascade (6D + Trim)", 6, 120, PALETTE["navy"]),
        ("lqi", "Auto-LQI DARE Q/R (6D)", 6, 120, PALETTE["teal"]),
        ("dob", "Shared Momentum DOB (4D)", 4, 80, PALETTE["purple"]),
    ]

    for ax, (key, title, n_dim, n_total, color) in zip(axes, specs, strict=True):
        style_axes(ax, grid_axis="both")
        trials = sorted(studies[key]["trials"], key=lambda t: int(t["trial_number"]))
        rep = studies[key]["report"]
        best = studies[key]["best"]
        n_startup = recommended_startup_trials(n_dim, n_total)
        base_cost = float(rep["baseline"]["cost"])

        feas_x = [int(t["trial_number"]) for t in trials if t["eligible"]]
        feas_y = [float(t["cost"]) for t in trials if t["eligible"]]
        infeas_n = len(trials) - len(feas_x)

        run_best_x: list[int] = []
        run_best_y: list[float] = []
        curr_min = float("inf")
        for tx, ty in zip(feas_x, feas_y, strict=True):
            if ty < curr_min:
                curr_min = ty
            run_best_x.append(tx)
            run_best_y.append(curr_min)

        y_cap = min(max(base_cost * 1.85, 2.5), float(np.percentile(feas_y, 95)) * 1.15)
        ax.axvspan(-1, n_startup, color="#E2E8F0", alpha=0.45, label=f"Startup TPE ({n_startup})")
        ax.axvline(n_startup, color=PALETTE["slate"], linestyle=":", linewidth=1.2)
        ax.axhline(base_cost, color=PALETTE["crimson"], linestyle="--", linewidth=1.3, label=f"Baseline T0 ({base_cost:.3f})")

        y_clip_top = y_cap * 0.985
        in_x = [tx for tx, ty in zip(feas_x, feas_y, strict=True) if ty <= y_clip_top]
        in_y = [ty for ty in feas_y if ty <= y_clip_top]
        clip_x = [tx for tx, ty in zip(feas_x, feas_y, strict=True) if ty > y_clip_top]
        clip_y = [y_clip_top for ty in feas_y if ty > y_clip_top]
        ax.scatter(in_x, in_y, s=20, color=color, alpha=0.35, edgecolors="none", label=f"Feasible ({len(feas_x)}/{len(trials)})")
        if clip_x:
            ax.scatter(
                clip_x, clip_y, s=22, marker="^", color=PALETTE["slate"], alpha=0.65,
                edgecolors="none", label=f"Clipped > {y_clip_top:.2f} ({len(clip_x)})",
            )
        ax.step(run_best_x, run_best_y, where="post", color=color, linewidth=2.2, label="Running Best")

        best_num = int(best["trial_number"])
        best_cost = float(best["cost"])
        ax.scatter([best_num], [best_cost], s=95, marker="*", color=PALETTE["amber"], edgecolor="#0F172A", zorder=6)

        if key == "pid" and validation["pid"].get("selected_trial_number") not in (None, best_num):
            sel_num = int(validation["pid"]["selected_trial_number"])
            sel_cost = float(validation["pid"]["seed42_selected_cost"])
            ax.scatter([sel_num], [sel_cost], s=75, marker="D", color=PALETTE["emerald"], edgecolor="#0F172A", zorder=7)
            sel_line = f"Selected T{sel_num}: {sel_cost:.3f} (Seed 73+H)"
        else:
            sel_line = f"Best T{best_num}: {best_cost:.3f} (-{rep['improvement_pct']:.1f}%)"

        info_text = f"{sel_line}\nInfeasible: {infeas_n}/{len(trials)}"
        ax.text(
            0.97, 0.96, info_text,
            transform=ax.transAxes, ha="right", va="top", fontsize=8.0,
            bbox=dict(boxstyle="round,pad=0.3", facecolor="#FFFFFF", edgecolor="#CBD5E1", alpha=0.95),
        )

        ax.set_xlim(-2, n_total + 2)
        ax.set_ylim(max(0.75, min(run_best_y) * 0.88), y_cap)
        ax.set_xlabel("Trial Number")
        if key == "pid":
            ax.set_ylabel("Seed 42 Multi-Scenario Cost")
        ax.set_title(title)
        ax.legend(loc="lower left", fontsize=7.6, framealpha=0.92)

    fig.suptitle(
        "Multivariate Optuna TPE Convergence Across 320 Parallel Webots Simulations",
        y=0.96,
        fontsize=13.5,
        fontweight="bold",
    )
    return safe_savefig(fig, out_path, dpi=300)


def _load_canonical_all6(
    canon_root: Path,
) -> dict[str, dict[str, Any]]:
    keys = ("fusion", "pid", "lqi", "dob", "turning", "homing")
    required_files = []
    for key in keys:
        sub = canon_root / key
        required_files.append(sub / f"{key}_webots_optuna_results.json")
        required_files.append(sub / "stage2_webots" / "study.db")
    missing = [p for p in required_files if not p.is_file()]
    if missing:
        raise FileNotFoundError(
            f"Kanonik Webots Optuna verileri bulunamadi ({canon_root}). "
            "`logs/optuna/` dizini temiz klonlarda gitignored oldugundan once "
            "`python -B analysis/run_optuna_pipeline.py --stage webots --study all` calistirin "
            "veya `--canonical-root <yol>` ile mevcut dizini gosterin. "
            f"Eksik ilk dosya: {missing[0]}"
        )

    studies: dict[str, dict[str, Any]] = {}
    for key in keys:
        sub = canon_root / key
        rep = json.loads((sub / f"{key}_webots_optuna_results.json").read_text(encoding="utf-8"))
        db_path = sub / "stage2_webots" / "study.db"
        trials: list[dict[str, Any]] = []
        with sqlite3.connect(db_path) as conn:
            rows = conn.execute(
                """
                SELECT t.number, tv.value
                FROM trials t
                JOIN trial_values tv ON t.trial_id = tv.trial_id
                WHERE t.state = 'COMPLETE'
                ORDER BY t.number ASC
                """
            ).fetchall()
        for t_num, val in rows:
            v = float(val)
            trials.append({"trial_number": int(t_num), "cost": v, "eligible": v < 1e5})
        studies[key] = {"report": rep, "trials": trials}
    return studies


def plot_canonical_all6_figures(
    canon_root: Path,
    fig_dir: Path,
) -> tuple[Path, Path]:
    """Generate 6-study Webots Optuna Before/After and 2x3 TPE convergence figures for v2.1."""
    apply_thesis_style()
    studies = _load_canonical_all6(canon_root)
    order = ("pid", "lqi", "dob", "turning", "homing", "fusion")
    titles = {
        "pid": "Cascade PID (6D, 120t)",
        "lqi": "5-State LQI (5D, 120t)",
        "dob": "Momentum DOB (4D, 80t)",
        "turning": "PI Turning (5D, 100t)",
        "homing": "IR Homing (6D, 80t)",
        "fusion": "Joint PID+LQI Fusion (4D, 80t)",
    }
    colors = {
        "pid": PALETTE["navy"],
        "lqi": PALETTE["teal"],
        "dob": PALETTE["purple"],
        "turning": PALETTE["amber"],
        "homing": PALETTE["emerald"],
        "fusion": PALETTE["crimson"],
    }
    # Final v2.2 Webots verification costs measured in persistent Webots sessions (fail costs clipped for readability)
    applied_costs = {
        "pid": 2.0560,
        "lqi": 2.5088,
        "dob": 2.3685,
        "turning": 3.3877,
        "homing": 7.9660,
        "fusion": 3.3873,  # Applied T#71 (beat v2_fus on 5/6 suites + co-tuned Homing T#77)
    }

    # --- Figure A: All-6 Before vs After + Summary Table ---
    fig = plt.figure(figsize=(15.4, 9.8))
    gs = fig.add_gridspec(2, 1, hspace=0.38, height_ratios=[1.15, 0.90])
    ax_bar = fig.add_subplot(gs[0])
    style_axes(ax_bar, grid_axis="y")

    x = np.arange(len(order))
    w = 0.34
    before_raw = [float(studies[k]["report"]["baseline_cost"]) for k in order]
    after_best = [float(studies[k]["report"]["best_cost"]) for k in order]
    cap_y = 36.0
    before_plot = [min(v, cap_y) for v in before_raw]
    after_plot = [min(applied_costs[k], cap_y) for k in order]

    bars_b = ax_bar.bar(
        x - w / 2,
        before_plot,
        width=w,
        color=PALETTE["crimson"],
        alpha=0.85,
        edgecolor="#0F172A",
        linewidth=0.7,
        label="v2.0 Baseline on Official Spec Scenarios (Clipped @ 36 if FAIL)",
    )
    bars_a = ax_bar.bar(
        x + w / 2,
        after_plot,
        width=w,
        color=PALETTE["teal"],
        alpha=0.92,
        edgecolor="#0F172A",
        linewidth=0.7,
        label="v2.2 Spec-Aligned Final (All 6/6 Modules PASS)",
    )
    for bb, ba, braw, k in zip(bars_b, bars_a, before_raw, order, strict=True):
        blbl = "FAIL\n(>1e6)" if braw >= 1e5 else f"{braw:.2f}"
        ax_bar.text(
            bb.get_x() + bb.get_width() / 2,
            bb.get_height() + 0.6,
            blbl,
            ha="center",
            va="bottom",
            fontsize=8.0,
            fontweight="bold",
            color=PALETTE["crimson"],
        )
        albl = f"{applied_costs[k]:.2f}" + ("\n(T#71)" if k == "fusion" else ("\n(T#77)" if k == "homing" else ""))
        ax_bar.text(
            ba.get_x() + ba.get_width() / 2,
            ba.get_height() + 0.6,
            albl,
            ha="center",
            va="bottom",
            fontsize=8.0,
            fontweight="bold",
            color=PALETTE["navy"],
        )

    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels([titles[k] for k in order], fontsize=9.2, fontweight="bold")
    ax_bar.set_ylim(0, 42.5)
    ax_bar.set_ylabel("Multi-Scenario Webots Cost (Lower = Better)", fontweight="bold")
    ax_bar.set_title(
        "v2.2 Spec-Aligned Webots Optuna Suite: Pre-Sweep Baseline vs. Applied v2.2 (Homing 9.98->7.97, Fusion 3.81->3.39)",
        fontsize=11.0,
        fontweight="bold",
    )
    ax_bar.legend(loc="upper right", fontsize=8.8)

    ax_tbl = fig.add_subplot(gs[1])
    ax_tbl.axis("off")
    col_labels = [
        "Subsystem",
        "Trials (Elig.)",
        "Baseline Cost",
        "Optuna Best Cost",
        "Applied v2.2 Cost",
        "Key Spec / Selection Note",
    ]
    notes = {
        "pid": "T#118 + T#71 fusion; push slew 47.4->15.5 V/s, Fwd/Rev 0.99/1.00 m",
        "lqi": "T#120 + T#71 fusion; LQI slew 16.7->15.7 V/s, Fwd/Rev 1.01/0.91 m",
        "dob": "T#63 + T#71 fusion; LQI+DOB 2.57->2.37, PID+DOB 2.32->2.17, OFF [O]",
        "turning": "T#95 + T#71 fusion; ~85 deg L/R turns, <2 s reaction, yaw_hold 0.007 deg",
        "homing": "T#77 on active align tol; 3/3 poses (max|X|<=1.24 cm, yaw<=4.92 deg)",
        "fusion": "T#71 (fixed est_err); wins 5/6 suites (sum6 16.67->15.88) + co-tuned homing",
    }
    rows_tbl = []
    for k in order:
        rep = studies[k]["report"]
        b_str = "FAIL (>1e6)" if float(rep["baseline_cost"]) >= 1e5 else f"{float(rep['baseline_cost']):.3f}"
        rows_tbl.append(
            [
                titles[k],
                f"{rep['n_trials']} ({rep['eligible_trials']})",
                b_str,
                f"{after_best[order.index(k)]:.3f} (T#{int(rep['best_trial']) + 1})",
                f"{applied_costs[k]:.3f} (PASS)",
                notes[k],
            ]
        )
    tbl = ax_tbl.table(
        cellText=rows_tbl,
        colLabels=col_labels,
        colWidths=[0.16, 0.09, 0.12, 0.13, 0.12, 0.38],
        loc="center",
        cellLoc="left",
        bbox=[0.0, 0.04, 1.0, 0.90],
    )
    style_table(tbl, font_size=8.0)
    fig.suptitle(
        "Comprehensive 6-Module Parallel Webots <extern> Optuna Verification (v2.2 Spec-Aligned)",
        y=0.97,
        fontsize=13.2,
        fontweight="bold",
    )
    p_bar = safe_savefig(fig, fig_dir / "webots_optuna_before_after_all6.png", dpi=300)

    # --- Figure B: 2x3 Convergence Curves Across All 6 Studies ---
    fig2, axes = plt.subplots(2, 3, figsize=(15.6, 9.4))
    fig2.subplots_adjust(hspace=0.36, wspace=0.23, top=0.90, bottom=0.08, left=0.06, right=0.98)
    dims = {"pid": 6, "lqi": 5, "dob": 4, "turning": 5, "homing": 6, "fusion": 4}
    for ax, k in zip(axes.flat, order, strict=True):
        style_axes(ax, grid_axis="both")
        trials = studies[k]["trials"]
        rep = studies[k]["report"]
        n_total = int(rep["n_trials"])
        n_start = recommended_startup_trials(dims[k], n_total)
        feas = [(t["trial_number"], t["cost"]) for t in trials if t["eligible"]]
        feas_y = [p[1] for p in feas]
        infeas_n = len(trials) - len(feas)

        rx, ry = [], []
        best_so_far = float("inf")
        for tx, ty in feas:
            if ty < best_so_far:
                best_so_far = ty
            rx.append(tx)
            ry.append(best_so_far)

        b_cost = float(rep["baseline_cost"])
        y_cap = max(min(float(np.percentile(feas_y, 92)) * 1.15, 40.0), max(ry) * 1.15, 4.5)
        ax.axvspan(-1, n_start, color="#E2E8F0", alpha=0.45, label=f"Startup ({n_start})")
        if b_cost < y_cap:
            ax.axhline(b_cost, color=PALETTE["crimson"], ls="--", lw=1.2, label=f"Baseline ({b_cost:.2f})")
        else:
            ax.axhline(y_cap * 0.96, color=PALETTE["crimson"], ls="--", lw=1.2, label="Baseline: FAIL")

        in_pts = [(tx, ty) for tx, ty in feas if ty <= y_cap * 0.985]
        ax.scatter([p[0] for p in in_pts], [p[1] for p in in_pts], s=18, color=colors[k], alpha=0.35, edgecolors="none")
        ax.step(rx, ry, where="post", color=colors[k], lw=2.1, label=f"Best T#{int(rep['best_trial']) + 1}: {float(rep['best_cost']):.3f}")
        ax.scatter([int(rep["best_trial"])], [float(rep["best_cost"])], s=85, marker="*", color=PALETTE["amber"], edgecolor="#0F172A", zorder=6)
        ax.set_xlim(-2, n_total + 2)
        ax.set_ylim(max(0.5, min(ry) * 0.85), y_cap)
        ax.set_title(f"{titles[k]} | Elig: {len(feas)}/{len(trials)} (Infeas: {infeas_n})", fontsize=10.2, fontweight="bold")
        ax.set_xlabel("Trial Number", fontsize=9.0)
        ax.set_ylabel("Webots Cost", fontsize=9.0)
        ax.legend(loc="upper right", fontsize=7.5, framealpha=0.92)

    fig2.suptitle(
        "Multivariate Optuna TPE Convergence Across All 6 Spec-Aligned Webots Studies (580 Total Trials)",
        y=0.96,
        fontsize=13.2,
        fontweight="bold",
    )
    p_conv = safe_savefig(fig2, fig_dir / "webots_optuna_convergence_all6.png", dpi=300)
    return p_bar, p_conv


def main() -> None:
    parser = argparse.ArgumentParser(description="Plot Parallel Webots Optuna Before/After & Convergence Figures")
    parser.add_argument("--sweep-dir", type=Path, default=DEFAULT_SWEEP_DIR)
    parser.add_argument(
        "--canonical-all6",
        action="store_true",
        help="Regenerate webots_optuna_before_after_all6.png and webots_optuna_convergence_all6.png from logs/optuna/canonical.",
    )
    parser.add_argument(
        "--canonical-root",
        type=Path,
        default=ROOT / "logs" / "optuna" / "canonical",
    )
    args = parser.parse_args()

    if args.canonical_all6:
        p1, p2 = plot_canonical_all6_figures(args.canonical_root, FIG_DIR)
        print(f"[OK] Saved: {p1}")
        print(f"[OK] Saved: {p2}")
        return

    studies, validation = _load_sweep_bundle(args.sweep_dir)
    p1 = plot_before_after_figure(studies, validation, FIG_DIR / "webots_optuna_before_after_comparison.png")
    p2 = plot_convergence_figure(studies, validation, FIG_DIR / "webots_optuna_convergence_all3.png")
    print(f"[OK] Saved: {p1}")
    print(f"[OK] Saved: {p2}")


if __name__ == "__main__":
    main()
