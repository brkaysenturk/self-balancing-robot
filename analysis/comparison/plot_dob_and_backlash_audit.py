#!/usr/bin/env python3
"""
SBR Eksik Kritik Grafikler:
  1) +2.0 mm CoM Kaymasi ve +1.5 deg IMU Ofseti Altinda DOB Acik/Kapali (PID vs LQI)
  2) SSOT (1.5 deg) vs Tezgah Olcumu (8.25 deg) Disli Boslugu (Backlash) Taramasi
"""
import dataclasses
from pathlib import Path
import sys
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if __name__ == "__main__" and str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.thesis_style import PALETTE, apply_thesis_style, safe_savefig, style_axes  # noqa: E402
import analysis.controllers.python_plant_sim as pps  # noqa: E402
from self_balancing_robot import CONFIG, LQIController, PIDController  # noqa: E402


def run_with_trace(ev, ctrl_mode: str, dob_on: bool, env_dict: dict[str, str], cfg_obj=CONFIG, steps: int = 1500):
    orig_score = pps.score_arrays
    captured = {}

    def _wrap_score(**kw):
        captured["t"] = kw["time_arr"].copy()
        captured["pitch"] = kw["pitch"].copy()
        captured["vel"] = kw["velocity"].copy()
        res = orig_score(**kw)
        res["_trace"] = captured
        return res

    pps.score_arrays = _wrap_score
    try:
        cfg_run = dataclasses.replace(cfg_obj, control=dataclasses.replace(cfg_obj.control, enable_dob=dob_on))
        ctrl = PIDController(cfg_run) if ctrl_mode == "pid" else LQIController(cfg_run)
        res = ev._run_scenario(cfg=cfg_run, controller=ctrl, seed=42, scen_name="audit", steps=steps, weight=1.0, scen_env=env_dict)
    finally:
        pps.score_arrays = orig_score
    return res, ctrl


def main() -> None:
    apply_thesis_style()
    out_dir = ROOT / "analysis" / "figures" / "python"
    ev = pps.FastPythonPlantEvaluator(target="pid", seeds=(42,))

    # 1. DOB Active vs Inactive (+2.0 mm CoM Shift & +1.5 deg IMU Offset)
    env_com = {"DOMAIN_PITCH_OFFSET_DEG": "0.0", "DOMAIN_COM_OFFSET_Y_MM": "2.0", "TEST_PUSH_COMMANDS": "", "TEST_DRIVE_COMMANDS": ""}
    env_imu = {"DOMAIN_PITCH_OFFSET_DEG": "1.5", "DOMAIN_COM_OFFSET_Y_MM": "0.0", "TEST_PUSH_COMMANDS": "", "TEST_DRIVE_COMMANDS": ""}
    cases = [
        ("PID (DOB OFF)", "pid", False, PALETTE["crimson"], "--"),
        ("PID + DOB",     "pid", True,  PALETTE["navy"],    "-"),
        ("LQI (DOB OFF)", "lqi", False, PALETTE["amber"],   ":"),
        ("LQI + DOB",     "lqi", True,  PALETTE["teal"],    "-"),
    ]
    fig, axs = plt.subplots(2, 2, figsize=(14.0, 9.0))
    for _label_sc, env_d, col_i in [("+2.0 mm CoM Shift", env_com, 0), ("+1.5 deg IMU Offset", env_imu, 1)]:
        for lbl, cm, dob_f, col, ls in cases:
            r, _ = run_with_trace(ev, cm, dob_f, env_d, steps=1500)
            if "failure" in r:
                continue
            tr = r["_trace"]
            y_cm = np.cumsum(tr["vel"]) * 0.01 * 100.0
            axs[0, col_i].plot(tr["t"], tr["pitch"], color=col, ls=ls, lw=1.7, label=f"{lbl} (peak={r['peak_pitch_deg']:.2f} deg)")
            axs[1, col_i].plot(tr["t"], y_cm, color=col, ls=ls, lw=1.7, label=f"{lbl} (end={y_cm[-1]:+.1f} cm)")
    axs[0, 0].set_title("(a) Pitch Under +2.0 mm CoM (PID-OFF Drops Box!)")
    axs[0, 0].set_ylabel("Pitch (deg)")
    axs[0, 1].set_title("(b) Pitch Under +1.5 deg IMU Offset")
    axs[0, 1].set_ylabel("Pitch (deg)")
    axs[1, 0].set_title("(c) Longitudinal Drift Y (+2.0 mm CoM)")
    axs[1, 0].set_xlabel("Time (s)")
    axs[1, 0].set_ylabel("Y Drift (cm)")
    axs[1, 1].set_title("(d) Longitudinal Drift Y (+1.5 deg IMU)")
    axs[1, 1].set_xlabel("Time (s)")
    axs[1, 1].set_ylabel("Y Drift (cm)")
    for ax in axs.flat:
        ax.legend(fontsize=8.0)
        style_axes(ax)
    fig.suptitle("Self-Balancing Robot — DOB Offset Rejection Audit (+2.0 mm CoM & +1.5 deg IMU)", fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    safe_savefig(fig, out_dir / "python_fig12_dob_offset_rejection.png")

    # 2. Gearbox Backlash Sweep (0, 1.5, 4.0, 8.25 deg) under +/-1.5 N Push
    bl_vals = [0.0, 1.5, 4.0, 8.25]
    push_env = {"TEST_PUSH_COMMANDS": "500:1.5,1200:-1.5", "TEST_DRIVE_COMMANDS": ""}
    fig2, axs2 = plt.subplots(1, 2, figsize=(13.5, 5.2))
    for cm, col_b in [("pid", PALETTE["navy"]), ("lqi", PALETTE["crimson"])]:
        rms_l = []
        for bl in bl_vals:
            cfg_bl = dataclasses.replace(CONFIG, motor=dataclasses.replace(CONFIG.motor, gearbox_backlash_deg=bl))
            r, _ = run_with_trace(ev, cm, False, push_env, cfg_obj=cfg_bl, steps=1800)
            rms_l.append(np.nan if "failure" in r else r["pitch_rms_deg"])
            if bl in (1.5, 8.25) and "failure" not in r:
                tr = r["_trace"]
                axs2[0].plot(tr["t"], tr["pitch"], ls="-" if bl == 8.25 else ":", lw=1.6,
                             label=f"{cm.upper()} bl={bl} deg (slew={r['voltage_slew_rms']:.1f} V/s)")
        axs2[1].plot(bl_vals, rms_l, marker="o", lw=2.0, color=col_b, label=f"{cm.upper()} Pitch RMS")
    axs2[1].axvline(1.5, color=PALETTE["teal"], ls="--", lw=1.3, label="SSOT Nominal (1.5 deg)")
    axs2[1].axvline(8.25, color=PALETTE["amber"], ls="--", lw=1.3, label="Bench Measured (8.25 deg)")
    axs2[0].set_title("(a) Push Response: 1.5 vs 8.25 deg Backlash")
    axs2[0].set_xlabel("Time (s)")
    axs2[0].set_ylabel("Pitch (deg)")
    axs2[1].set_title("(b) Pitch RMS Across Gearbox Backlash")
    axs2[1].set_xlabel("Backlash (deg)")
    axs2[1].set_ylabel("Pitch RMS (deg)")
    for ax in axs2:
        ax.legend(fontsize=8.0)
        style_axes(ax)
    fig2.suptitle("Self-Balancing Robot — Gearbox Backlash Sweep (SSOT 1.5 deg vs Bench 8.25 deg)", fontweight="bold")
    fig2.tight_layout(rect=[0, 0, 1, 0.94])
    safe_savefig(fig2, out_dir / "python_fig13_bench_backlash_sweep.png")
    print("[OK] Saved python_fig12_dob_offset_rejection.png & python_fig13_bench_backlash_sweep.png")


if __name__ == "__main__":
    main()
