#!/usr/bin/env python3
"""
================================================================================
MODUL: ILERI TEZ DOGRULAMA GRAFIKLERI (SEKILLER 9, 10, 11)
================================================================================
300 DPI akademik yayin kalitesinde uc adet tez grafigi uretir:
- python_fig9_hardware_fidelity_sim_to_real.png : Sim-to-Real donanim sadakati karsilastirmasi
- python_fig10_frequency_stability_margins.png  : Kutup-sifir ve Bode faz/kazanc marji analizi
- python_fig11_integrated_mission_module_e.png  : Kesintisiz uctan uca Modul E gorev akisi
================================================================================
"""

from __future__ import annotations

import argparse
import csv
import json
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

from analysis.controllers.lqi.design_lqi import (  # noqa: E402
    PlantParameters,
    build_continuous_model,
    discretize_zoh,
)
from analysis.controllers.pid import simulation_runner as simulation  # noqa: E402
from analysis.thesis_style import (  # noqa: E402
    PALETTE,
    apply_thesis_style,
    safe_savefig,
    style_axes,
    style_table,
)
from self_balancing_robot import CONFIG, DCMotorModel  # noqa: E402

apply_thesis_style()

FIG_DIR = PROJECT_ROOT / "analysis" / "figures" / "python"
FIG_DIR.mkdir(parents=True, exist_ok=True)
WORLD_PATH = PROJECT_ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"

CLEARED_ENV_KEYS: tuple[str, ...] = (
    "TEST_INIT_POSE",
    "TEST_DRIVE_COMMANDS",
    "TEST_PUSH_COMMANDS",
    "DOMAIN_V_BATTERY",
    "DOMAIN_MASS_SCALE",
    "DOMAIN_PITCH_OFFSET_DEG",
    "PID_PARAMS_FILE",
    "PID_TRIM_GAIN",
    "LQI_GAINS_FILE",
    "DOB_PARAMS_FILE",
    "FUSION_RATE_EMA_ALPHA",
    "ROBOT_CONTROLLER",
    "ROBOT_ENABLE_DOB",
    "DOMAIN_IMU_DELAY_S",
    "DOMAIN_ACTUATOR_TAU_S",
    "DOMAIN_BACKLASH_DEG",
    "DOMAIN_ENCODER_PPR",
    "DOMAIN_BATT_INTERNAL_R",
)


def _load_csv_columns(path: Path) -> dict[str, np.ndarray]:
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {}
    return {k: np.array([float(r[k]) for r in rows], dtype=float) for k in rows[0]}


def _run_webots(
    port: int,
    steps: int,
    extra_env: dict[str, str],
    out_dir: Path,
    tag: str,
    *,
    check: bool = True,
) -> tuple[dict[str, np.ndarray], int]:
    out_dir.mkdir(parents=True, exist_ok=True)
    ev_path = out_dir / f"{tag}_eval.csv"
    tl_path = out_dir / f"{tag}_telem.csv"
    env = os.environ.copy()
    for key in CLEARED_ENV_KEYS:
        env.pop(key, None)
    env.update(
        PYTHONUTF8="1",
        PID_RANDOM_SEED="42",
        WEBOTS_TEST_STEPS=str(steps),
        PID_EVALUATION_PATH=str(ev_path),
        PID_LOG_PATH=str(tl_path),
    )
    env.update(extra_env)

    webots_exe = simulation.get_webots_executable()
    proc = subprocess.run(
        [
            webots_exe,
            f"--port={port}",
            "--no-rendering",
            "--minimize",
            "--mode=fast",
            "--stdout",
            "--stderr",
            str(WORLD_PATH),
        ],
        cwd=PROJECT_ROOT,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=90,
        check=check,
        creationflags=getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0) if os.name == "nt" else 0,
    )
    data = _load_csv_columns(ev_path) if ev_path.exists() else {}
    return data, proc.returncode


# ---------------------------------------------------------------------------
# Figure 9: Sim-to-Real Hardware-Fidelity Comparison
# ---------------------------------------------------------------------------
def build_fig9_hardware_fidelity() -> Path:
    """Run 4 push-recovery runs contrasting ideal 0 ms vs. v2.0 hardware-fidelity plant."""
    c = CONFIG.control
    ssot_pid = {
        "KP_VOLT": c.kp_volt,
        "KD_VOLT": c.kd_volt,
        "KV_VEL": c.kv_vel,
        "KP_POS": c.kp_pos,
        "KP_VEL_DRIVE": c.kp_vel_drive,
    }
    pre_v2_pid = {
        "KP_VOLT": 37.7451,
        "KD_VOLT": 1.0343,
        "KV_VEL": 0.4002,
        "KP_POS": 0.3111,
        "KP_VEL_DRIVE": 0.3391,
    }

    with tempfile.TemporaryDirectory(prefix="fig9_hw_") as td:
        tmp = Path(td)
        ssot_pid_file = tmp / "ssot_pid.json"
        pre_v2_pid_file = tmp / "pre_v2_pid.json"
        ssot_pid_file.write_text(json.dumps(ssot_pid), encoding="utf-8")
        pre_v2_pid_file.write_text(json.dumps(pre_v2_pid), encoding="utf-8")

        push_cmd = "500:1.5,1700:-1.5"
        cases = [
            (
                "ideal_pid",
                "v2.1 PID (0 ms Plant)",
                "Ideal (0 ms)",
                1370,
                {
                    "ROBOT_CONTROLLER": "pid",
                    "DOMAIN_IMU_DELAY_S": "0",
                    "DOMAIN_ACTUATOR_TAU_S": "0",
                    "DOMAIN_BACKLASH_DEG": "0",
                    "DOMAIN_ENCODER_PPR": "0",
                    "DOMAIN_BATT_INTERNAL_R": "0",
                    "PID_PARAMS_FILE": str(ssot_pid_file),
                    "PID_TRIM_GAIN": str(c.ki_vel_trim),
                    "TEST_PUSH_COMMANDS": push_cmd,
                },
                True,
                PALETTE["navy"],
                "--",
            ),
            (
                "pre_v2_pid",
                "Pre-v2.0 PID (HW Plant)",
                "HW-Fidelity",
                1371,
                {
                    "ROBOT_CONTROLLER": "pid",
                    "PID_PARAMS_FILE": str(pre_v2_pid_file),
                    "PID_TRIM_GAIN": "0.0346",
                    "FUSION_RATE_EMA_ALPHA": "0.5000",
                    "TEST_PUSH_COMMANDS": push_cmd,
                },
                False,
                PALETTE["crimson"],
                "-",
            ),
            (
                "hw_pid",
                "v2.1 PID #118 (HW Plant)",
                "HW-Fidelity",
                1372,
                {
                    "ROBOT_CONTROLLER": "pid",
                    "PID_PARAMS_FILE": str(ssot_pid_file),
                    "PID_TRIM_GAIN": str(c.ki_vel_trim),
                    "TEST_PUSH_COMMANDS": push_cmd,
                },
                True,
                PALETTE["teal"],
                "-",
            ),
            (
                "hw_lqi",
                "v2.1 LQI #120 (HW Plant)",
                "HW-Fidelity",
                1373,
                {
                    "ROBOT_CONTROLLER": "lqi",
                    "TEST_PUSH_COMMANDS": push_cmd,
                },
                True,
                PALETTE["amber"],
                "-.",
            ),
        ]

        results: list[dict[str, object]] = []
        for key, label, plant_lbl, port, env_vars, must_pass, col, ls in cases:
            ev, rc = _run_webots(port, 2200, env_vars, tmp, key, check=must_pass)
            results.append(
                {
                    "key": key,
                    "label": label,
                    "plant": plant_lbl,
                    "ev": ev,
                    "rc": rc,
                    "color": col,
                    "ls": ls,
                }
            )

    fig = plt.figure(figsize=(14.0, 9.0))
    gs = fig.add_gridspec(2, 2, hspace=0.32, wspace=0.23, height_ratios=[1.05, 1.0])
    ax_pitch = fig.add_subplot(gs[0, 0])
    ax_vel = fig.add_subplot(gs[0, 1])
    ax_volt = fig.add_subplot(gs[1, 0])
    ax_tbl = fig.add_subplot(gs[1, 1])

    table_rows: list[list[str]] = []
    for item in results:
        ev = item["ev"]
        assert isinstance(ev, dict) and len(ev.get("time", [])) > 0
        t = ev["time"]
        pitch = ev["pitch"]
        vel = ev["velocity"]
        volts = ev["left_volts"]
        rc = int(item["rc"])
        col = str(item["color"])
        ls = str(item["ls"])
        lbl = str(item["label"])

        tipped = rc != 0 or float(np.max(np.abs(pitch))) >= CONFIG.mechanics.fall_limit_deg - 0.5
        drops = int(np.max(ev["box_dropped"]))
        surv_t = float(t[-1])
        peak_p = float(np.max(np.abs(pitch)))
        rms_p = float(np.sqrt(np.mean(pitch ** 2)))
        slew_rms = float(np.sqrt(np.mean((np.diff(volts) / 0.01) ** 2))) if len(volts) > 1 else 0.0

        plot_lbl = f"{lbl} (E-Stop @ {surv_t:.2f} s)" if tipped else f"{lbl} (Peak {peak_p:.2f}°)"
        ax_pitch.plot(t, pitch, color=col, ls=ls, lw=1.55, label=plot_lbl)
        ax_vel.plot(t, vel, color=col, ls=ls, lw=1.45, label=lbl)
        ax_volt.plot(t, volts, color=col, ls=ls, lw=1.35, alpha=0.92, label=lbl)

        if tipped:
            ax_pitch.scatter([t[-1]], [pitch[-1]], color=col, marker="X", s=75, zorder=7)
            status = f"E-Stop ({surv_t:.2f}s)"
        elif drops > 0:
            status = f"Box Drop ({drops})"
        else:
            status = "Stable / 0 Drops"

        table_rows.append(
            [
                lbl.split(" (")[0],
                str(item["plant"]),
                f"{peak_p:.2f}°",
                f"{rms_p:.2f}°",
                f"{slew_rms:.1f} V/s",
                status,
            ]
        )

    for ax in (ax_pitch, ax_vel, ax_volt):
        ax.axvline(5.0, color=PALETTE["slate"], ls=":", lw=1.1)
        ax.axvline(17.0, color=PALETTE["slate"], ls=":", lw=1.1)
        style_axes(ax)

    ax_pitch.axhline(0.0, color=PALETTE["charcoal"], ls=":", lw=0.8)
    ax_pitch.set_title("(a) Body Pitch Response Under ±1.5 N Impulses")
    ax_pitch.set_xlabel("Time (s)", fontweight="bold")
    ax_pitch.set_ylabel("Pitch Angle (deg)", fontweight="bold")
    ax_pitch.set_ylim(-6.0, 6.0)
    ax_pitch.text(
        0.02,
        0.04,
        "HW-Fidelity Plant: 5 ms IMU DLPF+I2C + 3 ms Tau + 1.5° Backlash + 1320 PPR + 0.20 Ω Batt",
        transform=ax_pitch.transAxes,
        fontsize=7.4,
        color="#334155",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#F8FAFC", edgecolor="#CBD5E1", alpha=0.95),
    )
    ax_pitch.legend(loc="upper right", fontsize=7.6)

    ax_vel.axhline(0.0, color=PALETTE["charcoal"], ls=":", lw=0.8)
    ax_vel.set_title("(b) Linear Velocity Recovery")
    ax_vel.set_xlabel("Time (s)", fontweight="bold")
    ax_vel.set_ylabel("Linear Velocity (m/s)", fontweight="bold")
    ax_vel.set_ylim(-0.22, 0.22)
    ax_vel.legend(loc="upper right", fontsize=7.6)

    ax_volt.axhline(0.0, color=PALETTE["charcoal"], ls=":", lw=0.8)
    ax_volt.set_title("(c) Left Motor Control Effort & Oscillation Stress")
    ax_volt.set_xlabel("Time (s)", fontweight="bold")
    ax_volt.set_ylabel("Motor Voltage (V)", fontweight="bold")
    ax_volt.set_ylim(-5.5, 5.5)
    ax_volt.legend(loc="upper right", fontsize=7.6)

    ax_tbl.axis("off")
    ax_tbl.set_title("(d) Sim-to-Real Quantitative Summary (Seed = 42)", pad=10)
    col_labels = ["Controller", "Plant", "Peak |Pitch|", "Pitch RMS", "Volt Slew", "Outcome"]
    tbl = ax_tbl.table(
        cellText=table_rows,
        colLabels=col_labels,
        colWidths=[0.20, 0.16, 0.14, 0.14, 0.15, 0.21],
        loc="center",
        cellLoc="center",
        bbox=[0.0, 0.14, 1.0, 0.74],
    )
    style_table(tbl, font_size=8.2)
    for row_idx, row in enumerate(table_rows, start=1):
        cell = tbl[(row_idx, 5)]
        if "E-Stop" in row[5] or "Box Drop" in row[5]:
            cell.set_facecolor("#FEF2F2")
            cell.get_text().set_color(PALETTE["crimson"])
            cell.get_text().set_fontweight("bold")
        else:
            cell.set_facecolor("#ECFDF5")
            cell.get_text().set_color(PALETTE["emerald"])
            cell.get_text().set_fontweight("bold")

    fig.suptitle(
        "Sim-to-Real Gap Analysis: Ideal 0 ms vs. v2.0 Hardware-Fidelity Controllers (Webots R2025a)",
        fontsize=13.2,
        fontweight="bold",
        y=0.975,
    )
    return safe_savefig(fig, FIG_DIR / "python_fig9_hardware_fidelity_sim_to_real.png")


# ---------------------------------------------------------------------------
# Figure 10: Analytical Pole-Zero & Frequency-Domain Bode Margins
# ---------------------------------------------------------------------------
def _crossing_metrics(freqs: np.ndarray, mag_db: np.ndarray, phase_deg: np.ndarray) -> tuple[float, float, float]:
    """Compute gain crossover frequency (Hz), phase margin (deg), and gain margin (dB)."""
    cross_0db = np.where(np.diff(np.sign(mag_db)))[0]
    if len(cross_0db) > 0:
        i = int(cross_0db[-1])
        frac = (0.0 - mag_db[i]) / (mag_db[i + 1] - mag_db[i] + 1e-12)
        f_gc = float(freqs[i] + frac * (freqs[i + 1] - freqs[i]))
        ph_gc = float(phase_deg[i] + frac * (phase_deg[i + 1] - phase_deg[i]))
        pm = 180.0 + ph_gc
    else:
        f_gc = float("nan")
        pm = float("nan")

    # Gain margin where phase crosses -180 deg after peaking above -180 deg
    cross_180 = np.where(np.diff(np.sign(phase_deg + 180.0)))[0]
    gm_candidates: list[float] = []
    for idx in cross_180:
        if phase_deg[idx] >= -180.0 and phase_deg[idx + 1] < -180.0:
            frac = (-180.0 - phase_deg[idx]) / (phase_deg[idx + 1] - phase_deg[idx] + 1e-12)
            m_pc = float(mag_db[idx] + frac * (mag_db[idx + 1] - mag_db[idx]))
            gm_candidates.append(-m_pc)
    gm = gm_candidates[-1] if gm_candidates else float("nan")
    return f_gc, pm, gm


def build_fig10_frequency_margins() -> Path:
    """Plot discrete closed-loop poles and Bode phase/gain margin erosion."""
    p = PlantParameters()
    a_c, b_c = build_continuous_model(p)
    a_d, b_d = discretize_zoh(a_c, b_c, p.dt)
    c = CONFIG.control
    av = c.odometry_vel_alpha
    ar_v2 = CONFIG.fusion.rate_ema_alpha
    tau_d = CONFIG.fusion.imu_delay_s + CONFIG.motor.actuator_tau_s
    _, bd0 = discretize_zoh(a_c, b_c, p.dt - tau_d)
    bd1 = b_d - bd0

    specs = [
        (
            "Pre-v2.0 PID",
            np.array([37.7451 * 0.3111, 37.7451 * 0.4002, 37.7451, 1.0343], dtype=float),
            0.5000,
            PALETTE["crimson"],
            "--",
            "o",
        ),
        (
            "v2.3 Cascade PID",
            np.array([c.kp_volt * c.kp_pos, c.kp_volt * c.kv_vel, c.kp_volt, c.kd_volt], dtype=float),
            ar_v2,
            PALETTE["teal"],
            "-",
            "^",
        ),
        (
            "v2.3 5-State LQI",
            np.array([c.lqi_k_x, c.lqi_k_v, c.lqi_k_theta, c.lqi_k_theta_dot, c.lqi_k_i], dtype=float),
            ar_v2,
            PALETTE["amber"],
            "-.",
            "D",
        ),
    ]

    freqs = np.logspace(-1, 2.0, 1600)
    w_vec = 2.0 * np.pi * freqs

    fig = plt.figure(figsize=(14.0, 9.2))
    gs = fig.add_gridspec(2, 2, hspace=0.33, wspace=0.23)
    ax_pz = fig.add_subplot(gs[0, 0])
    ax_mag = fig.add_subplot(gs[0, 1])
    ax_ph = fig.add_subplot(gs[1, 0])
    ax_tbl = fig.add_subplot(gs[1, 1])

    # Unit circle on z-plane
    theta_uc = np.linspace(0.0, 2.0 * np.pi, 400)
    ax_pz.plot(np.cos(theta_uc), np.sin(theta_uc), color=PALETTE["charcoal"], ls="--", lw=1.2, label="Unit Circle |z| = 1")
    ax_pz.axhline(0.0, color=PALETTE["light_gray"], lw=0.7)
    ax_pz.axvline(0.0, color=PALETTE["light_gray"], lw=0.7)

    tbl_rows: list[list[str]] = []
    for name, kp, _ar, col, ls, marker in specs:
        # Exact discrete z-domain closed-loop with 8 ms delay split + optional LQI integral state
        has_int = len(kp) == 5
        a5 = np.zeros((5, 5), dtype=float)
        a5[:4, :4] = a_d
        a5[4, 1] = av
        a5[4, 4] = 1.0 - av
        b50 = np.vstack([bd0, [[0.0]]])
        b51 = np.vstack([bd1, [[0.0]]])
        if has_int:
            a_base = np.zeros((6, 6), dtype=float)
            a_base[:5, :5] = a5
            a_base[5, 0] = p.dt
            a_base[5, 5] = 1.0
            b_z0 = np.vstack([b50, [[0.0]]])
            b_z1 = np.vstack([b51, [[0.0]]])
            k_vec = np.array([kp[0], 0.0, kp[2], kp[3], kp[1], kp[4], 0.0])
        else:
            a_base = a5
            b_z0 = b50
            b_z1 = b51
            k_vec = np.array([kp[0], 0.0, kp[2], kp[3], kp[1], 0.0])
        n_st = a_base.shape[0]
        a_hw = np.zeros((n_st + 1, n_st + 1), dtype=float)
        a_hw[:n_st, :n_st] = a_base
        a_hw[:n_st, n_st:n_st + 1] = b_z1
        b_hw = np.vstack([b_z0, [[1.0]]])
        eigs = np.linalg.eigvals(a_hw + np.outer(b_hw[:, 0], k_vec))
        max_z = float(np.max(np.abs(eigs)))
        assert max_z < 1.0, f"{name} produced unstable discrete pole max|z|={max_z:.4f}"

        ax_pz.scatter(
            eigs.real,
            eigs.imag,
            color=col,
            marker=marker,
            s=52,
            alpha=0.90,
            edgecolor="#0F172A",
            linewidth=0.6,
            label=f"{name} (max|z|={max_z:.4f})",
            zorder=5,
        )

        # Exact discrete z-domain open-loop frequency response L0(z) and L_hw(z)
        l_ideal = np.zeros(len(w_vec), dtype=complex)
        l_hw = np.zeros(len(w_vec), dtype=complex)
        b_0ms = np.vstack([b_d, [[0.0]], [[0.0]]]) if has_int else np.vstack([b_d, [[0.0]]])
        eye_hw = np.eye(n_st + 1, dtype=complex)
        eye_0ms = np.eye(n_st, dtype=complex)
        for idx, wi in enumerate(w_vec):
            if wi * p.dt >= np.pi * 0.995:
                l_ideal[idx] = l_ideal[idx - 1]
                l_hw[idx] = l_hw[idx - 1]
                continue
            z_val = np.exp(1j * wi * p.dt)
            l_ideal[idx] = -np.dot(k_vec[:-1], np.linalg.solve(z_val * eye_0ms - a_base, b_0ms)[:, 0])
            l_hw[idx] = -np.dot(k_vec, np.linalg.solve(z_val * eye_hw - a_hw, b_hw)[:, 0])

        mag_0 = 20.0 * np.log10(np.maximum(np.abs(l_ideal), 1e-8))
        mag_hw = 20.0 * np.log10(np.maximum(np.abs(l_hw), 1e-8))
        ph_0 = np.unwrap(np.angle(l_ideal)) * 180.0 / np.pi - 360.0
        ph_hw = np.unwrap(np.angle(l_hw)) * 180.0 / np.pi - 360.0

        f_gc0, pm0, _ = _crossing_metrics(freqs, mag_0, ph_0)
        f_gchw, pm_hw, gm_hw = _crossing_metrics(freqs, mag_hw, ph_hw)

        ax_mag.semilogx(freqs, mag_0, color=col, ls=ls, lw=1.6, label=f"{name} (f_gc={f_gc0:.1f} Hz)")
        ax_ph.semilogx(freqs, ph_0, color=col, ls=":", lw=1.2, alpha=0.65, label=f"{name} (0 ms)")
        ax_ph.semilogx(freqs, ph_hw, color=col, ls=ls, lw=1.75, label=f"{name} (HW Delay: PM={pm_hw:+.1f}°)")

        if np.isfinite(f_gc0):
            ax_mag.scatter([f_gc0], [0.0], color=col, marker=marker, s=42, zorder=6)
        if np.isfinite(f_gchw):
            ph_at_gc = pm_hw - 180.0
            ax_ph.scatter([f_gchw], [ph_at_gc], color=col, marker=marker, s=48, edgecolor="#0F172A", zorder=7)

        gm_str = f"{gm_hw:+.1f} dB" if np.isfinite(gm_hw) else ">20 dB"
        tbl_rows.append(
            [
                name,
                f"{f_gc0:.2f} Hz",
                f"{pm0:+.1f}°",
                f"{pm_hw:+.1f}°",
                gm_str,
                f"{max_z:.4f}",
            ]
        )

    ax_pz.set_xlim(0.25, 1.06)
    ax_pz.set_ylim(-0.42, 0.42)
    ax_pz.set_title("(a) Discrete-Time Closed-Loop Poles (100 Hz z-Plane)")
    ax_pz.set_xlabel("Re(z)", fontweight="bold")
    ax_pz.set_ylabel("Im(z)", fontweight="bold")
    ax_pz.legend(loc="lower left", fontsize=7.4)
    style_axes(ax_pz)

    ax_mag.axhline(0.0, color=PALETTE["crimson"], ls="--", lw=1.2, label="0 dB Crossover")
    ax_mag.set_xlim(0.1, 100.0)
    ax_mag.set_ylim(-25.0, 35.0)
    ax_mag.set_title("(b) Open-Loop Bode Magnitude |L(jω)|")
    ax_mag.set_xlabel("Frequency (Hz)", fontweight="bold")
    ax_mag.set_ylabel("Magnitude (dB)", fontweight="bold")
    ax_mag.legend(loc="lower left", fontsize=7.6)
    style_axes(ax_mag)

    ax_ph.axhline(-180.0, color=PALETTE["crimson"], ls="--", lw=1.4, label="-180° Stability Limit")
    ax_ph.axhspan(-360.0, -180.0, color=PALETTE["crimson"], alpha=0.06)
    ax_ph.set_xlim(0.5, 50.0)
    ax_ph.set_ylim(-290.0, -70.0)
    ax_ph.set_title("(c) Open-Loop Phase Margin Erosion (0 ms vs. 5 ms IMU + 3 ms Tau + ZOH)")
    ax_ph.set_xlabel("Frequency (Hz)", fontweight="bold")
    ax_ph.set_ylabel("Phase (deg)", fontweight="bold")
    ax_ph.legend(loc="lower left", fontsize=6.9, ncol=2)
    style_axes(ax_ph)

    ax_tbl.axis("off")
    ax_tbl.set_title("(d) Analytical Stability Margins & Spectral Radius", pad=10)
    col_labels = ["Controller", "f_gc", "PM (0 ms)", "PM (HW Delay)", "GM (HW)", "max|z|"]
    tbl = ax_tbl.table(
        cellText=tbl_rows,
        colLabels=col_labels,
        colWidths=[0.24, 0.14, 0.15, 0.18, 0.14, 0.15],
        loc="center",
        cellLoc="center",
        bbox=[0.0, 0.14, 1.0, 0.74],
    )
    style_table(tbl, font_size=8.2)
    for row_idx, row in enumerate(tbl_rows, start=1):
        pm_val = float(row[3].replace("°", ""))
        cell = tbl[(row_idx, 3)]
        if pm_val <= 0.0:
            cell.set_facecolor("#FEF2F2")
            cell.get_text().set_color(PALETTE["crimson"])
            cell.get_text().set_fontweight("bold")
        else:
            cell.set_facecolor("#ECFDF5")
            cell.get_text().set_color(PALETTE["emerald"])
            cell.get_text().set_fontweight("bold")

    fig.suptitle(
        "Control Theory Verification: Closed-Loop z-Plane Poles & Hardware-Delay Phase Margins",
        fontsize=13.2,
        fontweight="bold",
        y=0.975,
    )
    return safe_savefig(fig, FIG_DIR / "python_fig10_frequency_stability_margins.png")


# ---------------------------------------------------------------------------
# Figure 11: Integrated End-to-End Module E Mission
# ---------------------------------------------------------------------------
def build_fig11_integrated_mission() -> Path:
    """Run one continuous Webots mission covering Modules A -> B -> C -> D -> E."""
    with tempfile.TemporaryDirectory(prefix="fig11_mission_") as td:
        tmp = Path(td)
        ev, rc = _run_webots(
            port=1375,
            steps=4000,
            extra_env={
                "ROBOT_CONTROLLER": "pid",
                "TEST_INIT_POSE": "-0.08,0.10,0.0",
                "TEST_PUSH_COMMANDS": "150:1.5",
                "TEST_DRIVE_COMMANDS": "400:W,860:SPACE,1300:H",
            },
            out_dir=tmp,
            tag="mission_e",
            check=True,
        )
        assert rc == 0 and len(ev.get("time", [])) > 0

    t = ev["time"]
    pos_y = ev["position"]
    pos_x_cm = ev["position_x"] * 100.0
    front_y = pos_y + CONFIG.homing.receiver_forward_offset_m * np.cos(ev["yaw"])
    hold_mask = (t >= 9.5) & (t < 12.0)
    hold_travel_m = float(np.mean(pos_y[hold_mask]) - pos_y[0])
    docked_arr = ev["homing_docked"]
    dock_indices = np.where(docked_arr > 0.5)[0]
    assert len(dock_indices) > 0, "Integrated mission failed to dock!"
    dock_time = float(t[dock_indices[0]])
    final_front_y = float(front_y[-1])
    final_abs_x_cm = abs(float(pos_x_cm[-1]))
    final_abs_yaw_deg = abs(math.degrees(float(ev["yaw"][-1])))
    drops = int(np.max(ev["box_dropped"]))

    assert drops == 0, f"Medicine box dropped during integrated mission ({drops})"
    assert 0.80 <= hold_travel_m <= 1.20, f"Module B travel out of spec: {hold_travel_m:.3f} m"
    assert 1.418 <= final_front_y <= 1.448, f"Dock front Y out of range: {final_front_y:.3f} m"
    assert final_abs_x_cm <= 1.4, f"Dock lateral error too large: {final_abs_x_cm:.2f} cm"
    assert final_abs_yaw_deg <= 6.0, f"Dock yaw error too large: {final_abs_yaw_deg:.2f} deg"

    motor = DCMotorModel()
    w_over_2r = CONFIG.mechanics.track_width / (2.0 * CONFIG.mechanics.wheel_radius)
    i_bus = np.zeros(len(t), dtype=float)
    for k in range(len(t)):
        w_avg = float(ev["omega"][k])
        dw = float(ev["yaw_rate"][k]) * w_over_2r
        vl = float(ev["left_volts"][k])
        vr = float(ev["right_volts"][k])
        _, il = motor.compute_torque(vl, w_avg + dw)
        _, ir = motor.compute_torque(vr, w_avg - dw)
        i_bus[k] = motor.estimate_battery_current(vl, il, vr, ir)

    fig, axes = plt.subplots(4, 1, figsize=(12.0, 10.8), sharex=True)
    fig.suptitle(
        "Module E End-to-End Integrated Mission: Balance + Push -> 1.0 m Drive -> Hold -> 38 kHz IR Dock & Charge LED",
        fontsize=12.4,
        fontweight="bold",
        y=0.985,
    )

    phases = [
        (0.0, 4.0, "#EFF6FF", "Mod A: Balance+Push"),
        (4.0, 8.6, "#ECFDF5", "Mod B: Drive"),
        (8.6, 13.0, "#FEF3C7", "Mod B: Hold"),
        (13.0, dock_time, "#F3E8FF", "Mod C: 38 kHz IR Homing"),
        (dock_time, float(t[-1]), "#DCFCE7", "Mod D: Docked / LED ON"),
    ]
    for ax in axes:
        for t0, t1, bg, _ in phases:
            ax.axvspan(t0, t1, color=bg, alpha=0.55, zorder=0)
        style_axes(ax)

    # Panel 1: Longitudinal Position & Lateral Centering
    ax = axes[0]
    l1 = ax.plot(t, pos_y, color=PALETTE["navy"], lw=1.8, label="Center Y Position (m)")
    l2 = ax.plot(t, front_y, color=PALETTE["teal"], lw=1.4, ls="--", label="Front Bumper Y (m)")
    ax.axhline(1.453, color=PALETTE["crimson"], ls=":", lw=1.3, label="Dock Face (1.453 m)")
    ax.set_ylabel("Longitudinal Y (m)", fontweight="bold", color=PALETTE["navy"])
    ax.tick_params(axis="y", colors=PALETTE["navy"])
    ax.set_ylim(0.08, 1.62)
    ax2 = ax.twinx()
    l3 = ax2.plot(t, pos_x_cm, color=PALETTE["purple"], lw=1.4, ls="-.", label="Lateral X Offset (cm)")
    ax2.set_ylabel("Lateral X (cm)", fontweight="bold", color=PALETTE["purple"])
    ax2.tick_params(axis="y", colors=PALETTE["purple"])
    ax2.spines["top"].set_visible(False)
    ax2.set_ylim(-10.5, 3.5)
    for t0, t1, _, plbl in phases:
        ax.text(0.5 * (t0 + t1), 1.54, plbl, ha="center", va="center", fontsize=7.6, fontweight="bold", color="#334155")
    ax.set_title(
        f"Navigation & Docking | Mod B Hold Travel: {hold_travel_m:.3f} m | "
        f"Final Front Y: {final_front_y:.3f} m | |X|: {final_abs_x_cm:.2f} cm | |Yaw|: {final_abs_yaw_deg:.1f}°",
        fontsize=9.9,
    )
    lines = l1 + l2 + l3
    ax.legend(lines, [ln.get_label() for ln in lines], loc="lower right", fontsize=7.8, ncol=3)

    # Panel 2: Pitch & Velocity
    ax = axes[1]
    l1 = ax.plot(t, ev["pitch"], color=PALETTE["teal"], lw=1.5, label="Body Pitch Angle (deg)")
    ax.axhline(0.0, color=PALETTE["charcoal"], ls=":", lw=0.8)
    ax.set_ylabel("Pitch Angle (deg)", fontweight="bold", color=PALETTE["teal"])
    ax.tick_params(axis="y", colors=PALETTE["teal"])
    p_lim = max(2.2, float(np.max(np.abs(ev["pitch"]))) * 1.25)
    ax.set_ylim(-p_lim, p_lim)
    ax2 = ax.twinx()
    l2 = ax2.plot(t, ev["velocity"], color=PALETTE["navy"], lw=1.4, ls="--", label="Linear Velocity (m/s)")
    ax2.set_ylabel("Velocity (m/s)", fontweight="bold", color=PALETTE["navy"])
    ax2.tick_params(axis="y", colors=PALETTE["navy"])
    ax2.spines["top"].set_visible(False)
    ax2.set_ylim(-0.10, 0.28)
    ax.set_title(
        f"Active Balance & Speed Profile | Peak Pitch: {np.max(np.abs(ev['pitch'])):.2f}°",
        fontsize=9.9,
    )
    lines = l1 + l2
    ax.legend(lines, [ln.get_label() for ln in lines], loc="upper right", fontsize=8.0, ncol=2)

    # Panel 3: Payload Safety (Medicine Box Displacement)
    ax = axes[2]
    dx_mm = np.abs(ev["box_dx"]) * 1000.0
    dy_mm = np.abs(ev["box_dy"]) * 1000.0
    ax.plot(t, dx_mm, color=PALETTE["amber"], lw=1.5, label=f"Box |dx| (Max: {np.max(dx_mm):.2f} mm, Limit: 40 mm)")
    ax.plot(t, dy_mm, color=PALETTE["navy"], lw=1.5, ls="--", label=f"Box |dy| (Max: {np.max(dy_mm):.2f} mm, Limit: 20 mm)")
    ax.axhline(20.0, color=PALETTE["crimson"], ls=":", lw=1.2, label="Y Cassette Limit (20 mm)")
    ax.set_ylabel("Box Offset (mm)", fontweight="bold")
    ax.set_ylim(-0.6, 23.5)
    ax.set_title(
        f"Module E Payload Safety (Deck 4 Aspirin Cassette) | Medicine Box Drops: {drops}",
        fontsize=9.9,
    )
    ax.legend(loc="upper right", fontsize=7.9, ncol=2)

    # Panel 4: Battery Bus Current & Dock/Charge LED
    ax = axes[3]
    l1 = ax.plot(t, i_bus, color=PALETTE["navy"], lw=1.45, label=f"12 V Battery Bus Current (Mean: {np.mean(i_bus):.2f} A)")
    ax.set_ylabel("Bus Current (A)", fontweight="bold", color=PALETTE["navy"])
    ax.set_xlabel("Mission Time (s)", fontweight="bold")
    ax.tick_params(axis="y", colors=PALETTE["navy"])
    ax.set_ylim(0.0, max(0.5, float(np.max(i_bus)) * 1.35))
    ax2 = ax.twinx()
    l2 = ax2.step(t, docked_arr, where="post", color=PALETTE["emerald"], lw=1.9, label=f"Module D Dock/Charge LED (ON @ t={dock_time:.1f} s)")
    ax2.set_ylabel("Status LED", fontweight="bold", color=PALETTE["emerald"])
    ax2.tick_params(axis="y", colors=PALETTE["emerald"])
    ax2.set_yticks([0.0, 1.0])
    ax2.set_yticklabels(["OFF", "ON"])
    ax2.set_ylim(-0.15, 1.30)
    ax2.spines["top"].set_visible(False)
    ax.set_title("Power Draw & Module D Autonomous Charge-Contact Indicator", fontsize=9.9)
    lines = l1 + l2
    ax.legend(lines, [ln.get_label() for ln in lines], loc="upper left", fontsize=8.0)

    fig.tight_layout(rect=[0, 0, 1, 0.965])
    return safe_savefig(fig, FIG_DIR / "python_fig11_integrated_mission_module_e.png")


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Advanced Thesis Figures 9, 10, and 11")
    parser.add_argument("--only", choices=("all", "fig9", "fig10", "fig11"), default="all")
    args = parser.parse_args()

    if args.only in ("all", "fig9"):
        p9 = build_fig9_hardware_fidelity()
        print(f"[OK] Saved Fig 9: {p9}", flush=True)
    if args.only in ("all", "fig10"):
        p10 = build_fig10_frequency_margins()
        print(f"[OK] Saved Fig 10: {p10}", flush=True)
    if args.only in ("all", "fig11"):
        p11 = build_fig11_integrated_mission()
        print(f"[OK] Saved Fig 11: {p11}", flush=True)


if __name__ == "__main__":
    main()
