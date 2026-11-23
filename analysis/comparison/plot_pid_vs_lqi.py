#!/usr/bin/env python3
"""
================================================================================
MODUL: KASKAD PID vs. 5-DURUMLU LQI GERCEK WEBOTS KARSILASTIRMA GRAFIGI
================================================================================
Ayni Webots dijital ikiz ortaminda (Tohum=42) mevcut Kaskad PID kontrolcusu ile
DARE tabanli 5 durumlu LQI kontrolcusunu 5 temel senaryoda (push, driving, turns,
rob_imu_offset, homing) kafa kafaya kosturarak 300 DPI `pid_vs_lqi_comparison.png`
grafigini uretir.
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

from plot_tuned_system import (  # noqa: E402
    COLOR_PRIMARY,
    COLOR_REF,
    COLOR_SECONDARY,
    FIG_DIR,
    load_csv_columns,
    safe_savefig,
)
from self_balancing_robot import CONFIG, DCMotorModel  # noqa: E402
import simulation_runner as simulation  # noqa: E402

COLOR_PID = COLOR_PRIMARY       # Mavi
COLOR_LQI = COLOR_SECONDARY     # Yesil


def run_controller_suite(mode: str, base_port: int) -> dict[str, dict[str, np.ndarray]]:
    """Verilen kontrolcu modu ('pid' veya 'lqi') icin 5 Webots senaryosunu kosar."""
    webots_exe = simulation.get_webots_executable()
    world_path = PROJECT_ROOT / "webots" / "worlds" / "webots_self_balancing_robot.wbt"

    specs = {
        "push": (3000, {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5"}),
        "driving": (2600, {"TEST_DRIVE_COMMANDS": "200:W,650:SPACE,1600:S,2100:SPACE"}),
        "turns": (2200, {"TEST_DRIVE_COMMANDS": "200:A,700:SPACE,1000:D,1500:SPACE"}),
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
            )
            traces[name] = load_csv_columns(ev_path)
    return traces


def plot_pid_vs_lqi(
    pid_tr: dict[str, dict[str, np.ndarray]],
    lqi_tr: dict[str, dict[str, np.ndarray]],
) -> Path:
    """6 panelli Kaskad PID vs. 5-Durumlu LQI karsilastirma grafigini uretir."""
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

    fig, axes = plt.subplots(3, 2, figsize=(14.0, 12.2))
    fig.suptitle(
        "Kontrolcü Karşılaştırması: Kaskad PID vs. 5-Durumlu Ayrık Zamanlı LQI (DARE, Webots Tohum=42)",
        fontsize=13.5,
        fontweight="bold",
        y=0.985,
    )

    # ------------------------------------------------------------------
    # Panel (0, 0): +/-1.5 N Durtme Toparlanmasi - Govde Egim Acisi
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
        label=f"Kaskad PID (Tepe: {p_peak:.2f}°, Son 3s RMS: {p_tail_vel*1000:.2f} mm/s)",
    )
    ax.plot(
        l_psh["time"],
        l_psh["pitch"],
        color=COLOR_LQI,
        lw=1.5,
        label=f"5-Durumlu LQI (Tepe: {l_peak:.2f}°, Son 3s RMS: {l_tail_vel*1000:.2f} mm/s)",
    )
    ax.axvline(5.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.axvline(17.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Eğim Açısı (derece)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ymax = max(p_peak, l_peak, 2.0)
    ax.set_ylim(-ymax * 1.25, ymax * 1.38)
    ax.set_title("Modül A: +/-1.5 N Dürtme Sırasında Gövde Eğim Yanıtı", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.0)
    ax.grid(True)

    # ------------------------------------------------------------------
    # Panel (0, 1): Modul B Surus & Durdurma Sonrasi Konum Oturmasi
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

    ax.axhspan(0.80, 1.20, color="#27AE60", alpha=0.12, label="Hedef Bölge (0.80–1.20 m)")
    ax.axvspan(13.0, 16.0, color="#F39C12", alpha=0.14, label="3s Duruş Penceresi (13–16 s)")
    ax.plot(
        p_drv["time"],
        p_pos,
        color=COLOR_PID,
        lw=1.4,
        ls="--",
        label=f"PID ({p_hold_dist:.3f} m | Duruş RMS: {p_hold_vel_rms:.2f} mm/s)",
    )
    ax.plot(
        l_drv["time"],
        l_pos,
        color=COLOR_LQI,
        lw=1.7,
        label=f"LQI ({l_hold_dist:.3f} m | Duruş RMS: {l_hold_vel_rms:.2f} mm/s)",
    )
    ax.set_ylabel("Katedilen Mesafe (m)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylim(-0.15, max(float(np.max(p_pos)), float(np.max(l_pos)), 1.25) * 1.28)
    ax.set_title("Modül B: İleri/Geri Sürüş ve Fren Sonrası Konum Oturması", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=7.9)
    ax.grid(True)

    # ------------------------------------------------------------------
    # Panel (1, 0): +1.0° IMU Montaj Ofseti Altinda Konum Stabilitesi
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
        label=f"Kaskad PID (Max |Y|: {p_max_drift:.1f} cm)",
    )
    ax.plot(
        l_off["time"],
        l_drift_cm,
        color=COLOR_LQI,
        lw=1.7,
        label=f"5-Durumlu LQI (Max |Y|: {l_max_drift:.1f} cm)",
    )
    ax.axhline(15.0, color="#7F8C8D", ls=":", lw=1.0)
    ax.axhline(-15.0, color="#7F8C8D", ls=":", lw=1.0)
    ax.set_ylabel("Konum Sapması Y (cm)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ymax_off = max(p_max_drift, l_max_drift, 16.0)
    ax.set_ylim(-ymax_off * 1.15, ymax_off * 1.38)
    ax.set_title("Gürbüzlük: +1.0° IMU Montaj Ofseti Telafisi", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.4)
    ax.grid(True)

    # ------------------------------------------------------------------
    # Panel (1, 1): Motor Gerilimi ve Ortalama Batarya Akimi (Verimlilik)
    # ------------------------------------------------------------------
    ax = axes[1, 1]
    w_over_2r = CONFIG.mechanics.track_width / (2.0 * CONFIG.mechanics.wheel_radius)

    def _compute_ibatt(ev: dict[str, np.ndarray]) -> np.ndarray:
        vals = []
        for vl, vr, om, yr in zip(
            ev["left_volts"], ev["right_volts"], ev["omega"], ev["yaw_rate"]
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
        label=f"Kaskad PID (Sürüş Ort. Akım: {p_i_mean:.3f} A)",
    )
    ax.plot(
        l_drv["time"],
        l_ibatt,
        color=COLOR_LQI,
        lw=1.4,
        label=f"5-Durumlu LQI (Sürüş Ort. Akım: {l_i_mean:.3f} A)",
    )
    ax.set_ylabel("Toplam Batarya Akımı (A)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    imax = max(float(np.max(p_ibatt)), float(np.max(l_ibatt)), 0.5)
    ax.set_ylim(0.0, imax * 1.28)
    ax.set_title("Enerji Verimliliği: Sürüş Sırasında Anlık Batarya Akımı (12 V)", fontsize=10.5)
    ax.legend(loc="upper right", fontsize=8.3)
    ax.grid(True)

    # ------------------------------------------------------------------
    # Panel (2, 0): Modul C 2.5 cm TCRT5000 Otonom IR Yanaşma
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
        label=f"PID (Ön Y={float(p_fy[-1]):.3f} m, |Yaw|={p_yaw_fin:.1f}°)",
    )
    ax.plot(
        l_fx,
        l_fy,
        color=COLOR_LQI,
        lw=1.8,
        label=f"LQI (Ön Y={float(l_fy[-1]):.3f} m, |Yaw|={l_yaw_fin:.1f}°)",
    )
    ax.axhline(1.453, color="#D9534F", ls="-", lw=2.0, alpha=0.65, label="Tampon Yüzeyi (Y = 1.453 m)")
    ax.scatter([0.0], [1.453], color="#27AE60", marker="s", s=65, zorder=6)
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9, alpha=0.6)
    ax.set_ylabel("Ön Tampon Y Konumu (m)", fontweight="bold")
    ax.set_xlabel("Ön Tampon X Konumu (cm)", fontweight="bold")
    ax.set_xlim(-14.0, 14.0)
    ax.set_ylim(1.13, 1.49)
    ax.set_title("Modül C: 2.5 cm TCRT5000 İstasyona Otonom IR Yanaşma", fontsize=10.5)
    ax.legend(loc="lower right", fontsize=8.0)
    ax.grid(True)

    # ------------------------------------------------------------------
    # Panel (2, 1): Nicel Karsilastirma Ozeti (PID = %100 Referans)
    # ------------------------------------------------------------------
    ax = axes[2, 1]
    metric_labels = [
        "1.5 N İtme Sonrası\nSon 3s Hız RMS",
        "1.5 N Dürtme\nTepe Eğim Sapması",
        "Sürüş Sonrası 3s\nDuruş Hız RMS",
        "Sürüş Ortalama\nBatarya Akımı",
        "+1.0° IMU Ofseti\nMax |Y| Sapma",
    ]
    pid_vals = [p_tail_vel * 1000.0, p_peak, p_hold_vel_rms, p_i_mean * 1000.0, p_max_drift]
    lqi_vals = [l_tail_vel * 1000.0, l_peak, l_hold_vel_rms, l_i_mean * 1000.0, l_max_drift]
    units = [" mm/s", "°", " mm/s", " mA", " cm"]

    pct_lqi = [(lv / pv * 100.0) if pv > 1e-9 else 100.0 for pv, lv in zip(pid_vals, lqi_vals)]
    y_idx = np.arange(len(metric_labels))

    ax.barh(y_idx + 0.17, [100.0] * len(metric_labels), height=0.30, color=COLOR_PID, alpha=0.50, label="Kaskad PID (%100 Referans)")
    bars = ax.barh(
        y_idx - 0.17,
        pct_lqi,
        height=0.30,
        color=[COLOR_LQI if p <= 100.0 else "#E67E22" for p in pct_lqi],
        alpha=0.90,
        label="5-Durumlu LQI (% PID'e Göre; Küçük = Daha İyi)",
    )
    ax.axvline(100.0, color=COLOR_REF, ls="--", lw=1.0)
    ax.set_yticks(y_idx)
    ax.set_yticklabels(metric_labels, fontsize=8.3)
    ax.set_ylim(4.65, -1.25)
    max_pct = max([100.0, *pct_lqi])
    ax.set_xlim(0.0, max_pct * 1.85)
    ax.set_xlabel("Kaskad PID'e Göre Bağıl Değer (%)", fontweight="bold")
    ax.set_title("Nicel Performans Özeti (Gerçek Webots: PID -> LQI)", fontsize=10.5)
    ax.legend(loc="upper center", ncol=2, fontsize=7.6, frameon=True)
    ax.grid(True, axis="x")

    for bar, pv, lv, u, pct in zip(bars, pid_vals, lqi_vals, units, pct_lqi):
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
    print("Kaskad PID ve 5-Durumlu LQI Webots karsilastirmasi baslatiliyor...")
    pid_traces = run_controller_suite("pid", 1350)
    lqi_traces = run_controller_suite("lqi", 1360)
    out = plot_pid_vs_lqi(pid_traces, lqi_traces)
    print(f"[OK] PID vs LQI karsilastirma grafigi kaydedildi: {out}")


if __name__ == "__main__":
    main()
