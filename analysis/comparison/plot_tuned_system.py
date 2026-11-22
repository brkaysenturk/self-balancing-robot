#!/usr/bin/env python3
"""
================================================================================
MODUL: WEBOTS DIJITAL IKIZ VE SISTEM DINAMIGI GRAFIK MOTORU (PLOT TUNED SYSTEM)
================================================================================
Bu betik; Webots R2025a fizik motorunu dogrudan baslatarak (veya mevcut dogrulama
izlerini kullanarak) iki tekerlekli denge robotunun tum sartname modullerini
(Modul A: 30s Statik Denge ve Durtme Toparlanmasi, Modul B: 0.8-1.2 m Surus ve
3s Durus, Diferansiyel PI Donus, Modul E: Ilac Kutusu Emniyeti ve JGB37/MPU-6050
Alt Sistem Karakteristikleri) 300 DPI akademik makale kalitesinde gorsellestirir.

URETILEN GRAFIKLER (analysis/figures/python/):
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
PID_DIR = PROJECT_ROOT / "analysis" / "controllers" / "pid"
for p in (str(PROJECT_ROOT), str(PID_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from self_balancing_robot import CONFIG, DCMotorModel, IRHomingController, PIDController
import simulation_runner as simulation
from simulation_runner import KEYS

FIG_DIR = PROJECT_ROOT / "analysis" / "figures" / "python"
FIG_DIR.mkdir(parents=True, exist_ok=True)

# Akademik grafik stil ayarlari (300 DPI, yuksek kontrast)
plt.rcParams["font.sans-serif"] = "DejaVu Sans"
plt.rcParams["axes.edgecolor"] = "#333333"
plt.rcParams["axes.linewidth"] = 1.0
plt.rcParams["grid.color"] = "#E0E0E0"
plt.rcParams["grid.linestyle"] = "--"
plt.rcParams["grid.alpha"] = 0.75

COLOR_PRIMARY = "#0055A5"    # Guclu Mavi (Gercek Fizik / Konum)
COLOR_SECONDARY = "#27AE60"  # Yesil (Filtre Kestirimi / Sag Tekerlek)
COLOR_ACCENT = "#D9534F"     # Kirmizi (Limit / Durtme / Hedef)
COLOR_ACTUATOR = "#E67E22"   # Turuncu (Motor Gerilimi / Tork)
COLOR_PURPLE = "#8E44AD"     # Mor (Acisal Hiz / Kayma)
COLOR_REF = "#222222"        # Koyu Gri / Siyah (Referans)


def safe_savefig(fig: plt.Figure, path: Path, dpi: int = 300) -> None:
    """Grafikleri cakisik dosya kilitlerine takilmadan guvenle kaydeder."""
    try:
        fig.savefig(str(path), dpi=dpi, bbox_inches="tight", facecolor="white")
    except Exception:
        tmp = path.with_name(path.stem + "_tmp" + path.suffix)
        fig.savefig(str(tmp), dpi=dpi, bbox_inches="tight", facecolor="white")
        try:
            os.replace(str(tmp), str(path))
        except Exception:
            pass
    plt.close(fig)


def load_csv_columns(path: Path) -> dict[str, np.ndarray]:
    """CSV dosyasini sutun bazli NumPy dizilerine yukler."""
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run_webots_scenarios() -> dict[str, dict[str, dict[str, np.ndarray]]]:
    """
    Webots uzerinde 3 temel dogrulama senaryosunu (push, driving, turns) kosturur
    ve hem evaluation.csv hem telemetry.csv izlerini dondurur.
    """
    webots_exe = simulation.get_webots_executable()
    controller = PIDController()
    params = {key: getattr(controller, key) for key in KEYS}

    scenarios = {
        "push": (3000, "", "500:1.5,1700:-1.5"),
        "driving": (2600, "200:W,650:SPACE,1600:S,2100:SPACE", ""),
        "turns": (2200, "200:A,700:SPACE,1000:D,1500:SPACE", ""),
    }

    old_scenarios = simulation.SCENARIOS
    simulation.SCENARIOS = scenarios
    try:
        with tempfile.TemporaryDirectory() as tmp_dir:
            out = Path(tmp_dir) / "webots_plots"
            runner = simulation.Runner(out, webots_exe, 1295)
            cost, metrics = runner.evaluate(params, "nominal", [42])
            if cost >= 1e6:
                raise RuntimeError(f"Webots senaryo kosusu basarisiz: {metrics}")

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
                env.pop("TEST_INIT_POSE", None)
                env.pop("TEST_DRIVE_COMMANDS", None)
                env.pop("TEST_PUSH_COMMANDS", None)
                env.pop("DOMAIN_V_BATTERY", None)
                env.pop("DOMAIN_MASS_SCALE", None)
                env.pop("DOMAIN_PITCH_OFFSET_DEG", None)
                env.update(extra_env)
                subprocess.run(
                    [
                        webots_exe,
                        f"--port={port}",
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
                )
                return {
                    "eval": load_csv_columns(run_dir / "evaluation.csv"),
                    "telem": load_csv_columns(run_dir / "telemetry.csv"),
                }

            # 4. Senaryo: 38 kHz IR Alıcı-Verici İstasyona Otonom Yanaşma (3 Farklı Konum)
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
                {"TEST_INIT_POSE": "-0.12,1.15,1.40", "TEST_DRIVE_COMMANDS": "100:H"},
            )

            # 5. Senaryo: Gürbüzlük / Domain Randomization (Düşük Pil, +10% Kütle, +1° IMU Ofset)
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
    finally:
        simulation.SCENARIOS = old_scenarios


def plot_fig1_static_balance_and_push(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 1: 30s Statik Denge ve +/-1.5 N Dis Durtme Toparlanma Analizi (Modul A & E)."""
    ev = data["eval"]
    tm = data["telem"]
    t = ev["time"]

    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    fig.suptitle(
        "Modül A & E: 30 Saniye Statik Denge ve +/-1.5 N Dürtme Toparlanma Yanıtı (Webots R2025a)",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Gövde Eğim Açısı (Gerçek vs Tamamlayıcı Filtre)
    ax = axes[0]
    ax.plot(t, ev["pitch"], color=COLOR_PRIMARY, lw=1.5, label="Gerçek Eğim Açısı (pitch_deg)")
    ax.plot(
        tm["time_s"],
        tm["pitch_est_deg"],
        color=COLOR_SECONDARY,
        lw=1.1,
        ls="--",
        label="Tamamlayıcı Filtre Kestirimi (%98 Gyro + %2 Accel)",
    )
    ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.2, label="+1.5 N Dürtme (t = 5.0 s, 80 ms)")
    ax.axvline(17.0, color=COLOR_PURPLE, ls=":", lw=1.2, label="-1.5 N Dürtme (t = 17.0 s, 80 ms)")
    ax.set_ylabel("Eğim Açısı (derece)", fontweight="bold")
    ax.set_title(
        f"Gövde Eğim Açısı | Tepe Sapma: {np.max(np.abs(ev['pitch'])):.2f} derece "
        f"(Optimizasyon Sınırı: +/-15 derece, E-Stop: +/-{CONFIG.mechanics.fall_limit_deg:.0f} derece)",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5, ncol=2)
    ax.grid(True)

    # Panel 2: Açısal Hız (Gyro X)
    ax = axes[1]
    ax.plot(t, np.degrees(ev["rate"]), color=COLOR_PURPLE, lw=1.3, label="Gövde Açısal Hızı (derece/s)")
    ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.2)
    ax.axvline(17.0, color=COLOR_PURPLE, ls=":", lw=1.2)
    ax.set_ylabel("Açısal Hız (derece/s)", fontweight="bold")
    ax.set_title("MPU-6050 Jiroskop Eğim Açısal Hız Yanıtı ve Sönümleme", fontsize=10)
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 3: Doğrusal Hız ve Konum Tutma
    ax = axes[2]
    ax.plot(t, ev["velocity"], color=COLOR_PRIMARY, lw=1.4, label="Doğrusal Hız (m/s)")
    ax.axhline(0.0, color=COLOR_REF, ls="--", lw=0.9, label="Referans Hız (0.0 m/s)")
    ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.2)
    ax.axvline(17.0, color=COLOR_PURPLE, ls=":", lw=1.2)
    ax.set_ylabel("Çizgisel Hız (m/s)", fontweight="bold")
    tail_rms = float(np.sqrt(np.mean(ev["velocity"][t >= 27.0] ** 2)))
    ax.set_title(f"Dürtme Sonrası Hız Sönümleme | Son 3s RMS Hız: {tail_rms:.4f} m/s (< 0.02 m/s)", fontsize=10)
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 4: TB6612 Motor Gerilimi ve Tekerlek Torku
    ax = axes[3]
    ax.plot(t, ev["left_volts"], color=COLOR_ACTUATOR, lw=1.3, label="TB6612 Motor Gerilimi (V)")
    ax.axhline(CONFIG.motor.v_battery, color=COLOR_ACCENT, ls="--", lw=0.8, alpha=0.6, label="+/-12V Doyum Sınırı")
    ax.axhline(-CONFIG.motor.v_battery, color=COLOR_ACCENT, ls="--", lw=0.8, alpha=0.6)
    ax.set_ylabel("Motor Gerilimi (V)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_title(
        f"Kaskad PD Gerilim Komutu (KP_VOLT={CONFIG.control.kp_volt:.2f}, KD_VOLT={CONFIG.control.kd_volt:.2f}) | İlaç Kutusu Düşme: {int(np.max(ev['box_dropped']))}",
        fontsize=10,
    )
    ax.set_ylim(-13.5, 13.5)
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig1_static_balance_and_push_recovery.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig2_driving_and_hold(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 2: Modül B & E İleri Sürüş (0.8-1.2 m), 3s Konum Tutma ve Geri Sürüş."""
    ev = data["eval"]
    t = ev["time"]
    pos_rel = ev["position"] - ev["position"][0]

    stop_mask = (t >= 13.0) & (t < 16.0)
    hold_dist = float(np.mean(pos_rel[stop_mask]))
    hold_vel_mean = float(np.mean(np.abs(ev["velocity"][stop_mask])))

    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    fig.suptitle(
        "Modül B & E: Kablosuz Yönlendirme (0.8–1.2 m İleri Sürüş, Frenleme/Duruş ve Geri Sürüş)",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Katedilen Mesafe
    ax = axes[0]
    ax.plot(t, pos_rel, color=COLOR_PRIMARY, lw=1.8, label="Robot Y Ekseni Konumu (m)")
    ax.axhspan(0.80, 1.20, color=COLOR_SECONDARY, alpha=0.15, label="Şartname Hedef Bölgesi (0.80 m – 1.20 m)")
    ax.axvspan(13.0, 16.0, color=COLOR_ACTUATOR, alpha=0.15, label="3 Saniye Hareketsiz Duruş Penceresi (13–16 s)")
    ax.set_ylabel("Mesafe (m)", fontweight="bold")
    ax.set_title(
        f"Katedilen Fiziksel Mesafe | Duruş Penceresi Ortalaması: {hold_dist:.3f} m (Şartname: 0.80–1.20 m)",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 2: Doğrusal Hız Takibi
    ax = axes[1]
    cmd_step = ev["cmd_target"] if "cmd_target" in ev else ev["target"]
    ax.plot(t, cmd_step, color=COLOR_REF, ls="--", lw=1.3, label="Eldiven Hız Komutu (desired_v)")
    if "cmd_target" in ev:
        ax.plot(t, ev["target"], color=COLOR_ACTUATOR, ls=":", lw=1.4, label="Rampa Referans Hızı (target_velocity)")
    ax.plot(t, ev["velocity"], color=COLOR_PRIMARY, lw=1.5, label="Gerçek Gövde Çizgisel Hızı (m/s)")
    ax.axvspan(13.0, 16.0, color=COLOR_ACTUATOR, alpha=0.15)
    ax.set_ylabel("Hız (m/s)", fontweight="bold")
    ax.set_title(
        f"Doğrusal Hız Takibi ve Frenleme | Duruş Ortalama Hızı: {hold_vel_mean:.4f} m/s (< 0.02 m/s)",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 3: Sürüş Esnasında Gövde Eğim Açısı
    ax = axes[2]
    ax.plot(t, ev["pitch"], color=COLOR_PURPLE, lw=1.4, label="Gövde Eğim Açısı (derece)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_ylabel("Eğim Açısı (derece)", fontweight="bold")
    ax.set_title(
        f"Dış Döngü Hız-Eğim Kaskad Yanıtı (KP_VEL_DRIVE={CONFIG.control.kp_vel_drive:.4f}, KP_POS={CONFIG.control.kp_pos:.4f})",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 4: Motor Gerilimi ve Tekerlek Kayması
    ax = axes[3]
    ax.plot(t, ev["left_volts"], color=COLOR_ACTUATOR, lw=1.2, label="Sol Motor Gerilimi (V)")
    ax.plot(t, ev["right_volts"], color=COLOR_SECONDARY, lw=1.2, ls="--", label="Sağ Motor Gerilimi (V)")
    ax.set_ylabel("Gerilim (V)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_title(
        f"Tekerlek Gerilim Komutları ve Ters EMK İleri Beslemesi (%85) | Azami Kayma Hızı: {np.max(ev['slip_speed']):.4f} m/s",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig2_driving_and_position_hold.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig3_turning_and_slip(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 3: Denge Öncelikli Diferansiyel PI Dönüş Kontrolü ve Kayma Analizi (Modül B)."""
    ev = data["eval"]
    t = ev["time"]

    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    fig.suptitle(
        "Modül B: Enkoder Geri Beslemeli Diferansiyel PI Dönüş Kontrolü ve Tekerlek Kayma Analizi",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel 1: Yaw Rate (Dönüş Açısal Hızı) Takibi
    ax = axes[0]
    ax.plot(t, ev["yaw_target"], color=COLOR_REF, ls="--", lw=1.5, label="Hedef Gövde Dönüş Hızı (rad/s)")
    ax.plot(t, ev["yaw_rate"], color=COLOR_PRIMARY, lw=1.5, label="Gerçek Gövde Dönüş Hızı (yaw_rate)")
    ax.set_ylabel("Dönüş Hızı (rad/s)", fontweight="bold")
    left_turn_mean = float(np.mean(ev["yaw_rate"][(t > 4.0) & (t < 6.5)]))
    right_turn_mean = float(np.mean(ev["yaw_rate"][(t > 12.0) & (t < 14.5)]))
    target_yaw = (
        2.0 * CONFIG.mechanics.wheel_radius * CONFIG.mechanics.turn_speed / CONFIG.mechanics.track_width
    )
    ax.set_title(
        f"Sola ve Sağa Yerinde Dönüş Takibi | Sol Ort.: {left_turn_mean:+.3f} rad/s, "
        f"Sağ Ort.: {right_turn_mean:+.3f} rad/s (Hedef: +/-{target_yaw:.2f} rad/s)",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 2: Sol ve Sağ Tekerlek Diferansiyel Gerilimleri
    ax = axes[1]
    ax.plot(t, ev["left_volts"], color=COLOR_PRIMARY, lw=1.3, label="Sol Motor Gerilimi (V)")
    ax.plot(t, ev["right_volts"], color=COLOR_ACTUATOR, lw=1.3, label="Sağ Motor Gerilimi (V)")
    ax.set_ylabel("Motor Gerilimi (V)", fontweight="bold")
    ax.set_title(
        f"Diferansiyel PI Dönüş Gerilimleri (KP_TURN={CONFIG.control.kp_turn:.2f}, KI_TURN={CONFIG.control.ki_turn:.2f}, Azami Dönüş Payı={CONFIG.control.max_turn_volts:.1f} V)",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 3: Dönüş Sırasında Gövde Eğim Kararlılığı
    ax = axes[2]
    ax.plot(t, ev["pitch"], color=COLOR_SECONDARY, lw=1.4, label="Gövde Eğim Açısı (derece)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_ylabel("Eğim Açısı (derece)", fontweight="bold")
    ax.set_title(
        f"Dönüş Sırasında Denge Kararlılığı | Azami Eğim Sapması: {np.max(np.abs(ev['pitch'])):.3f} derece",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel 4: Tekerlek Zemin Kayma Hızı (Slip Speed)
    ax = axes[3]
    ax.plot(t, ev["slip_speed"], color=COLOR_PURPLE, lw=1.3, label="Tekerlek Zemin Kayma Hızı (m/s)")
    ax.axhline(0.05, color=COLOR_ACCENT, ls="--", lw=1.1, label="Kabul Edilebilir Kayma Eşiği (0.05 m/s)")
    ax.set_ylabel("Kayma Hızı (m/s)", fontweight="bold")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    slip_frac = float(np.mean(np.abs(ev["slip_speed"]) > 0.05)) * 100.0
    ax.set_title(
        f"Tekerlek-Zemin Temas Kayması (coulombFriction=1.8) | 0.05 m/s Üzeri Oran: %{slip_frac:.2f}",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig3_differential_turning_and_slip.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig4_fusion_and_motor(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 4: Tamamlayıcı Filtre Kestirim Doğruluğu ve JGB37-520 Elektromekanik Karakteristiği."""
    tm = data["push"]["telem"]
    t = tm["time_s"]
    est_err = tm["pitch_est_deg"] - tm["pitch_deg"]
    rmse_deg = float(np.sqrt(np.mean(est_err ** 2)))

    motor = DCMotorModel()
    omegas = np.linspace(-25.0, 25.0, 300)
    volts_list = [3.0, 6.0, 9.0, 12.0]

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5))
    fig.suptitle(
        "Alt Sistem Doğrulaması: MPU-6050 Tamamlayıcı Filtre ve JGB37-520 + TB6612 Motor Modeli",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel (0,0): Tamamlayıcı Filtre vs Gerçek Eğim (Dürtme Yakın Plan)
    ax = axes[0, 0]
    zoom = (t >= 4.0) & (t <= 10.0)
    ax.plot(t[zoom], tm["pitch_deg"][zoom], color=COLOR_PRIMARY, lw=1.6, label="Gerçek Eğim (Webots IMU)")
    ax.plot(
        t[zoom],
        tm["pitch_est_deg"][zoom],
        color=COLOR_SECONDARY,
        ls="--",
        lw=1.4,
        label=f"2-Durumlu [pitch, bias] Filtre (alpha={CONFIG.fusion.alpha:.2f})",
    )
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("Eğim Açısı (derece)", fontweight="bold")
    ax.set_title("Dürtme Anında Filtre Takibi (4.0 s – 10.0 s Yakın Plan)", fontsize=10)
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel (0,1): Filtre Kestirim Hatası Dağılımı
    ax = axes[0, 1]
    ax.plot(t, est_err, color=COLOR_PURPLE, lw=1.0, label=f"Kestirim Hatası (RMSE = {rmse_deg:.4f} derece)")
    ax.axhline(0.0, color=COLOR_REF, ls="--", lw=0.9)
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("Kestirim Hatası (derece)", fontweight="bold")
    ax.set_title(
        f"MPU-6050 Gürültüsü Altında Açı Kestirim Hatası (gyro_std={CONFIG.fusion.gyro_noise_std}, accel_std={CONFIG.fusion.accel_noise_std})",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel (1,0): JGB37 Tork - Açısal Hız Eğrileri (Farklı Gerilimlerde)
    ax = axes[1, 0]
    palette = [COLOR_SECONDARY, COLOR_PRIMARY, COLOR_ACTUATOR, COLOR_ACCENT]
    for v_cmd, col in zip(volts_list, palette):
        torques = [motor.compute_torque(v_cmd, w)[0] for w in omegas]
        ax.plot(omegas, torques, color=col, lw=1.6, label=f"V_uygulanan = +{v_cmd:.0f} V")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_xlabel("Tekerlek Açısal Hızı (rad/s)", fontweight="bold")
    ax.set_ylabel("Net Çıkış Torku (N*m)", fontweight="bold")
    ax.set_title(
        f"JGB37-520 (30:1) Tork-Hız Karakteristiği (R_top={motor.r_armature + motor.driver_resistance:.1f} Ohm)",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel (1,1): Ölü Bölge (Deadband) ve Pürüzsüz Sürtünme Telafisi
    ax = axes[1, 1]
    u_raw = np.linspace(-3.0, 3.0, 400)
    u_comp = u_raw + 0.75 * motor.deadband_volts * np.tanh(CONFIG.control.stiction_tanh_gain * u_raw)
    tau_uncomp = [motor.compute_torque(u, 0.0)[0] for u in u_raw]
    tau_comp = [motor.compute_torque(u, 0.0)[0] for u in u_comp]
    ax.plot(u_raw, tau_uncomp, color=COLOR_ACCENT, ls="--", lw=1.5, label="Telafisiz Kalkış Torku (Ölü Bölgeli)")
    ax.plot(
        u_raw,
        tau_comp,
        color=COLOR_PRIMARY,
        lw=1.6,
        label=f"Yumuşak Telafili Tork (0.75x deadband={motor.deadband_volts:.2f} V)",
    )
    ax.set_xlabel("Ham Kontrolcü Gerilim Komutu u_balance (V)", fontweight="bold")
    ax.set_ylabel("Kalkış Mil Torku (N*m, omega=0)", fontweight="bold")
    ax.set_title("Kalkış Ölü Bölgesi (Breakaway) ve Tanh Sürtünme Telafisi", fontsize=10)
    ax.legend(loc="upper left", fontsize=8.5)
    ax.grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig4_sensor_fusion_and_motor_characteristics.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig5_ir_homing_docking(data: dict[str, dict[str, np.ndarray]]) -> Path:
    """Fig 5: Modül C & E 38 kHz IR Alıcı-Verici İstasyona Otonom Yanaşma Analizi."""
    ev = data["eval"]
    t = ev["time"]

    # 2x TSOP2238 IR alıcılarının 30 cm yaklaşma konisi boyunca açısal ve mesafesel sinyal profili
    homing = IRHomingController()
    bearings_deg = np.linspace(-55.0, 55.0, 300)
    ir_left_curve = []
    ir_right_curve = []
    ir_diff_curve = []
    for b_deg in bearings_deg:
        r = homing.read_receivers(
            robot_xy=(0.0, 1.18),
            robot_yaw_rad=math.radians(b_deg),
            beacon_xy=(0.0, 1.462),
        )
        ir_left_curve.append(r.ir_left)
        ir_right_curve.append(r.ir_right)
        ir_diff_curve.append(r.ir_diff)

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

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5))
    fig.suptitle(
        "Modül C & E: 2x TSOP2238 + 2x 38 kHz IR LED & 28 mm Siyah Bölme S-Eğrisi Yanaşması",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # Panel (0,0): 2x TSOP2238 Sol/Sağ Alıcı Sinyal Şiddeti ve Fark Karakteristiği
    ax = axes[0, 0]
    ax.plot(bearings_deg, ir_left_curve, color=COLOR_PRIMARY, lw=1.6, label="Sol TSOP2238 Alıcı (X = -42.5 mm)")
    ax.plot(bearings_deg, ir_right_curve, color=COLOR_SECONDARY, lw=1.6, label="Sağ TSOP2238 Alıcı (X = +42.5 mm)")
    ax.plot(bearings_deg, ir_diff_curve, color=COLOR_ACCENT, ls="--", lw=1.5, label="Normalize Fark Sinyali (ir_diff)")
    ax.axvline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_xlabel("İstasyon Yönelim Açısı / Bearing (derece)", fontweight="bold")
    ax.set_ylabel("Normalize IR Sinyal Şiddeti", fontweight="bold")
    ax.set_title("85 mm Aralıklı Çift TSOP2238 Alıcı Diferansiyel Yönelim Karakteristiği", fontsize=10)
    ax.legend(loc="lower right", fontsize=8.0)
    ax.grid(True)

    # Panel (0,1): İstasyona Kalan Mesafe ve Hedef Duruş
    ax = axes[0, 1]
    ax.plot(t, front_dist_cm, color=COLOR_PRIMARY, lw=1.8, label="Robot Ön Kenar – IR Verici Mesafesi (cm)")
    ax.axhline(
        CONFIG.homing.dock_stop_distance_m * 100.0,
        color=COLOR_ACCENT,
        ls="--",
        lw=1.3,
        label=f"Frenleme Başlangıç Eşiği ({CONFIG.homing.dock_stop_distance_m * 100:.1f} cm)",
    )
    ax.axhspan(0.0, 30.0, color=COLOR_SECONDARY, alpha=0.12, label="30 cm Yaklaşma Bölgesi")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("İstasyona Mesafe (cm)", fontweight="bold")
    ax.set_title(
        f"Son Mesafe: {final_dist_cm:.1f} cm | Son Ön Y: {final_front_y:.3f} m | "
        f"Son |X|: {final_x_cm:.2f} cm | Son |Yaw|: {final_yaw_deg:.1f}°",
        fontsize=9.5,
    )
    ax.legend(loc="upper right", fontsize=8.0)
    ax.grid(True)

    # Panel (1,0): Yanaşma Esnasında Doğrusal Hız ve Dönüş Hızı
    ax = axes[1, 0]
    ax.plot(t, ev["velocity"], color=COLOR_PRIMARY, lw=1.5, label="Doğrusal Yaklaşma Hızı (m/s)")
    ax.plot(t, ev["yaw_rate"], color=COLOR_PURPLE, lw=1.3, ls="--", label="Gövde Dönüş Hızı yaw_rate (rad/s)")
    ax.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("Hız (m/s) / Dönüş (rad/s)", fontweight="bold")
    ax.set_title("Açısal Hizalanma, Hassas Yanaşma (Creep Speed) ve Otomatik Duruş", fontsize=10)
    ax.legend(loc="upper right", fontsize=8.5)
    ax.grid(True)

    # Panel (1,1): Yanaşma Esnasında Gövde Eğimi ve Motor Gerilimleri
    ax = axes[1, 1]
    ax.plot(t, ev["pitch"], color=COLOR_SECONDARY, lw=1.5, label="Gövde Eğim Açısı (derece)")
    ax.plot(t, ev["left_volts"], color=COLOR_ACTUATOR, lw=1.1, alpha=0.85, label="Sol Motor Gerilimi (V)")
    ax.plot(t, ev["right_volts"], color=COLOR_PRIMARY, lw=1.1, ls="--", alpha=0.85, label="Sağ Motor Gerilimi (V)")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("Eğim (derece) / Gerilim (V)", fontweight="bold")
    ax.set_title(
        f"Yanaşma Sırasında Denge Kararlılığı | İlaç Kutusu Düşme: {int(np.max(ev['box_dropped']))}",
        fontsize=10,
    )
    ax.legend(loc="upper right", fontsize=8.0)
    ax.grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig5_ir_homing_docking_response.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig6_ir_homing_2d_scurve_map(traces: dict[str, dict[str, dict[str, np.ndarray]]]) -> Path:
    """Fig 6: Kuş Bakışı 2D S-Eğrisi Yörünge ve Dual-Beam Optik Koridor Haritası."""
    beacon_y = 1.462
    bumper_y = 1.453
    fwd_off = CONFIG.homing.receiver_forward_offset_m

    fig = plt.figure(figsize=(14, 7.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], wspace=0.28, hspace=0.34)
    ax_map = fig.add_subplot(gs[:, 0])
    ax_x = fig.add_subplot(gs[0, 1])
    ax_yaw = fig.add_subplot(gs[1, 1], sharex=ax_x)

    fig.suptitle(
        "Modül C & E: Kuş Bakışı 2D S-Eğrisi Yörünge Haritası ve 2x 38 kHz IR LED Optik Koridoru",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    # 1. Optik Koridor Bölgeleri (28 mm Mat Siyah Bölme Gölgelemesi)
    y_grid = np.linspace(1.06, beacon_y, 200)
    half_corr_cm = (0.007 + 0.038 * np.maximum(0.0, beacon_y - y_grid)) * 100.0
    ax_map.fill_betweenx(y_grid, -24.0, -half_corr_cm, color="#AED6F1", alpha=0.22, label="Sol LED Bölgesi (%12.5 -> +0.48)")
    ax_map.fill_betweenx(y_grid, -half_corr_cm, half_corr_cm, color="#A9DFBF", alpha=0.32, label="Orta Koridor (%40 -> 0.0)")
    ax_map.fill_betweenx(y_grid, half_corr_cm, 24.0, color="#FAD7A0", alpha=0.22, label="Sağ LED Bölgesi (%27.5 -> -0.48)")

    # 2. Şartname 30 cm / +/-45 Derece Yaklaşma Konisi
    angles = np.linspace(-math.pi / 4.0, math.pi / 4.0, 120)
    cone_x = 30.0 * np.sin(angles)
    cone_y = beacon_y - 0.30 * np.cos(angles)
    ax_map.plot(cone_x, cone_y, color="#B7950B", ls="--", lw=1.3, label="30 cm / +/-45° Yaklaşma Konisi")
    ax_map.plot([0.0, cone_x[0]], [beacon_y, cone_y[0]], color="#B7950B", ls="--", lw=1.1)
    ax_map.plot([0.0, cone_x[-1]], [beacon_y, cone_y[-1]], color="#B7950B", ls="--", lw=1.1)

    # 3. Fiziksel İstasyon Geometrisi (Tampon, Mavi Huni Kılavuzları, 2x IR LED, 28 mm Siyah Bölme)
    ax_map.plot([-14.0, 14.0], [1.480, 1.480], color="#444444", lw=5.0, solid_capstyle="butt")
    ax_map.plot([-7.0, 7.0], [bumper_y, bumper_y], color=COLOR_ACCENT, lw=3.0, label="Tampon Ön Yüzeyi (Y = 1.453 m)")
    # Mavi huni kılavuz kolları (dış daralan + iç düz raylar)
    for sign in (-1.0, 1.0):
        # Dış daralan ray (center +/-10.4 cm, Y=1.4025 m, length 10.5 cm, rot +/-0.3756 rad)
        cx, cy = sign * 10.4, 1.4025
        ang = sign * 0.3756
        dx = 5.25 * math.sin(ang)
        dy = 0.0525 * math.cos(ang)
        ax_map.plot([cx - dx, cx + dx], [cy - dy, cy + dy], color="#1F77B4", lw=3.2)
        # İç düz ray (X = +/-8.5 cm, Y = 1.450..1.480 m)
        ax_map.plot([sign * 8.5, sign * 8.5], [1.450, 1.480], color="#1F77B4", lw=3.2)
    # 2x IR LED ve 28 mm Mat Siyah Bölme
    ax_map.scatter([-1.2, 1.2], [1.464, 1.464], color="#E74C3C", s=38, zorder=7, label="2x 38 kHz IR LED (X = +/-12 mm)")
    ax_map.plot([0.0, 0.0], [1.440, 1.468], color="#111111", lw=3.0, zorder=8, label="28 mm Siyah Bölme (DOCK_IR_SEPTUM)")

    # 4. Üç Senaryonun Gerçek Webots 2D Yörüngeleri
    runs = [
        ("homing", "Sol Çapraz (-10 cm, -12.6°)", COLOR_PRIMARY, "-"),
        ("homing_right", "Sağ Sınır (+14 cm, +16.0°)", COLOR_SECONDARY, "-"),
        ("homing_scan", "Kör Tarama (-12 cm, +80.0°)", COLOR_PURPLE, "--"),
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

        # Yörünge boyunca yönelim okları
        for idx in np.linspace(150, len(t) - 1, 5, dtype=int):
            u_dir = -math.sin(float(yaw[idx])) * 2.0
            v_dir = math.cos(float(yaw[idx])) * 0.020
            ax_map.annotate(
                "",
                xy=(front_x_cm[idx] + u_dir, front_y[idx] + v_dir),
                xytext=(front_x_cm[idx], front_y[idx]),
                arrowprops={"arrowstyle": "->", "color": col, "lw": 1.2},
            )

        # Sağ paneller: Yanal Sapma X(t) ve Gövde Açısı Yaw(t)
        ax_x.plot(t, x_cm, color=col, lw=1.6, ls=ls, label=f"{label} (Son: {abs(x_cm[-1]):.2f} cm)")
        ax_yaw.plot(t, np.degrees(yaw), color=col, lw=1.6, ls=ls, label=f"Son |Yaw|: {abs(math.degrees(float(yaw[-1]))):.1f}°")

    ax_map.set_xlim(-22.0, 22.0)
    ax_map.set_ylim(0.96, 1.50)
    ax_map.set_xlabel("Yanal Konum X (cm)", fontweight="bold")
    ax_map.set_ylabel("Boyuna Konum Y (m)", fontweight="bold")
    ax_map.set_title("Robot Ön Kenar Yörüngesi, Huni Kılavuzları ve Optik Koridorlar", fontsize=10.5)
    ax_map.legend(loc="lower center", fontsize=7.2, ncol=2, framealpha=0.94)
    ax_map.grid(True)

    ax_x.axhspan(-1.40, 1.40, color=COLOR_SECONDARY, alpha=0.14, label="Huni Güvenlik Koridoru (+/-1.40 cm)")
    ax_x.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax_x.set_ylabel("Yanal Sapma X (cm)", fontweight="bold")
    ax_x.set_title("Merkez Eksenine (X = 0) Yakınsama", fontsize=10.5)
    ax_x.legend(loc="upper right", fontsize=7.8)
    ax_x.grid(True)

    ax_yaw.axhspan(-6.0, 6.0, color=COLOR_SECONDARY, alpha=0.14, label="Dik Yanaşma Toleransı (+/-6.0°)")
    ax_yaw.axhline(0.0, color=COLOR_REF, ls=":", lw=0.9)
    ax_yaw.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax_yaw.set_ylabel("Gövde Açısı Yaw (derece)", fontweight="bold")
    ax_yaw.set_title("İstasyon Duvarına Dikleşme (Yaw -> 0°)", fontsize=10.5)
    ax_yaw.legend(loc="upper right", fontsize=7.8)
    ax_yaw.grid(True)

    fig.subplots_adjust(top=0.90, bottom=0.09, left=0.07, right=0.97)
    out_path = FIG_DIR / "python_fig6_ir_homing_2d_scurve_map.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig7_power_budget_and_current(traces: dict[str, dict[str, dict[str, np.ndarray]]]) -> Path:
    """Fig 7: Motor Akımı, TB6612FNG / 3A Cam Sigorta Emniyeti ve 3S 2000 mAh Pil Ömrü."""
    motor = DCMotorModel()
    v_batt = CONFIG.motor.v_battery
    i_logic = 0.12  # ESP32 + MPU-6050 + TSOP2238 + enkoderler (~0.12 A)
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
            # PWM buck beslemesinde batarya barasından çekilen ortalama akım + lojik akımı
            p_mot = abs(v_l * i_l) + abs(v_r * i_r)
            i_bus = i_logic + p_mot / v_batt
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
        ("push", "Statik Denge\n(+/-1.5 N Dürtme)"),
        ("driving", "İleri/Geri Sürüş\n(0.8-1.2 m)"),
        ("turns", "Diferansiyel\nPI Dönüş"),
        ("homing", "Otonom 38 kHz\nIR Yanaşma"),
    ]
    elec = {key: compute_electrical(traces[key]["eval"]) for key, _ in scenarios}

    fig, axes = plt.subplots(2, 2, figsize=(13, 8.8))
    fig.suptitle(
        "Güç Elektroniği Doğrulaması: Motor Akımı, TB6612FNG / 3A Sigorta Emniyeti ve 3S 2000 mAh Pil Ömrü",
        fontsize=12.8,
        fontweight="bold",
        y=0.98,
    )

    # Panel (0,0): Sürüş Senaryosunda Kanal Akımı ve Batarya Bara Akımı
    ax = axes[0, 0]
    d_el = elec["driving"]
    ax.plot(d_el["time"], d_el["i_bus"], color=COLOR_PRIMARY, lw=1.4, label=f"Toplam Batarya Akımı (Ort: {d_el['i_avg']:.2f} A)")
    ax.plot(d_el["time"], d_el["i_chan"], color=COLOR_ACTUATOR, lw=1.1, ls="--", label=f"Tek Kanal Motor Akımı (Tepe: {d_el['i_chan_max']:.2f} A)")
    ax.axhline(3.0, color=COLOR_ACCENT, ls=":", lw=1.4, label="3.0 A Cam Sigorta Eşiği")
    ax.axhline(1.2, color=COLOR_PURPLE, ls="-.", lw=1.1, label="TB6612FNG Sürekli Kanal Sınırı (1.2 A)")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("Akım (A)", fontweight="bold")
    ax.set_title("Modül B (0.8-1.2 m Sürüş): Anlık Akım Profili ve Güvenlik Sınırları", fontsize=10)
    ax.legend(loc="upper right", fontsize=8.0)
    ax.grid(True)

    # Panel (0,1): Statik + Dürtme ve IR Yanaşmada Toplam Güç Tüketimi (W)
    ax = axes[0, 1]
    p_el = elec["push"]
    h_el = elec["homing"]
    ax.plot(p_el["time"], p_el["p_total"], color=COLOR_PRIMARY, lw=1.3, label=f"Statik + +/-1.5 N Dürtme (Ort: {np.mean(p_el['p_total']):.2f} W)")
    ax.plot(h_el["time"], h_el["p_total"], color=COLOR_SECONDARY, lw=1.3, ls="--", label=f"Otonom IR Yanaşma (Ort: {np.mean(h_el['p_total']):.2f} W)")
    ax.axhline(36.0, color=COLOR_ACCENT, ls=":", lw=1.3, label="3A Sigorta Güç Sınırı (36 W @ 12V)")
    ax.set_xlabel("Zaman (saniye)", fontweight="bold")
    ax.set_ylabel("Anlık Toplam Güç (W)", fontweight="bold")
    ax.set_title("12V Batarya Barası Toplam Güç Tüketimi (Lojik + 2x JGB37)", fontsize=10)
    ax.legend(loc="upper right", fontsize=8.0)
    ax.grid(True)

    # Panel (1,0): Tüm Senaryolarda Ortalama vs. Tepe Akım Kıyaslaması
    ax = axes[1, 0]
    x_pos = np.arange(len(scenarios))
    w_bar = 0.28
    avg_vals = [float(elec[k]["i_avg"]) for k, _ in scenarios]
    peak_vals = [float(elec[k]["i_peak"]) for k, _ in scenarios]
    chan_vals = [float(elec[k]["i_chan_max"]) for k, _ in scenarios]
    ax.bar(x_pos - w_bar, avg_vals, width=w_bar, color=COLOR_PRIMARY, label="Ortalama Batarya Akımı (A)")
    ax.bar(x_pos, peak_vals, width=w_bar, color=COLOR_ACTUATOR, label="Tepe Batarya Akımı (A)")
    ax.bar(x_pos + w_bar, chan_vals, width=w_bar, color=COLOR_PURPLE, label="Tek Kanal Tepe Akımı (A)")
    ax.axhline(3.0, color=COLOR_ACCENT, ls="--", lw=1.3, label="3.0 A Cam Sigorta Sınırı")
    ax.axhline(1.2, color="#7F8C8D", ls=":", lw=1.2, label="TB6612 Sürekli Sınır (1.2 A)")
    ax.set_xticks(x_pos)
    ax.set_xticklabels([lbl for _, lbl in scenarios], fontsize=8.5)
    ax.set_ylabel("Akım (A)", fontweight="bold")
    ax.set_ylim(0.0, 3.45)
    ax.set_title("Tüm Görev Modlarında Akım Emniyet Payı", fontsize=10)
    ax.legend(loc="upper right", fontsize=7.6, ncol=2)
    ax.grid(True, axis="y")

    # Panel (1,1): 3S 18650 (2000 mAh) Tahmini Çalışma Süresi
    ax = axes[1, 1]
    runtimes = [float(elec[k]["runtime_h"]) for k, _ in scenarios]
    bars = ax.barh(x_pos, runtimes, color=COLOR_SECONDARY, alpha=0.85, height=0.52)
    ax.set_yticks(x_pos)
    ax.set_yticklabels([lbl for _, lbl in scenarios], fontsize=8.8)
    ax.invert_yaxis()
    ax.set_xlim(0.0, max(runtimes) * 1.55)
    ax.set_xlabel("Tahmini Kesintisiz Çalışma Süresi (saat, 2000 mAh)", fontweight="bold")
    ax.set_title("3S 18650 (2000 mAh) Batarya Ömrü Kestirimi", fontsize=10)
    for bar, rt, i_a in zip(bars, runtimes, avg_vals):
        ax.text(
            bar.get_width() + 0.15,
            bar.get_y() + bar.get_height() / 2.0,
            f"{rt:.1f} saat (I_ort = {i_a:.2f} A)",
            va="center",
            fontsize=8.5,
            fontweight="bold",
            color="#1B4F1B",
        )
    ax.grid(True, axis="x")

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig7_power_budget_and_current_safety.png"
    safe_savefig(fig, out_path)
    return out_path


def plot_fig8_robustness_domain_randomization(traces: dict[str, dict[str, dict[str, np.ndarray]]]) -> Path:
    """Fig 8: Donanım Sapmaları Altında Gürbüzlük (Düşük Pil, +10% Kütle, +1° IMU Ofset)."""
    cases = [
        ("push", "Nominal (12.0 V, 1.00x Kütle, 0.0°)", COLOR_PRIMARY, "-"),
        ("rob_low_batt", "Düşük Batarya (10.5 V)", COLOR_ACTUATOR, "--"),
        ("rob_heavy_mass", "Ağır Gövde (+10% Kütle)", COLOR_SECONDARY, "-."),
        ("rob_imu_offset", "MPU-6050 Montaj Ofseti (+1.0°)", COLOR_PURPLE, ":"),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(13, 8.8))
    fig.suptitle(
        "Gürbüzlük (Robustness) Analizi: Donanım Sapmaları Altında +/-1.5 N Dürtme Toparlanması",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    peak_pitches = []
    tail_rms_vels = []
    dropped_counts = []
    short_labels = ["Nominal\n(12.0 V)", "Düşük Pil\n(10.5 V)", "Ağır Gövde\n(+10% Kütle)", "IMU Ofset\n(+1.0°)"]

    for key, label, col, ls in cases:
        ev = traces[key]["eval"]
        mask = ev["time"] <= 22.0
        t = ev["time"][mask]
        pitch = ev["pitch"][mask]
        vel = ev["velocity"][mask]
        volts = ev["left_volts"][mask]

        axes[0, 0].plot(t, pitch, color=col, lw=1.4, ls=ls, label=label)
        axes[0, 1].plot(t, vel, color=col, lw=1.4, ls=ls, label=label)
        axes[1, 0].plot(t, volts, color=col, lw=1.3, ls=ls, label=label)

        peak_pitches.append(float(np.max(np.abs(pitch))))
        tail_mask = t >= 19.5
        tail_rms_vels.append(float(np.sqrt(np.mean(vel[tail_mask] ** 2))))
        dropped_counts.append(int(np.max(ev["box_dropped"][mask])))

    for ax in (axes[0, 0], axes[0, 1], axes[1, 0]):
        ax.axvline(5.0, color=COLOR_ACCENT, ls=":", lw=1.0, alpha=0.7)
        ax.axvline(17.0, color=COLOR_ACCENT, ls=":", lw=1.0, alpha=0.7)
        ax.grid(True)

    axes[0, 0].set_ylabel("Eğim Açısı (derece)", fontweight="bold")
    axes[0, 0].set_xlabel("Zaman (saniye)", fontweight="bold")
    axes[0, 0].set_title("Gövde Eğim Açısı Kararlılığı (+/-1.5 N Dürtme @ 5 s, 17 s)", fontsize=10)
    axes[0, 0].legend(loc="upper right", fontsize=8.0)

    axes[0, 1].set_ylabel("Çizgisel Hız (m/s)", fontweight="bold")
    axes[0, 1].set_xlabel("Zaman (saniye)", fontweight="bold")
    axes[0, 1].set_title("Dürtme Sonrası Hız Sönümleme Yanıtı", fontsize=10)
    axes[0, 1].legend(loc="upper right", fontsize=8.0)

    axes[1, 0].set_ylabel("Sol Motor Gerilimi (V)", fontweight="bold")
    axes[1, 0].set_xlabel("Zaman (saniye)", fontweight="bold")
    axes[1, 0].set_title("Batarya Gerilimi Ölçeklemeli Kontrolcü Çıkışı (V)", fontsize=10)
    axes[1, 0].legend(loc="upper right", fontsize=8.0)

    # Panel (1,1): Tepe Eğim ve Son Hız Özet Karşılaştırması
    ax = axes[1, 1]
    x_pos = np.arange(len(cases))
    bars = ax.bar(x_pos, peak_pitches, width=0.50, color=[COLOR_PRIMARY, COLOR_ACTUATOR, COLOR_SECONDARY, COLOR_PURPLE], alpha=0.88)
    ax.set_xticks(x_pos)
    ax.set_xticklabels(short_labels, fontsize=8.8)
    ax.set_ylabel("Tepe Eğim Sapması (derece)", fontweight="bold")
    ax.set_ylim(0.0, max(peak_pitches) * 1.38)
    ax.set_title(f"Tepe Sapma ve İlaç Kutusu Emniyeti (Toplam Düşme: {sum(dropped_counts)})", fontsize=10)
    for bar, pp, trms in zip(bars, peak_pitches, tail_rms_vels):
        ax.text(
            bar.get_x() + bar.get_width() / 2.0,
            bar.get_height() + 0.05,
            f"{pp:.2f}°\n(RMS: {trms:.3f} m/s)",
            ha="center",
            va="bottom",
            fontsize=8.2,
            fontweight="bold",
        )
    ax.grid(True, axis="y")

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = FIG_DIR / "python_fig8_robustness_domain_randomization.png"
    safe_savefig(fig, out_path)
    return out_path


def main() -> None:
    print("=" * 72)
    print("Webots Dijital İkiz Doğrulama ve Akademik Grafik Üreticisi Başlatılıyor...")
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
        print(f"[OK] Grafik kaydedildi: {p.relative_to(PROJECT_ROOT)}")
    print("=" * 72)


if __name__ == "__main__":
    main()

