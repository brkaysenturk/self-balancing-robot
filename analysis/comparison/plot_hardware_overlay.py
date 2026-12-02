#!/usr/bin/env python3
"""
SBR Donanim vs Webots Dijital Ikiz Ust Uste Cizim Araci (Offline-Ready):
  `logs/hardware/*.csv` altindaki gercek ESP32 seri port telemetrisini,
  `logs/telemetry/*.csv` altindaki en guncel Webots ikizi iziyle karsilastirir.
  Henuz `logs/hardware/*.csv` yoksa hata vermeden bilgilendirici mesajla cikar.
"""
import csv
from pathlib import Path
import sys
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.thesis_style import PALETTE, apply_thesis_style, safe_savefig, style_axes  # noqa: E402


def _load_csv_series(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    with path.open("r", encoding="utf-8", errors="ignore") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return np.array([]), np.array([]), np.array([])
    t = np.array([float(r.get("time_s", r.get("time_sec", idx * 0.01))) for idx, r in enumerate(rows)])
    t = t - t[0]
    p_key = next((k for k in ("pitch_deg", "Pitch_Deg", "pitch_est_deg") if k in rows[0]), None)
    v_key = next((k for k in ("vel_mps", "velocity_mps", "v_mps") if k in rows[0]), None)
    pitch = np.array([float(r[p_key]) for r in rows]) if p_key else np.zeros(len(rows))
    vel = np.array([float(r[v_key]) for r in rows]) if v_key else np.zeros(len(rows))
    return t, pitch, vel


def main() -> int:
    hw_dir = ROOT / "logs" / "hardware"
    hw_csvs = sorted(hw_dir.glob("*.csv")) if hw_dir.is_dir() else []
    if not hw_csvs:
        print(f"[BILGI] Gercek ESP32 donanim logu bulunamadi ({hw_dir}); donanim tamamlandiginda CSV ekleyip tekrar calistirin.")
        return 0

    wb_dir = ROOT / "logs" / "telemetry"
    wb_csvs = sorted(wb_dir.glob("*.csv")) if wb_dir.is_dir() else []
    if not wb_csvs:
        print(f"[UYARI] Webots referans telemetrisi bulunamadi: {wb_dir}")
        return 0

    hw_path = max(hw_csvs, key=lambda p: p.stat().st_size)
    wb_path = max(wb_csvs, key=lambda p: p.stat().st_size)
    t_h, p_h, v_h = _load_csv_series(hw_path)
    t_w, p_w, v_w = _load_csv_series(wb_path)
    if len(t_h) < 5 or len(t_w) < 5:
        print("[UYARI] Donanim veya Webots CSV satiri yetersiz.")
        return 0

    apply_thesis_style()
    fig, axs = plt.subplots(1, 2, figsize=(13.2, 5.0))
    axs[0].plot(t_w, p_w, color=PALETTE["navy"], lw=1.7, label=f"Webots Twin ({wb_path.name})")
    axs[0].plot(t_h, p_h, color=PALETTE["crimson"], lw=1.6, ls="--", label=f"ESP32 Hardware ({hw_path.name})")
    axs[0].set_title("(a) Body Pitch: Hardware vs Webots Digital Twin")
    axs[0].set_xlabel("Time (s)")
    axs[0].set_ylabel("Pitch (deg)")
    axs[0].legend(fontsize=8.2)
    style_axes(axs[0])

    axs[1].plot(t_w, v_w, color=PALETTE["navy"], lw=1.7, label="Webots Velocity")
    axs[1].plot(t_h, v_h, color=PALETTE["crimson"], lw=1.6, ls="--", label="ESP32 Velocity")
    axs[1].set_title("(b) Linear Velocity: Hardware vs Webots Digital Twin")
    axs[1].set_xlabel("Time (s)")
    axs[1].set_ylabel("Velocity (m/s)")
    axs[1].legend(fontsize=8.2)
    style_axes(axs[1])

    fig.suptitle("Self-Balancing Robot — ESP32 Hardware vs Webots Digital Twin Overlay", fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = ROOT / "analysis" / "figures" / "python" / "python_fig14_hardware_vs_webots_overlay.png"
    safe_savefig(fig, out_png)
    print(f"[OK] Saved hardware overlay: {out_png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
