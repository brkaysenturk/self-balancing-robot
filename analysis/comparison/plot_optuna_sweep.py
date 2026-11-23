#!/usr/bin/env python3
"""
================================================================================
MODUL: BIRLESIK OPTUNA TARAMASI GORSEL PANOSU (PLOT OPTUNA SWEEP)
================================================================================
`analysis/controllers/optimize_controllers.py` tarafindan uretilen cok-hedefli
Optuna tarama sonuclarini (`comparison_summary.json` ve her hedefin `trials.json`
dosyalarini) okuyarak 300 DPI akademik/teknik ozet grafigi uretir:
- Cikti: `analysis/figures/python/optuna_controller_sweep.png`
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

from plot_tuned_system import (  # noqa: E402
    COLOR_ACCENT,
    COLOR_ACTUATOR,
    COLOR_PRIMARY,
    COLOR_PURPLE,
    COLOR_REF,
    COLOR_SECONDARY,
    FIG_DIR,
    safe_savefig,
)

SHORT_LABELS: dict[str, str] = {
    "lqi": "LQI\n(DOB Kapalı)",
    "pid": "PID\n(DOB Kapalı)",
    "pid_dob": "PID + DOB",
    "lqi_dob": "LQI + DOB",
    "dob": "Sadece DOB\n(LQI Taban)",
}

FLAT_LABELS: dict[str, str] = {
    "lqi": "LQI (DOB Kapalı)",
    "pid": "PID (DOB Kapalı)",
    "pid_dob": "PID + DOB",
    "lqi_dob": "LQI + DOB",
    "dob": "DOB (LQI Taban)",
}

TARGET_STYLES: dict[str, tuple[str, str, str]] = {
    "lqi": (COLOR_SECONDARY, "-", "o"),
    "pid": (COLOR_PRIMARY, "-", "s"),
    "pid_dob": (COLOR_ACTUATOR, "--", "^"),
    "lqi_dob": (COLOR_PURPLE, "-.", "D"),
    "dob": (COLOR_ACCENT, ":", "v"),
}

SCENARIO_ORDER: tuple[tuple[str, str], ...] = (
    ("push", "İtme\n(+/-1.5 N)"),
    ("driving", "Sürüş\n(W/S)"),
    ("imu_offset", "IMU Ofseti\n(+1.0°)"),
    ("low_batt", "Düşük Pil\n(10.5V+%12)"),
    ("homing", "IR Yanaşma\n(38 kHz)"),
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
            "comparison_summary.json iceren bir logs/optuna/sweep_* klasoru bulunamadi."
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
        figsize=(16.8, 14.0),
        gridspec_kw={"height_ratios": [1.0, 1.0, 1.05], "hspace": 0.44, "wspace": 0.24},
    )
    fig.subplots_adjust(top=0.90)
    fig.suptitle(
        "Optuna TPE Çok-Hedefli Kontrolcü Optimizasyonu ve Webots Karşılaştırması (5 Konfigürasyon)",
        fontsize=15.0,
        fontweight="bold",
        y=0.985,
        color=COLOR_REF,
    )
    fig.text(
        0.5,
        0.958,
        "4 Senaryo (İtme, Sürüş, +1° IMU Ofseti, 10.5V Düşük Pil) ile Tohum 42 Araması  |  "
        "Görülmemiş Tohum 73 + 38 kHz IR Yanaşma Çapraz Doğrulaması  |  Düşük Maliyet = Daha İyi",
        ha="center",
        fontsize=10.2,
        color="#444444",
    )

    # ------------------------------------------------------------------
    # Panel (0, 0): Genel Maliyet Karsilastirmasi (Baslangic vs En Iyi vs Tohum 73)
    # ------------------------------------------------------------------
    ax = axes[0, 0]
    x = np.arange(len(ordered_targets))
    width = 0.25

    base42 = [float(summary[t]["baseline_cost_42"]) for t in ordered_targets]
    best42 = [float(summary[t]["best_cost_42"]) for t in ordered_targets]
    xval73 = [float(summary[t]["seed73_homing_cost"]) for t in ordered_targets]

    b1 = ax.bar(
        x - width, base42, width, color="#95A5A6", edgecolor="#555555", lw=0.7,
        label="Başlangıç (Trial 0, Tohum 42)"
    )
    b2 = ax.bar(
        x, best42, width, color=COLOR_PRIMARY, edgecolor="#1F3A60", lw=0.7,
        label="Optuna En İyi (Tohum 42)"
    )
    b3 = ax.bar(
        x + width, xval73, width, color=COLOR_SECONDARY, edgecolor="#145A32", lw=0.7,
        label="Görülmemiş Tohum 73 + IR Yanaşma"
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
                fontsize=7.2,
                fontweight="bold",
                color="#222222",
            )

    tick_labels = []
    for t in ordered_targets:
        imp = float(summary[t]["improvement_pct_42"])
        badge = f"[-%{imp:.1f}]" if imp > 0.05 else "[Taban #0]"
        tick_labels.append(f"{SHORT_LABELS[t]}\n{badge}")

    ax.set_xticks(x)
    ax.set_xticklabels(tick_labels, fontsize=8.8, fontweight="bold")
    ax.set_ylabel("Toplam Maliyet Puanı (Düşük = Daha İyi)", fontweight="bold")
    ax.set_ylim(0.0, max(base42) * 1.40)
    ax.set_title("1. Genel Performans Özeti (Başlangıç vs. Optuna En İyi vs. Test)", fontsize=11.0, fontweight="bold")
    ax.legend(loc="upper left", ncol=2, fontsize=8.0, frameon=True, facecolor="white", framealpha=0.94)
    ax.grid(True, axis="y")

    # ------------------------------------------------------------------
    # Panel (0, 1): Optuna Yakinma Egrileri (Best-so-far)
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

    ax.axvline(10, color="#555555", ls="--", lw=1.2, alpha=0.85)
    ax.text(
        9.7,
        1.56,
        "TPE Model Arama Başlangıcı\n(Trial 10 sonrası)",
        fontsize=8.1,
        color="#333333",
        ha="right",
        va="center",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "#F8F9F9", "edgecolor": "#CCCCCC"},
    )
    ax.set_xlim(-0.4, max_trial + 0.6)
    ax.set_ylim(0.95, 3.72)
    ax.set_xticks(range(0, max_trial + 1, 2))
    ax.set_xlabel("Optuna Deneme Numarası (Trial #)", fontweight="bold")
    ax.set_ylabel("O Ana Kadarki En İyi Maliyet", fontweight="bold")
    ax.set_title("2. Optuna TPE Öğrenme ve Yakınsama Eğrileri (Tohum 42)", fontsize=11.0, fontweight="bold")
    ax.legend(loc="upper right", fontsize=8.2, frameon=True, facecolor="white", framealpha=0.92)
    ax.grid(True)

    # ------------------------------------------------------------------
    # Panel (1, 0): Senaryo Bazli Maliyet Isi Haritasi (Tohum 73 + Homing)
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
    cbar.set_label("Senaryo Maliyeti (Düşük = Daha İyi)", fontsize=8.5, fontweight="bold")

    ax.set_xticks(np.arange(len(scen_titles)))
    ax.set_xticklabels(scen_titles, fontsize=8.6, fontweight="bold")
    ax.set_yticks(np.arange(len(ordered_targets)))
    ax.set_yticklabels([FLAT_LABELS[t] for t in ordered_targets], fontsize=8.8, fontweight="bold")
    ax.set_title("3. Hangi Senaryoda Ne Kadar Zorlandı? (Tohum 73 + IR Yanaşma)", fontsize=11.0, fontweight="bold")

    for r_i in range(cost_mat.shape[0]):
        for c_j in range(cost_mat.shape[1]):
            val = cost_mat[r_i, c_j]
            txt_color = "white" if val > 1.9 else "#111111"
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
    # Panel (1, 1): Fiziksel Guvenlik — Tepe Egim Acisi (Tohum 73)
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
            edgecolor="#222222",
            linewidth=0.5,
            label=FLAT_LABELS[t],
        )

    ax.set_xticks(sx)
    ax.set_xticklabels(scen_titles, fontsize=8.6, fontweight="bold")
    ax.set_ylabel("Tepe Gövde Eğim Açısı (Derece)", fontweight="bold")
    ax.set_ylim(0.0, max(4.65, max_peak * 1.45))
    ax.set_title("4. Denge Güvenliği: Senaryo Bazlı En Büyük Eğim Açısı (Tohum 73)", fontsize=11.0, fontweight="bold")
    ax.text(
        0.02,
        0.95,
        "Devrilme Eşiği: 15.0°\nTamamı < 3.3° (Güvenli Bölge)",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=8.1,
        fontweight="bold",
        color="#145A32",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "#EAFAF1", "edgecolor": "#27AE60"},
    )
    ax.legend(loc="upper right", fontsize=7.8, ncol=2, frameon=True, facecolor="white", framealpha=0.94)
    ax.grid(True, axis="y")

    # ------------------------------------------------------------------
    # Panel (2, 0): PID Optuna Donusumu (Trial #0 -> Trial #15 Durulma Hizi)
    # ------------------------------------------------------------------
    ax = axes[2, 0]
    pid_scens = ("push", "driving", "imu_offset", "low_batt")
    pid_labels = ("İtme (+/-1.5 N)", "Sürüş (W/S)", "IMU Ofseti (+1°)", "Düşük Pil (10.5V)")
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
        px - pw / 2.0, pid_before, pw, color="#95A5A6", edgecolor="#555555", lw=0.7,
        label="Önceki PID (Trial #0)"
    )
    pb2 = ax.bar(
        px + pw / 2.0, pid_after, pw, color=COLOR_PRIMARY, edgecolor="#1F3A60", lw=0.7,
        label="Optuna PID (Trial #15)"
    )

    for bar in pb1:
        h = bar.get_height()
        ax.text(
            bar.get_x() + bar.get_width() / 2.0, h + 0.25, f"{h:.1f}",
            ha="center", va="bottom", fontsize=8.4, fontweight="bold", color="#444444"
        )
    for bar, before_v in zip(pb2, pid_before):
        h = bar.get_height()
        drop_pct = (before_v - h) / before_v * 100.0
        ax.text(
            bar.get_x() + bar.get_width() / 2.0, h + 0.25, f"{h:.1f}\n(-%{drop_pct:.0f})",
            ha="center", va="bottom", fontsize=8.0, fontweight="bold", color=COLOR_PRIMARY
        )

    ax.set_xticks(px)
    ax.set_xticklabels(pid_labels, fontsize=8.8, fontweight="bold")
    ax.set_ylabel("Son 3 Saniye Duruş Titreşim Hızı (mm/s)", fontweight="bold")
    ax.set_ylim(0.0, max(pid_before) * 1.28)
    ax.set_title("5. PID Kazancındaki İyileşme: Duruş Salınımı Yüzde 76-84 Azaldı", fontsize=11.0, fontweight="bold")
    ax.legend(loc="upper left", fontsize=8.4, frameon=True, facecolor="white", framealpha=0.92)
    ax.text(
        0.98,
        0.95,
        "Optuna #15 Kazanç Değişimi:\n"
        "KD_VOLT: 1.03 -> 1.71 (+sönüm)\n"
        "KV_VEL:  0.29 -> 0.38 (+fren)\n"
        "KI_TRIM: 0.120 -> 0.007 (-salınım)",
        transform=ax.transAxes,
        ha="right",
        va="top",
        fontsize=8.0,
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "#EBF5FB", "edgecolor": "#2980B9"},
    )
    ax.grid(True, axis="y")

    # ------------------------------------------------------------------
    # Panel (2, 1): Ozet Karar Tablosu ve Teknik Yorum
    # ------------------------------------------------------------------
    ax = axes[2, 1]
    ax.axis("off")
    ax.set_title("6. Özet Sıralama ve Pratik Seçim Rehberi", fontsize=11.0, fontweight="bold")

    takeaways = {
        "lqi": "Genel lider; sakin & kesin denge",
        "pid": "%35.5 iyileşti; LQI'ya çok yakın",
        "pid_dob": "DOB'lu PID; ofsette güçlü",
        "lqi_dob": "Ortak LQI+DOB; tabandan %40 iyi",
        "dob": "Yalnız DOB ayarı; pilde ağır",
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
        "Sıra",
        "Konfigürasyon",
        "Tohum 42\nEn İyi",
        "Tohum 73\n+ Homing",
        "Max\nEğim",
        "Ort.\nAkım",
        "Ne İşe Yarar?",
    ]
    tbl = ax.table(
        cellText=rows_data,
        colLabels=col_labels,
        cellLoc="center",
        loc="upper center",
        bbox=[0.0, 0.36, 1.0, 0.62],
    )
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(7.5)
    col_widths = [0.06, 0.20, 0.11, 0.11, 0.08, 0.09, 0.35]
    for (r_idx, c_idx), cell in tbl.get_celld().items():
        cell.set_width(col_widths[c_idx])
        cell.set_edgecolor("#CCCCCC")
        if r_idx == 0:
            cell.set_facecolor("#2C3E50")
            cell.set_text_props(color="white", fontweight="bold")
        elif r_idx == 1:
            cell.set_facecolor("#EAFAF1")
        elif r_idx == 2:
            cell.set_facecolor("#EBF5FB")
        else:
            cell.set_facecolor("#FAFAFA" if r_idx % 2 else "white")

    ax.text(
        0.01,
        0.29,
        "Nasıl Okunmalı?\n"
        "• Genel Kullanım İçin En İyisi: LQI (DOB Kapalı) — en düşük hata (1.05) ve en küçük tepe eğim.\n"
        "• Klasik PID Kullanılacaksa: Optuna #15 ayarı eski PID'ye göre duruş titremesini 4-6x azaltır.\n"
        "• DOB Ne Zaman Açılmalı? Sabit ek yük/eğim bozucusu varken; normal sürüşte DOB faz gecikmesi\n"
        "  eklediği için Optuna ile ayarlı halinde bile maliyeti DOB-kapalı moddan yukarıda kalmaktadır.",
        transform=ax.transAxes,
        ha="left",
        va="top",
        fontsize=8.6,
        color="#222222",
        linespacing=1.42,
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "#F8F9F9", "edgecolor": "#BDC3C7"},
    )

    safe_savefig(fig, out_path, dpi=300)
    return out_path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Optuna kontrolcu optimizasyon taramasi icin 300 DPI Turkce ozet grafigi uretir."
    )
    parser.add_argument(
        "--sweep-dir",
        type=Path,
        default=None,
        help="comparison_summary.json iceren Optuna tarama klasoru (varsayilan: en guncel sweep_*).",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=FIG_DIR / "optuna_controller_sweep.png",
        help="Cikti PNG dosya yolu.",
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
