"""
================================================================================
MODUL: 1:1 OLCEKLI YAZDIRILABILIR A4 DEKOTA KESIM SABLONU URETECİ (PDF)
================================================================================
5 mm Dekota el kesimi icin 1:1 olcekli yazdirilabilir A4 PDF sablonlari uretir.
Her sayfa dogrudan `generate_chassis.plates()` ciktisindan turetilen
150 mm x 100 mm katmana karsilik gelir; boylece SVG, DXF ve PDF her zaman
birebir eszamanli kalir.
================================================================================
"""

import importlib.util
from pathlib import Path

from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
import matplotlib.pyplot as plt

CAD_DIR = Path(__file__).resolve().parent


def _load_chassis_plates():
    spec = importlib.util.spec_from_file_location("generate_chassis", CAD_DIR / "generate_chassis.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.plates


plates = _load_chassis_plates()

OUTPUT_PDF = CAD_DIR / "dekota_kesim_sablonu_1e1_A4.pdf"
DECK2_ONLY_PDF = CAD_DIR / "dekota_katman2_tek_1e1_A4.pdf"

FEATURE_LABELS = {
    "M4 rod / dia 4.4": "M4 (4.4)",
    "Cable riser 36 x 12": "Cable Riser (36x12)",
    "Motor L-bracket (under-deck)": "JGB37\nL-Bracket\n(Under)",
    "TB6612FNG Perfboard (85 x 48)": "TB6612FNG Perfboard (85 x 48 mm)\nSocket + 470uF + 10k + 3x Terminals + 3.3V/GND Bus",
    "TCRT5000 (front 2.5 cm)": "TCRT5000\n(2.5 cm)",
    "Charge pad (+) 15 x 6": "Pad (+)",
    "Charge pad (-) 15 x 6": "Pad (-)",
    "Switch 19 x 13": "Switch\n(19x13)",
    "Fuse / dia 12.2": "Fuse (12.2 mm)",
    "Battery 3S 18650 (footprint)": "3S 18650 Battery\n(70 x 75 mm)",
    "WAGO 3.3V lower (19 x 30)": "WAGO 3.3V\nTB6612\n2xEnc+TCRT",
    "WAGO GND lower (19 x 30)": "WAGO GND\nTB6612\n2xEnc+TCRT",
    "WAGO +12V (19 x 30)": "WAGO +12V\nBat ->\nTB66 + XL",
    "WAGO GND main (19 x 30)": "WAGO GND\nMain Power\nBat/XL/D1/D3",
    "WAGO 3.3V upper (30 x 19)": "WAGO 3.3V\nESP -> MPU,\n2xTSOP, D1",
    "XL4016 (footprint)": "XL4016\n(37x60)\nSpacer",
    "Strap slot 4 x 18": "Strap",
    "MPU-6050 (footprint)": "MPU-6050\n(Center)",
    "ESP32 Perfboard (70 x 35)": "ESP32 DevKit V1 Perfboard (70 x 35 mm)\nSocket + 3.3V/GND Pin Header Bus",
    "TSOP2238 left": "Left TSOP2238",
    "TSOP2238 right": "Right TSOP2238",
    "Cassette INNER BOUNDARY 80 x 26": "Medicine Cassette Bay (80x26)",
    "LED / dia 5": "Status LED (5 mm)",
}


def draw_plate(ax, title, subtitle, features):
    """Draw a single plate deck onto a 210x297 mm A4 sheet at exact 1:1 scale."""
    ax.set_xlim(0, 210)
    ax.set_ylim(0, 297)
    ax.set_aspect("equal")
    ax.axis("off")

    ox = (210 - 150) / 2  # 30 mm
    oy = (297 - 100) / 2  # 98.5 mm

    # 50 mm calibration verification ruler
    ruler_x = 30
    ruler_y = 230
    ax.plot([ruler_x, ruler_x + 50], [ruler_y, ruler_y], color="black", lw=1.5)
    for tick in range(0, 51, 5):
        h = 4 if tick % 10 == 0 else 2
        ax.plot([ruler_x + tick, ruler_x + tick], [ruler_y - h, ruler_y], color="black", lw=1)
        if tick % 10 == 0:
            ax.text(ruler_x + tick, ruler_y + 2, f"{tick}", ha="center", va="bottom", fontsize=7)
    ax.text(
        ruler_x + 25,
        ruler_y - 8,
        "50 mm CALIBRATION RULER (Select 'Actual Size / 100%' when printing)",
        ha="center",
        va="top",
        fontsize=7,
        fontweight="bold",
    )

    # Titles
    ax.text(105, 270, "YTU CDTP - SELF-BALANCING MEDICINE CARRIER ROBOT", ha="center", va="center", fontsize=12, fontweight="bold")
    ax.text(105, 263, f"{title} (150 mm x 100 mm Dekota Template)", ha="center", va="center", fontsize=10, fontweight="bold", color="#1a56db")
    ax.text(105, 256, subtitle, ha="center", va="center", fontsize=8, color="#4b5563")

    # Outer R5 rounded-corner cut boundary
    plate_box = FancyBboxPatch(
        (ox, oy),
        150,
        100,
        boxstyle="round,pad=0,rounding_size=5",
        ec="black",
        fc="none",
        lw=1.5,
        ls="-",
    )
    ax.add_patch(plate_box)

    # Centerlines
    ax.plot([ox, ox + 150], [oy + 50, oy + 50], color="#9ca3af", lw=0.5, ls="--")
    ax.plot([ox + 75, ox + 75], [oy, oy + 100], color="#9ca3af", lw=0.5, ls="--")
    ax.text(ox + 75, oy - 4, "REAR (Y-)", ha="center", va="top", fontsize=8, color="#6b7280")
    ax.text(ox + 75, oy + 104, "FORWARD (Y+)", ha="center", va="bottom", fontsize=8, fontweight="bold")

    for f in features:
        name = f["name"]
        layer = f["layer"]
        fx = ox + f["x"]
        fy = oy + f["y"]
        w = f["width"]
        h = f.get("height", 0)

        if layer == "CUT_HOLES":
            if h == 0:
                r = w / 2.0
                circle = Circle((fx, fy), r, ec="red", fc="none", lw=1.2)
                ax.add_patch(circle)
                ch = r + 2.5
                ax.plot([fx - ch, fx + ch], [fy, fy], color="red", lw=0.6)
                ax.plot([fx, fx], [fy - ch, fy + ch], color="red", lw=0.6)
                if f["source_name"] == "M4 rod / dia 4.4":
                    label_y = fy - r - 1.2 if f["y"] > 50 else fy + r + 1.2
                    va = "top" if f["y"] > 50 else "bottom"
                    ax.text(fx, label_y, name, ha="center", va=va, fontsize=5.5, color="red")
                else:
                    ax.text(fx, fy - r - 1.5, name, ha="center", va="top", fontsize=6, color="red")
            else:
                rect = Rectangle((fx, fy), w, h, ec="red", fc="#fee2e2", lw=1.2, ls="-")
                ax.add_patch(rect)
                is_strap = f["source_name"].startswith("Strap slot")
                ax.text(
                    fx + w / 2,
                    fy + h / 2,
                    name,
                    ha="center",
                    va="center",
                    fontsize=5.5 if is_strap else 6.2,
                    fontweight="bold",
                    color="#b91c1c",
                    rotation=90 if is_strap else 0,
                )
        elif layer in ("REFERENCE", "POCKET"):
            if h == 0:
                r = w / 2.0
                circle = Circle((fx, fy), r, ec="#2563eb", fc="#eff6ff", lw=0.8, ls="--")
                ax.add_patch(circle)
                if f["source_name"].startswith("TSOP2238"):
                    ax.text(fx, fy - 4.0, name, ha="center", va="top", fontsize=6, color="#1e40af")
                else:
                    ax.text(fx, fy, name, ha="center", va="center", fontsize=6, color="#1e40af")
            else:
                rect = Rectangle((fx, fy), w, h, ec="#2563eb", fc="#f8fafc", lw=0.8, ls="--")
                ax.add_patch(rect)
                is_wago = f["source_name"].startswith("WAGO")
                ax.text(
                    fx + w / 2,
                    fy + h / 2,
                    name,
                    ha="center",
                    va="center",
                    fontsize=4.8 if is_wago else (5.4 if w <= 18 or h <= 8 else 6),
                    color="#1e40af",
                )

    ax.text(
        105,
        30,
        "RED SOLID LINES: CUTOUTS & DRILL HOLES (8 mm M4 inset) | BLUE DASHED: FOOTPRINT REFERENCE",
        ha="center",
        va="center",
        fontsize=7.3,
        fontweight="bold",
        color="#dc2626",
    )
    ax.text(
        105,
        24,
        "5 mm Dekota (PVC foam): hand-cut or CNC router ONLY (DO NOT laser-cut PVC). Thin rear face for KCD11 switch clips.",
        ha="center",
        va="center",
        fontsize=6.8,
        color="#4b5563",
    )


def get_layer_features():
    """Derive PDF layer features directly from SSOT `generate_chassis.plates()`."""
    metadata = [
        ("DECK 1: BASE / MOTORS & DRIVER", "Under-deck JGB37 brackets, TB6612 perfboard (85x48 mm) + 3.3V/GND bus, TCRT5000 (2.5 cm), and charge pads"),
        ("DECK 2: POWER & DISTRIBUTION", "3S 18650 (70x75 mm), XL4016 (37x60 mm), 2x WAGO (+12V/GND), KCD11 switch, fuse, and 4x18 mm slots"),
        ("DECK 3: CONTROL & SENSING", "ESP32 perfboard (70x35 mm) + 3.3V/GND bus, centered MPU-6050 (screwed), 2x TSOP2238, and 36x12 mm riser"),
        ("DECK 4: TOP PAYLOAD DECK", "Solid deck (no riser), 80x26 mm medicine cassette pocket, and status/charge LED"),
    ]
    pages = []
    for (_, _, _, raw_features), (title, subtitle) in zip(plates(), metadata, strict=True):
        page_features = []
        for feat in raw_features:
            if feat.layer == "CUT_OUTLINE":
                continue
            is_circle = feat.height == 0
            page_features.append(
                {
                    "name": FEATURE_LABELS.get(feat.name, feat.name),
                    "source_name": feat.name,
                    "layer": feat.layer,
                    "x": feat.x,
                    "y": feat.y,
                    "width": feat.width,
                    "height": feat.height,
                    "radius": (feat.width / 2.0) if is_circle else feat.radius,
                }
            )
        pages.append((title, subtitle, page_features))
    return pages


def main():
    pages = get_layer_features()
    with PdfPages(OUTPUT_PDF) as pdf:
        for title, subtitle, features in pages:
            fig = plt.figure(figsize=(8.27, 11.69), dpi=300)
            ax = fig.add_axes([0, 0, 1, 1])
            draw_plate(ax, title, subtitle, features)
            pdf.savefig(fig, dpi=300)
            plt.close(fig)

    title, subtitle, features = pages[1]
    with PdfPages(DECK2_ONLY_PDF) as pdf:
        fig = plt.figure(figsize=(8.27, 11.69), dpi=300)
        ax = fig.add_axes([0, 0, 1, 1])
        draw_plate(ax, title, subtitle, features)
        pdf.savefig(fig, dpi=300)
        plt.close(fig)

    print(f"1:1 A4 printable PDF template generated: {OUTPUT_PDF}")
    print(f"1:1 A4 Deck 2 only PDF template generated: {DECK2_ONLY_PDF}")


if __name__ == "__main__":
    main()
