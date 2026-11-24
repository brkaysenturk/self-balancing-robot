"""Generate 1:1 scale printable A4 PDF templates for manual Dekota cutting.

Each page corresponds to an exact 150mm x 100mm layer formatted on A4 (210mm x 297mm),
derived directly from `generate_chassis.plates()` so SVG, DXF, and PDF never drift.
Features include:
- Exact 1:1 scale with 50mm calibration check ruler
- Centerlines, drill crosshairs with exact M4 hole marks (dia 4.4mm)
- Cable duct (40x20mm) through-cut outlines
- Component footprint reference outlines
- Outer boundary cut lines with R5 rounded corners
"""

from pathlib import Path
import sys

from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
import matplotlib.pyplot as plt

CAD_DIR = Path(__file__).resolve().parent
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

from generate_chassis import plates  # noqa: E402

OUTPUT_PDF = CAD_DIR / "dekota_kesim_sablonu_1e1_A4.pdf"

FEATURE_LABELS = {
    "M4 rod / dia 4.4": "M4 Rod (4.4 mm)",
    "Cable riser 40 x 20": "Cable Riser (40x20)",
    "Motor L-bracket (measure)": "JGB37 Motor Bracket",
    "TB6612FNG": "TB6612FNG Driver",
    "Charge pad (+) 15 x 6": "Charge Pad (+)",
    "Charge pad (-) 15 x 6": "Charge Pad (-)",
    "Switch 19 x 13": "KCD11 Switch (19x13)",
    "Fuse / dia 12.2": "Fuse (12.2 mm)",
    "Battery (footprint)": "3S 18650 Battery Pack",
    "Mini PDB (footprint)": "Mini PDB Terminal",
    "XL4016 (footprint)": "XL4016 Regulator",
    "Strap slot 16 x 8": "Velcro Strap",
    "MPU-6050 (footprint)": "MPU-6050 (Center X=0, Y=0)",
    "ESP32 shield (measure)": "ESP32 + Terminal Shield",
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
                ax.text(fx, fy - r - 1.5, name, ha="center", va="top", fontsize=6, color="red")
            else:
                rect = Rectangle((fx, fy), w, h, ec="red", fc="#fee2e2", lw=1.2, ls="-")
                ax.add_patch(rect)
                ax.text(
                    fx + w / 2,
                    fy + h / 2,
                    name,
                    ha="center",
                    va="center",
                    fontsize=6.5,
                    fontweight="bold",
                    color="#b91c1c",
                )
        elif layer in ("REFERENCE", "POCKET"):
            if h == 0:
                r = w / 2.0
                circle = Circle((fx, fy), r, ec="#2563eb", fc="#eff6ff", lw=0.8, ls="--")
                ax.add_patch(circle)
                ax.text(fx, fy, name, ha="center", va="center", fontsize=6, color="#1e40af")
            else:
                rect = Rectangle((fx, fy), w, h, ec="#2563eb", fc="#f8fafc", lw=0.8, ls="--")
                ax.add_patch(rect)
                ax.text(
                    fx + w / 2,
                    fy + h / 2,
                    name,
                    ha="center",
                    va="center",
                    fontsize=6,
                    color="#1e40af",
                    wrap=True,
                )

    ax.text(
        105,
        30,
        "RED SOLID LINES: CUTOUTS & DRILL HOLES | BLUE DASHED: COMPONENT FOOTPRINT REFERENCE",
        ha="center",
        va="center",
        fontsize=7.5,
        fontweight="bold",
        color="#dc2626",
    )
    ax.text(
        105,
        24,
        "Tape this 1:1 template onto the Dekota sheet and punch drill centers prior to cutting.",
        ha="center",
        va="center",
        fontsize=7,
        color="#4b5563",
    )


def get_layer_features():
    """Derive PDF layer features directly from SSOT `generate_chassis.plates()`."""
    metadata = [
        ("DECK 1: BASE / MOTORS & DRIVER", "Motor L-brackets, TB6612FNG driver, and charge pads"),
        ("DECK 2: POWER & DISTRIBUTION", "3S battery pack, XL4016 regulator, Mini PDB, KCD11 switch, and fuse"),
        ("DECK 3: CONTROL & SENSING", "ESP32 screw-terminal shield, centered MPU-6050 IMU, and 2x TSOP2238"),
        ("DECK 4: TOP PAYLOAD DECK", "Standard 80x26 mm medicine cassette pocket and status/charge LED"),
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

    print(f"1:1 A4 printable PDF template generated: {OUTPUT_PDF}")


if __name__ == "__main__":
    main()
