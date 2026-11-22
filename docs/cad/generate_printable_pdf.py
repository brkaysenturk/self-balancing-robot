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
    "M4 tij / cap 4.4": "M4 Tij (4.4mm)",
    "Kablo bacasi 40 x 20": "Kablo Bacasi (40x20)",
    "Motor L-braket (olculecek)": "JGB37 Motor Braketi",
    "TB6612FNG": "TB6612FNG Surucu",
    "Sarj pedi (+) 15 x 6": "Sarj Pedi (+)",
    "Sarj pedi (-) 15 x 6": "Sarj Pedi (-)",
    "Switch 19 x 13": "KCD11 Switch (19x13)",
    "Sigorta / cap 12.2": "Sigorta (12.2mm)",
    "Batarya (yerlesim)": "3S 18650 Batarya Paketi",
    "Mini PDB (yerlesim)": "Mini PDB Klemens",
    "XL4016 (yerlesim)": "XL4016 Regulator",
    "Kayis 16 x 8": "Cirt Kayis",
    "MPU-6050 (yerlesim)": "MPU-6050 (Merkez X=0, Y=0)",
    "ESP32 shield (olculecek)": "ESP32 + Klemens Shield",
    "TSOP2238 sol": "Sol TSOP2238",
    "TSOP2238 sag": "Sag TSOP2238",
    "Kaset IC SINIRI 80 x 26": "Aspirin/Parol Ilac Yuvasi (80x26)",
    "LED / cap 5": "Durum LED (5mm)",
}


def draw_plate(ax, title, subtitle, features):
    """Bir plaka katmanini 210x297 mm A4 sayfasina 1:1 olcekte cizer."""
    ax.set_xlim(0, 210)
    ax.set_ylim(0, 297)
    ax.set_aspect("equal")
    ax.axis("off")

    ox = (210 - 150) / 2  # 30 mm
    oy = (297 - 100) / 2  # 98.5 mm

    # 50 mm kalibrasyon cetveli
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
        "50 mm DOGRULAMA CETVELI (Yazdirirken 'Gercek Boyut / %100' secin)",
        ha="center",
        va="top",
        fontsize=7,
        fontweight="bold",
    )

    # Basliklar
    ax.text(105, 270, "YTU CDTP — IKI TEKERLEKLI ILAC TASIMA ROBOTU", ha="center", va="center", fontsize=12, fontweight="bold")
    ax.text(105, 263, f"{title} (150 mm x 100 mm Dekota Sablonu)", ha="center", va="center", fontsize=10, fontweight="bold", color="#1a56db")
    ax.text(105, 256, subtitle, ha="center", va="center", fontsize=8, color="#4b5563")

    # R5 kose yuvarlatmali dis kesim siniri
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

    # Eksen cizgileri
    ax.plot([ox, ox + 150], [oy + 50, oy + 50], color="#9ca3af", lw=0.5, ls="--")
    ax.plot([ox + 75, ox + 75], [oy, oy + 100], color="#9ca3af", lw=0.5, ls="--")
    ax.text(ox + 75, oy - 4, "ARKA / REAR (Y-)", ha="center", va="top", fontsize=8, color="#6b7280")
    ax.text(ox + 75, oy + 104, "ON / FORWARD (Y+)", ha="center", va="bottom", fontsize=8, fontweight="bold")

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
        "KIRMIZI CIZGILER: KESIM VE DELIK | MAVI KESIKLI: BILESEN YERLESIM REFERANSI",
        ha="center",
        va="center",
        fontsize=7.5,
        fontweight="bold",
        color="#dc2626",
    )
    ax.text(
        105,
        24,
        "Dekotayi bu sablonun uzerine koyup kagit bantla sabitleyin; delikleri igne/biz ile isaretleyin.",
        ha="center",
        va="center",
        fontsize=7,
        color="#4b5563",
    )


def get_layer_features():
    """Tek dogruluk kaynagi `generate_chassis.plates()` uzerinden PDF katmanlarini uretir."""
    metadata = [
        ("KATMAN 1: TABAN / MOTOR VE SURUCU", "Motor braketleri, TB6612FNG surucu ve sarj pedleri"),
        ("KATMAN 2: GUC VE ENERJI DAGITIM", "3S batarya, XL4016 regulator, Mini PDB, KCD11 switch ve sigorta"),
        ("KATMAN 3: KONTROL VE ALGILAMA", "ESP32 klemens shield, MPU-6050 merkez IMU ve 2x TSOP2238"),
        ("KATMAN 4: TAVAN VE ILAC YUVASI", "Standart 80x26 mm ilac kutusu yuvasi ve durum/sarj LED'i"),
    ]
    pages = []
    for (_, _, _, raw_features), (title, subtitle) in zip(plates(), metadata):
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

    print(f"Olceklendirilmis 1:1 A4 PDF sablonu olusturuldu: {OUTPUT_PDF}")


if __name__ == "__main__":
    main()
