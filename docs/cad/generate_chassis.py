"""
================================================================================
MODUL: DEKOTA SASI MILIMETRIK SVG VE DXF CIZIM URETECİ
================================================================================
Yalnizca Python standart kutuphanesi ile birebir olcekli SVG/DXF katman
cizimleri uretir. `CUT_*` ogeleri tam kesimdir; `REFERENCE` ve `POCKET`
tam kesim degildir. Kart izdusumleri montaj deligi degil yerlesim zarfidir.
================================================================================
"""

import argparse
from dataclasses import dataclass
from html import escape
from pathlib import Path


ROOT = Path(__file__).resolve().parent
SHEET_HEIGHT = 285


@dataclass(frozen=True)
class Feature:
    name: str
    layer: str
    x: float
    y: float
    width: float
    height: float = 0
    radius: float = 0


def plates():
    """Coordinates in mm (true top view): origin at rear-left (0, 0), front is +y=100."""
    common = [Feature("Plate 150 x 100 / R5", "CUT_OUTLINE", 0, 0, 150, 100, 5)]
    common += [
        Feature("M4 rod / dia 4.4", "CUT_HOLES", x, y, 4.4)
        for x in (8, 142)
        for y in (8, 92)
    ]
    riser = [Feature("Cable riser 36 x 12", "CUT_HOLES", 57, 5, 36, 12)]
    return [
        (
            "DECK 1 - BASE",
            10,
            28,
            common
            + riser
            + [
                Feature("Motor L-bracket (under-deck)", "REFERENCE", 14, 28, 18, 44),
                Feature("Motor L-bracket (under-deck)", "REFERENCE", 118, 28, 18, 44),
                Feature("TB6612FNG Perfboard (85 x 48)", "REFERENCE", 32.5, 19, 85, 48),
                Feature("TCRT5000 (front 2.5 cm)", "REFERENCE", 68, 68, 14, 32),
                Feature("Charge pad (+) 15 x 6", "REFERENCE", 42.5, 94, 15, 6),
                Feature("Charge pad (-) 15 x 6", "REFERENCE", 92.5, 94, 15, 6),
            ],
        ),
        (
            "DECK 2 - POWER",
            185,
            28,
            common
            + riser
            + [
                Feature("Switch 19 x 13", "CUT_HOLES", 16, 6, 19, 13),
                Feature("Fuse / dia 12.2", "CUT_HOLES", 124, 13, 12.2),
                Feature("Battery 3S 18650 (footprint)", "REFERENCE", 34, 21, 70, 75),
                *[
                    Feature("Strap slot 4 x 18", "CUT_HOLES", x, y, 4, 18)
                    for x in (28, 106)
                    for y in (32, 64)
                ],
                Feature("WAGO +12V (19 x 30)", "REFERENCE", 4, 22, 19, 30),
                Feature("WAGO GND main (19 x 30)", "REFERENCE", 4, 55, 19, 30),
                Feature("XL4016 (footprint)", "REFERENCE", 111, 22, 37, 60),
            ],
        ),
        (
            "DECK 3 - CONTROL",
            10,
            152,
            common
            + riser
            + [
                Feature("MPU-6050 (footprint)", "REFERENCE", 65, 42.5, 20, 15),
                Feature("ESP32 Perfboard (70 x 35)", "REFERENCE", 40, 60, 70, 35),
                Feature("TSOP2238 left", "REFERENCE", 32.5, 100, 3),
                Feature("TSOP2238 right", "REFERENCE", 117.5, 100, 3),
            ],
        ),
        (
            "DECK 4 - PAYLOAD",
            185,
            152,
            common
            + [
                Feature("Cassette INNER BOUNDARY 80 x 26", "POCKET", 35, 37, 80, 26),
                Feature("LED / dia 5", "CUT_HOLES", 75, 92, 5),
            ],
        ),
    ]


def svg_text():
    out = [
        '<svg xmlns="http://www.w3.org/2000/svg" '
        'style="background: #FFFFFF; background-color: #FFFFFF; color-scheme: light;" '
        'width="350mm" height="285mm" viewBox="0 0 350 285" '
        'font-family="Arial, Helvetica, sans-serif" font-size="2.5" fill="#0F172A">',
        '<rect width="350" height="285" fill="#FFFFFF"/>',
        '<path d="' + ' '.join(f'M {x} 0 V 285' for x in range(0, 351, 5))
        + ' ' + ' '.join(f'M 0 {y} H 350' for y in range(0, 286, 5))
        + '" fill="none" stroke="#E2E8F0" stroke-width="0.15"/>',
        '<rect x="5" y="3" width="340" height="15" rx="2" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="0.35"/>',
        '<text x="10" y="9" fill="#1B4F72" font-size="3.9" font-weight="bold">'
        'YTU CDTP - SELF-BALANCING MEDICINE CARRIER ROBOT</text>',
        '<text x="10" y="14" fill="#475569" font-size="2.35">'
        '5 mm Dekota (150 x 100 mm) | 8 mm M4 inset | 36 x 12 mm riser (Decks 1-3) | Bare ESP32 DevKit V1 (no shield)</text>',
        '<text x="337" y="9" text-anchor="end" fill="#B45309" font-size="3" font-weight="bold">TOP VIEW (+Y UP)</text>',
        '<text x="337" y="14" text-anchor="end" fill="#1B4F72">mm / 1:1 Scale · 35 x 50 cm sheet</text>',
    ]
    titles = [
        "DECK 1: BASE / MOTORS & DRIVER",
        "DECK 2: POWER & DISTRIBUTION",
        "DECK 3: CONTROL & SENSING",
        "DECK 4: PAYLOAD BAY & STATUS LED",
    ]
    for index, (title, ox, oy, features) in enumerate(plates()):
        out.append(f'<g transform="translate({ox},{oy})">')
        out.append(f'<text x="0" y="-2" fill="#1B4F72" font-size="3.2" font-weight="bold">{escape(titles[index])}</text>')
        out.append('<text x="150" y="-2" text-anchor="end" fill="#64748B" font-size="2.2" font-weight="bold">FRONT (+Y)</text>')
        for feat_idx, f in enumerate(features):
            color, fill = {
                "CUT_OUTLINE": ("#1B4F72", "#FFFFFF"),
                "CUT_HOLES": ("#B91C1C", "#FEF2F2"),
                "REFERENCE": ("#0F766E", "#F0FDFA"),
                "POCKET": ("#B45309", "#FFFBEB"),
            }[f.layer]
            if f.name.startswith(("M4", "M3")):
                color, fill = "#B91C1C", "#FEE2E2"
            elif f.name.startswith("WAGO"):
                color, fill = "#EA580C", "#FFF7ED"
            elif f.name.startswith("XL4016"):
                color, fill = "#B45309", "#FFFBEB"
            elif f.name.startswith(("ESP32", "Battery", "TCRT5000")):
                color, fill = "#0F766E", "#F0FDFA"
            elif f.name.startswith("MPU"):
                color, fill = "#B45309", "#FFF7ED"
            attrs = (
                f'id="{title.split()[1]}-{feat_idx}" class="{f.layer}" '
                f'fill="{fill}" stroke="{color}" stroke-width="0.45"'
            )
            if f.layer in ("REFERENCE", "POCKET"):
                attrs += ' stroke-dasharray="1.4 0.8"'
            if f.height:
                svg_y = 100 - (f.y + f.height)
                out.append(
                    f'<rect {attrs} x="{f.x}" y="{svg_y}" width="{f.width}" '
                    f'height="{f.height}" rx="{f.radius}"><title>{escape(f.name)}</title></rect>'
                )
            else:
                svg_cy = 100 - f.y
                out.append(
                    f'<circle {attrs} cx="{f.x}" cy="{svg_cy}" r="{f.width / 2}">'
                    f'<title>{escape(f.name)}</title></circle>'
                )
            if f.name.startswith(("M4", "M3", "Plate")):
                continue
            if f.name.startswith("Strap slot"):
                tx = f.x + f.width / 2
                ty = 100 - (f.y + f.height / 2)
                out.append(
                    f'<text x="{tx}" y="{ty}" text-anchor="middle" dominant-baseline="central" '
                    f'transform="rotate(-90 {tx} {ty})" fill="#B91C1C" font-weight="bold" font-size="2.0">STRAP</text>'
                )
                continue
            if not f.height:
                circle_labels = {
                    "Fuse / dia 12.2": (f.x, 96.5, "FUSE Ø12.2"),
                    "TSOP2238 left": (f.x, 5.5, "TSOP2238 / LEFT"),
                    "TSOP2238 right": (f.x, 5.5, "TSOP2238 / RIGHT"),
                    "LED / dia 5": (f.x, 14.5, "STATUS LED Ø5"),
                }
                lx, ly, label = circle_labels[f.name]
                out.append(
                    f'<text x="{lx}" y="{ly}" text-anchor="middle" fill="#0F172A" '
                    f'font-weight="bold" font-size="2.2">{escape(label)}</text>'
                )
                continue

            tx = f.x + f.width / 2
            ty = 100 - (f.y + f.height / 2)
            label, detail = {
                "Cable riser 36 x 12": ("CABLE RISER", "36 x 12 mm / Decks 1-3"),
                "Motor L-bracket (under-deck)": ("JGB37", "L-bracket (under)"),
                "TB6612FNG Perfboard (85 x 48)": ("TB6612FNG PERTINAKS (85x48 mm)", "Soket + 470uF + 10k + 3x Klemens + 3.3V/GND Bara"),
                "TCRT5000 (front 2.5 cm)": ("TCRT5000", "2.5 cm"),
                "Charge pad (+) 15 x 6": ("PAD (+)", ""),
                "Charge pad (-) 15 x 6": ("PAD (-)", ""),
                "Battery 3S 18650 (footprint)": ("3S 18650 Li-Ion", "70 x 75 mm / +BMS"),
                "WAGO 3.3V lower (19 x 30)": ("WAGO 3.3V", "TB6612/Enc/TCRT"),
                "WAGO GND lower (19 x 30)": ("WAGO GND", "TB6612/Enc/TCRT"),
                "WAGO +12V (19 x 30)": ("WAGO +12V", "Bat->TB66+XL"),
                "WAGO GND main (19 x 30)": ("WAGO GND", "Main:Bat/XL/D1/D3"),
                "WAGO 3.3V upper (30 x 19)": ("WAGO 3.3V", "ESP->MPU/TSOP/D1"),
                "XL4016 (footprint)": ("XL4016", "37 x 60 mm / spacer"),
                "MPU-6050 (footprint)": ("MPU-6050", "Exact center"),
                "ESP32 Perfboard (70 x 35)": ("ESP32 PERTINAKS (70x35 mm)", "Soket + 3.3V/GND Header Barasi"),
                "Cassette INNER BOUNDARY 80 x 26": ("MEDICINE CASSETTE / INNER", "80 x 26 mm / no through-cut"),
                "Switch 19 x 13": ("SWITCH", "19 x 13 mm"),
            }.get(f.name, (f.name, ""))
            size = 2.0 if f.width <= 22 else 2.7
            if f.name.startswith("Charge pad"):
                size = 1.8
            elif f.name.startswith("WAGO"):
                size = 2.2 if f.width == 30 else 1.9
            elif f.name.startswith("XL4016"):
                size = 2.4
            elif f.name.startswith("TCRT5000"):
                size = 1.9
            if detail:
                out.append(
                    f'<text x="{tx}" y="{ty - 1.1}" text-anchor="middle" fill="#0F172A" '
                    f'font-weight="bold" font-size="{size}">{escape(label)}</text>'
                )
                out.append(
                    f'<text x="{tx}" y="{ty + 2.8}" text-anchor="middle" '
                    f'fill="{color}" font-size="{1.65 if f.name.startswith("WAGO") and f.width == 19 else min(size, 2.15)}">{escape(detail)}</text>'
                )
            else:
                out.append(
                    f'<text x="{tx}" y="{ty + 0.7}" text-anchor="middle" fill="#0F172A" '
                    f'font-weight="bold" font-size="{size}">{escape(label)}</text>'
                )
        out.append(
            '<path d="M 0 102.5 V 105 M 0 103.75 H 150 M 150 102.5 V 105" '
            'fill="none" stroke="#1B4F72" stroke-width="0.25" stroke-dasharray="1 1"/>'
        )
        out.append('<text x="75" y="108.5" text-anchor="middle" fill="#1B4F72" font-weight="bold">150 mm x 100 mm · REAR (-Y)</text></g>')
    out.append('<rect x="5" y="264" width="340" height="19" rx="2" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="0.35"/>')
    notes = [
        "NAVY: outer profile cut  |  CRIMSON: through-holes, 36 x 12 mm riser (Decks 1-3) & Ø4.4 mm M4 rods (8 mm inset)",
        "DO NOT THROUGH-CUT: dashed PCB/IR/TCRT5000/pad references and 80 x 26 mm cassette pocket (solid Deck 4).",
        "5 mm Dekota (PVC foam): hand-cut or CNC router ONLY (DO NOT laser-cut PVC). Thin rear face for KCD11 switch clips.",
        "1:1 Print Verification: 100% scale / disable fit-to-page. Calibration bar: 50 mm",
    ]
    for i, note in enumerate(notes):
        out.append(f'<text x="10" y="{268 + i * 4}" fill="#334155" font-size="2.35">{escape(note)}</text>')
    out.append('<path d="M 265 280 h 50 m -50 -1 v 2 m 50 -2 v 2" fill="none" stroke="#1B4F72" stroke-width="0.3"/>')
    return "\n".join(out + ["</svg>", ""])


def dxf_text():
    """ASCII DXF R12 entities (true top view); explicit INSUNITS=4 documents mm for importers."""
    out = []

    def pairs(*values):
        out.extend(str(v) for v in values)

    pairs(0, "SECTION", 2, "HEADER", 9, chr(36) + "ACADVER", 1, "AC1009",
          9, chr(36) + "INSUNITS", 70, 4, 0, "ENDSEC",
          0, "SECTION", 2, "TABLES", 0, "TABLE", 2, "LAYER", 70, 4)
    for layer, color in (("CUT_OUTLINE", 5), ("CUT_HOLES", 1), ("REFERENCE", 3), ("POCKET", 6)):
        pairs(0, "LAYER", 2, layer, 70, 1 if layer in ("REFERENCE", "POCKET") else 0,
              62, color, 6, "CONTINUOUS")
    pairs(0, "ENDTAB", 0, "ENDSEC", 0, "SECTION", 2, "ENTITIES")

    def line(layer, x1, y1, x2, y2):
        pairs(0, "LINE", 8, layer, 10, x1, 20, y1, 30, 0, 11, x2, 21, y2, 31, 0)

    for _, ox, oy, features in plates():
        dxf_oy = SHEET_HEIGHT - oy - 100
        for f in features:
            x, y = ox + f.x, dxf_oy + f.y
            if not f.height:
                pairs(0, "CIRCLE", 8, f.layer, 10, x, 20, y, 30, 0, 40, f.width / 2)
                continue
            w, h, r = f.width, f.height, f.radius
            line(f.layer, x + r, y, x + w - r, y)
            line(f.layer, x + w, y + r, x + w, y + h - r)
            line(f.layer, x + w - r, y + h, x + r, y + h)
            line(f.layer, x, y + h - r, x, y + r)
            if r:
                for cx, cy, start in ((x + w - r, y + r, 270), (x + w - r, y + h - r, 0),
                                      (x + r, y + h - r, 90), (x + r, y + r, 180)):
                    pairs(0, "ARC", 8, f.layer, 10, cx, 20, cy, 30, 0, 40, r, 50, start, 51, start + 90)
    pairs(0, "ENDSEC", 0, "EOF")
    return "\n".join(out) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Fail if checked-in drawings are stale")
    args = parser.parse_args()
    for name, content in (("dekota_kesim_sablonu.svg", svg_text()), ("dekota_katmanlari.dxf", dxf_text())):
        path = ROOT / name
        if args.check:
            if path.read_text(encoding="utf-8") != content:
                raise SystemExit(f"Stale drawing: {path}")
        else:
            path.write_text(content, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
