"""Generate matching millimetre SVG/DXF drawings using only the standard library.

CUT_* entities are through cuts; REFERENCE and POCKET are not through cuts.
Board footprints are placement envelopes, not measured mounting patterns.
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
    """Coordinates in mm: origin at rear left, front is local y=100."""
    common = [Feature("Plate 150 x 100 / R5", "CUT_OUTLINE", 0, 0, 150, 100, 5)]
    common += [Feature("M4 rod / dia 4.4", "CUT_HOLES", x, y, 4.4)
               for x in (6, 144) for y in (6, 94)]
    common += [Feature("Cable riser 40 x 20", "CUT_HOLES", 55, 15, 40, 20)]
    return [
        ("DECK 1 - BASE", 10, 25, common + [
            Feature("Motor L-bracket (measure)", "REFERENCE", 12, 28, 18, 44),
            Feature("Motor L-bracket (measure)", "REFERENCE", 120, 28, 18, 44),
            Feature("TB6612FNG", "REFERENCE", 64, 39, 22, 22),
            Feature("Charge pad (+) 15 x 6", "REFERENCE", 52.5, 91, 15, 6),
            Feature("Charge pad (-) 15 x 6", "REFERENCE", 82.5, 91, 15, 6),
        ]),
        ("DECK 2 - POWER", 185, 25, common + [
            Feature("Switch 19 x 13", "CUT_HOLES", 10.5, 11.5, 19, 13),
            Feature("Fuse / dia 12.2", "CUT_HOLES", 130, 18, 12.2),
            Feature("Battery (footprint)", "REFERENCE", 37.5, 38, 75, 24),
            Feature("Mini PDB (footprint)", "REFERENCE", 13, 68, 35, 25),
            Feature("XL4016 (footprint)", "REFERENCE", 90, 68, 45, 25),
            *[Feature("Strap slot 16 x 8", "CUT_HOLES", x, y, 16, 8)
              for x in (17, 117) for y in (38, 54)],
        ]),
        ("DECK 3 - CONTROL", 10, 150, common + [
            Feature("MPU-6050 (footprint)", "REFERENCE", 65, 42.5, 20, 15),
            Feature("ESP32 shield (measure)", "REFERENCE", 42.5, 62, 65, 28),
            Feature("TSOP2238 left", "REFERENCE", 32.5, 100, 3),
            Feature("TSOP2238 right", "REFERENCE", 117.5, 100, 3),
        ]),
        ("DECK 4 - PAYLOAD", 185, 150, common + [
            Feature("Cassette INNER BOUNDARY 80 x 26", "POCKET", 35, 37, 80, 26),
            Feature("LED / dia 5", "CUT_HOLES", 75, 92, 5),
        ]),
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
        '150 x 100 mm Dekota | 40 x 20 mm cable riser | 190 mm wheel track: verify physical assembly</text>',
        '<text x="337" y="9" text-anchor="end" fill="#B45309" font-size="3" font-weight="bold">TECHNICAL LAYOUT</text>',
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
        for f in features:
            color, fill = {
                "CUT_OUTLINE": ("#1B4F72", "#FFFFFF"),
                "CUT_HOLES": ("#B91C1C", "#FEF2F2"),
                "REFERENCE": ("#0F766E", "#F0FDFA"),
                "POCKET": ("#B45309", "#FFFBEB"),
            }[f.layer]
            if f.name.startswith(("M4", "M3")):
                color, fill = "#B91C1C", "#FEE2E2"
            elif f.name.startswith("Cable"):
                color, fill = "#1B4F72", "#EFF6FF"
            elif f.name.startswith("Mini PDB"):
                color, fill = "#6C3483", "#F5F3FF"
            elif f.name.startswith("XL4016"):
                color, fill = "#B45309", "#FFFBEB"
            elif f.name.startswith(("ESP32", "Battery")):
                color, fill = "#0F766E", "#F0FDFA"
            elif f.name.startswith("MPU"):
                color, fill = "#B45309", "#FFF7ED"
            attrs = (
                f'id="{title.split()[1]}-{features.index(f)}" class="{f.layer}" '
                f'fill="{fill}" stroke="{color}" stroke-width="0.45"'
            )
            if f.layer in ("REFERENCE", "POCKET"):
                attrs += ' stroke-dasharray="1.4 0.8"'
            if f.height:
                out.append(
                    f'<rect {attrs} x="{f.x}" y="{f.y}" width="{f.width}" '
                    f'height="{f.height}" rx="{f.radius}"><title>{escape(f.name)}</title></rect>'
                )
            else:
                out.append(
                    f'<circle {attrs} cx="{f.x}" cy="{f.y}" r="{f.width / 2}">'
                    f'<title>{escape(f.name)}</title></circle>'
                )
            if not f.name.startswith(("M4", "M3", "Plate")):
                tx = f.x + f.width / 2 if f.height else f.x
                ty = f.y + f.height / 2 if f.height else f.y - f.width / 2 - 2
                label, detail = {
                    "Cable riser 40 x 20": ("CABLE RISER", "40 x 20 mm / vertical shaft"),
                    "Motor L-bracket (measure)": ("JGB37", "L-bracket"),
                    "TB6612FNG": ("TB6612FNG", "Motor driver"),
                    "Battery (footprint)": ("3S 18650 Li-Ion BATTERY", "Centered / placement ref"),
                    "Mini PDB (footprint)": ("MINI PDB", "KF301 terminals"),
                    "XL4016 (footprint)": ("XL4016 REGULATOR", "12 V -> 5 V / placement"),
                    "MPU-6050 (footprint)": ("MPU-6050", "Exact center"),
                    "ESP32 shield (measure)": ("ESP32 38-PIN SHIELD", "Screw terminal / measure"),
                    "Cassette INNER BOUNDARY 80 x 26": ("MEDICINE CASSETTE / INNER", "80 x 26 mm / no through-cut"),
                    "Switch 19 x 13": ("SWITCH", "19 x 13 mm"),
                    "Strap slot 16 x 8": ("STRAP SLOT", "16 x 8 mm"),
                    "Fuse / dia 12.2": ("FUSE Ø12.2", ""),
                    "LED / dia 5": ("STATUS LED Ø5", ""),
                    "TSOP2238 left": ("TSOP2238 / LEFT", ""),
                    "TSOP2238 right": ("TSOP2238 / RIGHT", ""),
                    "Charge pad (+) 15 x 6": ("CHARGE PAD (+)", "15 x 6 mm"),
                    "Charge pad (-) 15 x 6": ("CHARGE PAD (-)", "15 x 6 mm"),
                }.get(f.name, (f.name, ""))
                size = 2.1 if f.width <= 22 else 2.8
                if f.name.startswith(("Charge pad", "Strap slot")):
                    size = 1.8
                if not f.height:
                    size = 2.3
                out.append(
                    f'<text x="{tx}" y="{ty - 1 if detail else ty + 0.8}" '
                    f'text-anchor="middle" fill="#0F172A" font-weight="bold" '
                    f'font-size="{size}">{escape(label)}</text>'
                )
                if detail:
                    out.append(
                        f'<text x="{tx}" y="{ty + 3}" text-anchor="middle" '
                        f'fill="{color}" font-size="{min(size, 2.25)}">{escape(detail)}</text>'
                    )
        out.append(
            '<path d="M 0 103 V 106 M 0 104.5 H 150 M 150 103 V 106" '
            'fill="none" stroke="#1B4F72" stroke-width="0.25" stroke-dasharray="1 1"/>'
        )
        out.append('<text x="75" y="110" text-anchor="middle" fill="#1B4F72" font-weight="bold">150 mm x 100 mm · FRONT / +Y</text></g>')
    out.append('<rect x="5" y="263" width="340" height="19" rx="2" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="0.35"/>')
    notes = [
        "NAVY: outer profile cut  |  CRIMSON: through-holes & Ø4.4 mm M4 threaded rods (6 mm edge inset)",
        "DO NOT THROUGH-CUT: dashed PCB/IR/pad references and 80 x 26 mm cassette inner pocket (framed atop solid deck).",
        "Verify PCB/bracket holes and TSOP2238 mount against physical parts. CAM export: select CUT_OUTLINE + CUT_HOLES only.",
        "1:1 Print Verification: 100% scale / disable fit-to-page. Calibration bar: 50 mm",
    ]
    for i, note in enumerate(notes):
        out.append(f'<text x="10" y="{267 + i * 4}" fill="#334155" font-size="2.35">{escape(note)}</text>')
    out.append('<path d="M 265 279 h 50 m -50 -1 v 2 m 50 -2 v 2" fill="none" stroke="#1B4F72" stroke-width="0.3"/>')
    return "\n".join(out + ["</svg>", ""])


def dxf_text():
    """ASCII DXF R12 entities; explicit INSUNITS=4 documents mm for importers."""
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
        for f in features:
            x, y = ox + f.x, SHEET_HEIGHT - oy - f.y
            if not f.height:
                pairs(0, "CIRCLE", 8, f.layer, 10, x, 20, y, 30, 0, 40, f.width / 2)
                continue
            y -= f.height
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
    for name, content in (("pleksi_kesim_sablonu.svg", svg_text()), ("pleksi_katmanlari.dxf", dxf_text())):
        path = ROOT / name
        if args.check:
            if path.read_text(encoding="utf-8") != content:
                raise SystemExit(f"Stale drawing: {path}")
        else:
            path.write_text(content, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
