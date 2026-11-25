"""Fabrication dimensions and wheel clearances must agree with the digital twin."""

from pathlib import Path
import re
import runpy
import xml.etree.ElementTree as ET

import pytest

from self_balancing_robot import CONFIG


ROOT = Path(__file__).resolve().parents[2]
CAD = ROOT / "docs/cad"
NS = {"s": "http://www.w3.org/2000/svg"}


def test_generated_drawings_are_current():
    generator = runpy.run_path(str(CAD / "generate_chassis.py"))
    for name, function in (("pleksi_kesim_sablonu.svg", "svg_text"),
                           ("pleksi_katmanlari.dxf", "dxf_text")):
        assert (CAD / name).read_text(encoding="utf-8") == generator[function]()


def test_svg_has_physical_scale_and_specified_cut_dimensions():
    svg = ET.parse(CAD / "pleksi_kesim_sablonu.svg").getroot()
    assert (svg.get("width"), svg.get("height"), svg.get("viewBox")) == (
        "350mm", "285mm", "0 0 350 285")
    outlines = svg.findall(".//s:rect[@class='CUT_OUTLINE']", NS)
    assert len(outlines) == 4
    assert all((p.get("width"), p.get("height"), p.get("rx")) == ("150", "100", "5") for p in outlines)
    pocket = svg.find(".//s:rect[@class='POCKET']", NS)
    assert pocket is not None
    assert tuple(float(pocket.get(k)) for k in ("x", "y", "width", "height")) == (35, 37, 80, 26)
    circles = svg.findall(".//s:circle[@class='CUT_HOLES']", NS)
    radii = [float(c.get("r")) for c in circles]
    assert radii.count(2.2) == 16
    assert radii.count(6.1) == 1
    assert radii.count(2.5) == 1


def test_chassis_ssot_dimensions_and_non_overlap():
    chassis_mod = runpy.run_path(str(CAD / "generate_chassis.py"))
    ssot_plates = chassis_mod["plates"]()
    assert len(ssot_plates) == 4

    riser_count = 0
    for name, _, _, features in ssot_plates:
        rods = [(f.x, f.y) for f in features if f.name == "M4 rod / dia 4.4"]
        assert sorted(rods) == [(8, 8), (8, 92), (142, 8), (142, 92)]

        risers = [f for f in features if f.name == "Cable riser 36 x 12"]
        if name == "DECK 4 - PAYLOAD":
            assert risers == []
        else:
            assert len(risers) == 1
            riser_count += 1

        rects = [f for f in features if f.layer != "CUT_OUTLINE" and f.height > 0]
        for i, a in enumerate(rects):
            for b in rects[i + 1:]:
                separated = (
                    a.x + a.width <= b.x
                    or b.x + b.width <= a.x
                    or a.y + a.height <= b.y
                    or b.y + b.height <= a.y
                )
                assert separated, f"{name}: overlap between {a.name} and {b.name}"

    assert riser_count == 3

    deck1 = dict((f.name, f) for f in ssot_plates[0][3])
    deck2 = dict((f.name, f) for f in ssot_plates[1][3])
    deck3 = dict((f.name, f) for f in ssot_plates[2][3])
    assert "TCRT5000 (front 2.5 cm)" in deck1
    assert (deck2["Battery 3S 18650 (footprint)"].width, deck2["Battery 3S 18650 (footprint)"].height) == (58, 74)
    assert (deck3["ESP32 DevKit V1 (no shield)"].width, deck3["ESP32 DevKit V1 (no shield)"].height) == (55, 28)

    wagos = [f for _, _, _, features in ssot_plates for f in features if f.name.startswith("WAGO")]
    assert len(wagos) == 5
    assert sum(1 for f in ssot_plates[0][3] if f.name.startswith("WAGO")) == 2
    assert sum(1 for f in ssot_plates[1][3] if f.name.startswith("WAGO")) == 2
    assert sum(1 for f in ssot_plates[2][3] if f.name.startswith("WAGO")) == 1
    assert not any("Mini PDB" in f.name for _, _, _, features in ssot_plates for f in features)


def test_dxf_circles_match_svg_and_ir_is_not_cut():
    svg = ET.parse(CAD / "pleksi_kesim_sablonu.svg").getroot()
    svg_circles = set()
    tsop_left_svg = None
    for group in svg.findall("s:g", NS):
        ox, oy = map(float, re.findall(r"[\d.]+", group.get("transform")))
        for c in group.findall("s:circle", NS):
            svg_circles.add((c.get("class"), ox + float(c.get("cx")),
                             285 - oy - float(c.get("cy")), float(c.get("r"))))
            title = c.find("s:title", NS)
            if title is not None and title.text == "TSOP2238 left":
                tsop_left_svg = (float(c.get("cx")), float(c.get("cy")), oy)
    assert tsop_left_svg is not None
    assert tsop_left_svg[:2] == (32.5, 0.0)  # true top view: front edge (+Y) is at SVG top (cy=0)

    lines = (CAD / "pleksi_katmanlari.dxf").read_text().splitlines()
    dxf_circles = set()
    tsop_left_dxf_y = None
    entity = {}
    for code, value in zip(lines[::2], lines[1::2], strict=False):
        if code == "0":
            if entity.get("0") == "CIRCLE":
                tup = (entity["8"], float(entity["10"]), float(entity["20"]), float(entity["40"]))
                dxf_circles.add(tup)
                if tup[0] == "REFERENCE" and tup[1] == 10 + 32.5:
                    tsop_left_dxf_y = tup[2]
            entity = {}
        entity[code] = value
    assert dxf_circles == svg_circles
    assert sum(c[0] == "REFERENCE" for c in dxf_circles) == 2
    assert tsop_left_dxf_y == 285 - tsop_left_svg[2]  # upper edge of Deck 3 in DXF true top view


def test_webots_wheels_clear_full_width_base_and_match_odometry():
    world = (ROOT / "webots/worlds/self_balancing_robot.wbt").read_text(encoding="utf-8")
    centers = [float(v) for v in re.findall(r'name "(?:left|right)_wheel"\s+translation ([-\d.]+) 0 0', world)]
    assert len(centers) == 2
    assert centers[1] - centers[0] == pytest.approx(CONFIG.mechanics.track_width)
    assert "size 0.150 0.100 0.005" in world
    widths = [float(v) for v in re.findall(r'geometry Cylinder\s*{\s*height ([\d.]+)\s*radius 0.0425', world)]
    assert len(widths) == 2
    for center, width in zip(centers, widths, strict=True):
        assert abs(center) - width / 2 - 0.150 / 2 >= 0.0025 - 1e-9


def test_printable_pdf_features_match_chassis_ssot():
    chassis_mod = runpy.run_path(str(CAD / "generate_chassis.py"))
    pdf_mod = runpy.run_path(str(CAD / "generate_printable_pdf.py"))

    ssot_plates = chassis_mod["plates"]()
    pdf_pages = pdf_mod["get_layer_features"]()
    assert len(pdf_pages) == len(ssot_plates)

    for (_, _, _, raw_features), (_, _, pdf_features) in zip(ssot_plates, pdf_pages, strict=True):
        expected = [
            (f.layer, f.x, f.y, f.width, f.height)
            for f in raw_features
            if f.layer != "CUT_OUTLINE"
        ]
        actual = [
            (f["layer"], f["x"], f["y"], f["width"], f["height"])
            for f in pdf_features
        ]
        assert actual == expected
