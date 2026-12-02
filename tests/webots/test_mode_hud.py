"""Webots kontrolcu ust orta mod bilgi bandi (HUD) icin birim testleri."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re
import sys
import types

import pytest

ROOT = Path(__file__).resolve().parents[2]
CONTROLLER_PATH = ROOT / "webots" / "controllers" / "webots_self_balancing_robot" / "webots_self_balancing_robot.py"
WORLD_PATH = ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"


class _FakeRobot:
    def __init__(self) -> None:
        self.labels: dict[int, tuple[str, float, float, float, int, float, str]] = {}

    def setLabel(
        self,
        label_id: int,
        text: str,
        x: float,
        y: float,
        size: float,
        color: int,
        transparency: float,
        font: str,
    ) -> None:
        self.labels[label_id] = (text, x, y, size, color, transparency, font)


def _load_controller_module(monkeypatch: pytest.MonkeyPatch):
    stub_controller = types.ModuleType("controller")
    stub_controller.Keyboard = type("Keyboard", (), {})
    stub_controller.Supervisor = type("Supervisor", (), {})
    monkeypatch.setitem(sys.modules, "controller", stub_controller)

    spec = importlib.util.spec_from_file_location("webots_self_balancing_robot_hud_test", CONTROLLER_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.unit
def test_format_mode_banner_and_colors(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_controller_module(monkeypatch)

    assert mod.format_mode_banner("pid", False) == "[PID CONTROLLER]"
    assert mod.format_mode_banner("pid", True) == "[PID CONTROLLER (DOB ACTIVE)]"
    assert mod.format_mode_banner("lqi", False) == "[LQI CONTROLLER]"
    assert mod.format_mode_banner("lqi", True) == "[LQI CONTROLLER (DOB ACTIVE)]"

    assert mod.mode_banner_color("pid") == 0xFFD700
    assert mod.mode_banner_color("lqi") == 0x00E676


@pytest.mark.unit
def test_compute_centered_label_x_centers_short_and_long_banners(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_controller_module(monkeypatch)

    short_text = mod.format_mode_banner("pid", False)
    long_text = mod.format_mode_banner("lqi", True)

    short_x = mod.compute_centered_label_x(short_text)
    long_x = mod.compute_centered_label_x(long_text)

    assert 0.30 < short_x < 0.48
    assert 0.30 < long_x < 0.48
    assert long_x < short_x


@pytest.mark.unit
def test_render_mode_hud_sets_only_top_mode_label(monkeypatch: pytest.MonkeyPatch) -> None:
    mod = _load_controller_module(monkeypatch)
    robot = _FakeRobot()

    mod.render_mode_hud(robot, "pid", False)
    assert list(robot.labels.keys()) == [0]
    text, x, y, size, color, transparency, font = robot.labels[0]
    assert text == "[PID CONTROLLER]"
    assert 0.30 < x < 0.48
    assert y == pytest.approx(0.020)
    assert size == pytest.approx(0.056)
    assert color == 0xFFD700
    assert transparency == pytest.approx(0.0)
    assert font == "Arial"

    mod.render_mode_hud(robot, "lqi", True)
    assert list(robot.labels.keys()) == [0]
    text, x, y, size, color, transparency, font = robot.labels[0]
    assert text == "[LQI CONTROLLER (DOB ACTIVE)]"
    assert 0.30 < x < 0.48
    assert y == pytest.approx(0.020)
    assert size == pytest.approx(0.056)
    assert color == 0x00E676
    assert transparency == pytest.approx(0.0)
    assert font == "Arial"


@pytest.mark.unit
def test_world_has_no_event_log_display_and_keeps_default_robot_name() -> None:
    assert not (CONTROLLER_PATH.parent / "event_log_hud.py").exists()

    world_text = WORLD_PATH.read_text(encoding="utf-8")
    assert "event_log_display" not in world_text

    robot_header_match = re.search(
        r"DEF\s+cdtp_balance_robot\s+Robot\s*\{(?P<body>.*?)children\s*\[",
        world_text,
        re.DOTALL,
    )
    assert robot_header_match is not None
    assert "name " not in robot_header_match.group("body")
