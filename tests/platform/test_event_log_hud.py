"""Unit tests for the turret-multimission-style Webots event log HUD."""

from pathlib import Path
import re

from event_log_hud import (
    BG_ALPHA,
    BG_COLOR,
    BORDER_COLOR,
    DIVIDER_COLOR,
    EVENT_COLOR_CMD,
    EVENT_COLOR_INFO,
    EVENT_COLOR_SYS,
    EVENT_COLOR_WARN,
    HEADER_COLOR,
    EventLogPanel,
)


ROOT = Path(__file__).resolve().parents[2]


class _FakeDisplay:
    def __init__(self, width: int = 360, height: int = 134) -> None:
        self._width = width
        self._height = height
        self.calls: list[tuple] = []

    def getWidth(self) -> int:
        return self._width

    def getHeight(self) -> int:
        return self._height

    def setOpacity(self, opacity: float) -> None:
        self.calls.append(("setOpacity", opacity))

    def setAlpha(self, alpha: float) -> None:
        self.calls.append(("setAlpha", alpha))

    def setColor(self, color: int) -> None:
        self.calls.append(("setColor", color))

    def fillRectangle(self, x: int, y: int, width: int, height: int) -> None:
        self.calls.append(("fillRectangle", x, y, width, height))

    def drawRectangle(self, x: int, y: int, width: int, height: int) -> None:
        self.calls.append(("drawRectangle", x, y, width, height))

    def setFont(self, font: str, size: int, anti_aliasing: bool) -> None:
        self.calls.append(("setFont", font, size, anti_aliasing))

    def drawText(self, text: str, x: int, y: int) -> None:
        self.calls.append(("drawText", text, x, y))

    def drawLine(self, x1: int, y1: int, x2: int, y2: int) -> None:
        self.calls.append(("drawLine", x1, y1, x2, y2))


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


def test_event_log_panel_cleans_deduplicates_and_caps_lines() -> None:
    panel = EventLogPanel(max_lines=5)
    assert panel.push("   \n  ") is False
    assert panel.push("  [SYS] READY\nLINE  ", EVENT_COLOR_SYS) is True
    assert panel.push("[SYS] READY LINE", EVENT_COLOR_SYS) is False

    for idx in range(6):
        assert panel.push(f"[CMD] STEP {idx}", EVENT_COLOR_CMD) is True

    assert len(panel.entries) == 5
    texts = [text for text, _ in panel.entries]
    assert texts == [f"[CMD] STEP {idx}" for idx in range(1, 6)]
    assert all(not re.search(r"\[\s*\d+\.\ds\]", t) for t in texts)


def test_event_log_panel_renders_display_overlay() -> None:
    panel = EventLogPanel(max_lines=5)
    panel.push("[SYS] DIGITAL TWIN READY - BALANCING", EVENT_COLOR_SYS)
    panel.push("[WARN] MEDICINE BOX DROPPED", EVENT_COLOR_WARN)

    display = _FakeDisplay()
    panel.render_display(display)

    assert ("setOpacity", 1.0) in display.calls
    assert ("setAlpha", BG_ALPHA) in display.calls
    assert ("setColor", BG_COLOR) in display.calls
    assert ("fillRectangle", 0, 0, 360, 134) in display.calls
    assert ("setColor", BORDER_COLOR) in display.calls
    assert ("drawRectangle", 0, 0, 359, 133) in display.calls
    assert ("setColor", HEADER_COLOR) in display.calls
    assert ("drawText", "EVENT LOG", 10, 6) in display.calls
    assert ("setColor", DIVIDER_COLOR) in display.calls
    assert ("drawLine", 8, 23, 351, 23) in display.calls

    assert ("setColor", EVENT_COLOR_SYS) in display.calls
    assert ("drawText", "[SYS] DIGITAL TWIN READY - BALANCING", 10, 30) in display.calls
    assert ("setColor", EVENT_COLOR_WARN) in display.calls
    assert ("drawText", "[WARN] MEDICINE BOX DROPPED", 10, 50) in display.calls


def test_event_log_panel_fallback_labels_preserve_mode_and_footer_ids() -> None:
    panel = EventLogPanel(max_lines=5)
    panel.push("[SYS] READY", EVENT_COLOR_SYS)
    panel.push("[IR] HOMING STARTED (SCAN)", EVENT_COLOR_INFO)

    robot = _FakeRobot()
    panel.render_labels_fallback(robot)

    assert 0 not in robot.labels
    assert 6 not in robot.labels
    assert robot.labels[7][0] == "EVENT LOG"
    assert robot.labels[7][4] == HEADER_COLOR
    assert robot.labels[1][0] == "[SYS] READY"
    assert robot.labels[1][4] == EVENT_COLOR_SYS
    assert robot.labels[2][0] == "[IR] HOMING STARTED (SCAN)"
    assert robot.labels[2][4] == EVENT_COLOR_INFO
    assert robot.labels[3][0] == ""
    assert robot.labels[5][0] == ""


def test_world_has_event_log_display_and_keeps_default_robot_name() -> None:
    world_text = (ROOT / "webots" / "worlds" / "self_balancing_robot.wbt").read_text(encoding="utf-8")

    display_match = re.search(r"Display\s*\{[^}]*\}", world_text, re.DOTALL)
    assert display_match is not None
    display_block = display_match.group(0)
    assert 'name "event_log_display"' in display_block
    assert "width 360" in display_block
    assert "height 134" in display_block

    robot_match = re.search(
        r"DEF cdtp_balance_robot Robot\s*\{(.*?)controller\s+\"webots_self_balancing_robot\"",
        world_text,
        re.DOTALL,
    )
    assert robot_match is not None
    robot_body = robot_match.group(1)
    assert not re.search(r'^\s{2}name\s+"', robot_body, re.MULTILINE)
