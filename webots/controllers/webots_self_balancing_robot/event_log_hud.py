"""Webots HUD Event Log panel styled after turret-multimission."""

from collections import deque
from typing import Any

BG_COLOR = 0x0B0F14
BG_ALPHA = 0.78
BORDER_COLOR = 0x4B555F
DIVIDER_COLOR = 0x3C4650
HEADER_COLOR = 0xFFC800

EVENT_COLOR_SYS = 0x50FA7B
EVENT_COLOR_MODE = 0xFFD700
EVENT_COLOR_INFO = 0xFFBF00
EVENT_COLOR_CMD = 0xD8E0E8
EVENT_COLOR_WARN = 0xFF5555


class EventLogPanel:
    """Semi-transparent dark Webots Display event log without timestamps."""

    def __init__(self, max_lines: int = 5) -> None:
        self.max_lines = max_lines
        self.entries: deque[tuple[str, int]] = deque(maxlen=max_lines)

    def push(self, msg: str, color: int = EVENT_COLOR_CMD) -> bool:
        """Clean and append an event line, skipping empty or consecutive duplicates."""
        clean_msg = msg.strip().replace("\n", " ")
        if not clean_msg:
            return False
        if self.entries and self.entries[-1][0] == clean_msg:
            return False
        self.entries.append((clean_msg, color))
        return True

    def clear(self) -> None:
        """Clear all stored event entries."""
        self.entries.clear()

    def render_display(self, display: Any) -> None:
        """Render the semi-transparent EVENT LOG box on a Webots Display device."""
        disp_w = int(display.getWidth())
        disp_h = int(display.getHeight())

        # Overwrite pixels completely before painting semi-transparent background
        display.setOpacity(1.0)
        display.setAlpha(BG_ALPHA)
        display.setColor(BG_COLOR)
        display.fillRectangle(0, 0, disp_w, disp_h)

        # Draw crisp opaque frame, header, and divider
        display.setAlpha(1.0)
        display.setColor(BORDER_COLOR)
        display.drawRectangle(0, 0, disp_w - 1, disp_h - 1)

        display.setFont("Arial", 10, True)
        display.setColor(HEADER_COLOR)
        display.drawText("EVENT LOG", 10, 6)

        display.setColor(DIVIDER_COLOR)
        display.drawLine(8, 23, disp_w - 9, 23)

        display.setFont("Arial", 11, True)
        y_pos = 30
        for text, color in self.entries:
            display.setColor(color)
            display.drawText(text, 10, y_pos)
            y_pos += 20

    def render_labels_fallback(self, robot: Any) -> None:
        """Fallback renderer using Supervisor setLabel when Display is unavailable."""
        robot.setLabel(7, "EVENT LOG", 0.015, 0.735, 0.042, HEADER_COLOR, 0.0, "Arial")
        log_ys = (0.770, 0.805, 0.840, 0.875, 0.910)
        items = list(self.entries)
        for idx, y_pos in enumerate(log_ys):
            if idx < len(items):
                text, line_color = items[idx]
            else:
                text, line_color = "", EVENT_COLOR_CMD
            robot.setLabel(1 + idx, text, 0.015, y_pos, 0.044, line_color, 0.0, "Arial")
