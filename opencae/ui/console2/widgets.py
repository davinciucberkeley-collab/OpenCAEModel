"""Small widgets of Console 2.0: the assume switch, the ghost-text label, the suggestion popup and the welcome card."""
from __future__ import annotations

from typing import Callable

from PySide6.QtCore import QPoint, Qt, QTimer
from PySide6.QtWidgets import (QButtonGroup, QFrame, QHBoxLayout, QLabel, QLineEdit, QListWidget, QPushButton,
                               QToolButton, QVBoxLayout, QWidget)

from opencae.ui.console import MONO, FlowLayout, make_chip

ASSUME_TIPS = {
    "auto": "Auto: when an input is missing, use the documented default, say so, and mark results that depend on it "
            "as conditional.",
    "ask": "Ask: when an input is missing, stop and ask me.",
    "off": "Off: never assume anything; stop and name the missing input.",
}
SEG_CSS = ("QPushButton { background:#1b1e26; color:#8b95a5; border:1px solid #3a414d; padding:2px 9px; "
           "font-size:11px; } QPushButton:checked { background:#2f4a66; color:white; border-color:#4c9be8; } "
           "QPushButton:hover { color:white; }")


class AssumeSwitch(QWidget):
    """Auto | Ask | Off, kept in step with ``Engine.assume_mode``. A click runs ``assume <mode>`` through the console."""

    def __init__(self, on_pick: Callable[[str], None], parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        self.label = QLabel("Assume:")
        self.label.setStyleSheet("color:#8b95a5; font-size:11px; padding-right:4px;")
        lay.addWidget(self.label)
        self.group = QButtonGroup(self)
        self.group.setExclusive(True)
        self.buttons = {}
        for i, mode in enumerate(("auto", "ask", "off")):
            b = QPushButton(mode.capitalize())
            b.setCheckable(True)
            b.setToolTip(ASSUME_TIPS[mode])
            b.setFocusPolicy(Qt.NoFocus)
            b.setCursor(Qt.PointingHandCursor)
            b.setStyleSheet(SEG_CSS)
            b.clicked.connect(lambda _=False, m=mode: on_pick(m))
            self.group.addButton(b)
            lay.addWidget(b)
            self.buttons[mode] = b
        self.setToolTip("What to do when a command lacks an input (material, mesh, support ...)")
        self.set_mode("auto")

    def set_mode(self, mode: str) -> None:
        for m, b in self.buttons.items():
            b.setChecked(m == mode)

    def mode(self) -> str:
        return next((m for m, b in self.buttons.items() if b.isChecked()), "auto")


class GhostLabel(QLabel):
    """Dim text drawn inside the input, right after what is typed: the rest of the matched command's syntax."""

    def __init__(self, edit: QLineEdit):
        super().__init__(edit)
        self.edit = edit
        self.setAttribute(Qt.WA_TransparentForMouseEvents, True)
        self.setStyleSheet(f"color:#586074; font-family:{MONO}; font-size:10pt; background:transparent; border:none;")
        self.setFont(edit.font())
        self.hide()

    def show_text(self, text: str) -> None:
        e = self.edit
        if not text or e.cursorPosition() != len(e.text()) or not e.text():
            self.hide()
            return
        r = e.cursorRect()
        self.setText(text)
        self.adjustSize()
        x = r.right() + 2
        if x + 20 > e.width():
            self.hide()
            return
        self.setFixedWidth(min(self.sizeHint().width() + 4, e.width() - x - 4))
        self.move(x, max(0, (e.height() - self.height()) // 2))
        self.show()
        self.raise_()


class PopupList(QListWidget):
    """The suggestion list: a small window above the input, never taking the keyboard focus (so it can grow beyond the
    height of the console dock)."""

    def __init__(self, owner: QWidget):
        super().__init__(None)
        self.owner = owner
        self.setWindowFlags(Qt.ToolTip | Qt.FramelessWindowHint)
        self.setAttribute(Qt.WA_ShowWithoutActivating, True)
        self.setObjectName("consolePopup")
        self.setFocusPolicy(Qt.NoFocus)
        self.setStyleSheet(f"QListWidget {{ background:#171a20; color:#c0caf5; border:1px solid #4c9be8; "
                           f"font-family:{MONO}; font-size:10pt; }} QListWidget::item {{ padding:2px 6px; }} "
                           "QListWidget::item:selected { background:#2f4a66; color:white; }")

    def place(self, anchor: QWidget, rows: int) -> None:
        row_h = max(self.sizeHintForRow(0), 18)
        h = min(rows, 10) * row_h + 6
        w = max(anchor.width(), 320)
        top = anchor.mapToGlobal(QPoint(0, 0))
        self.setGeometry(top.x(), top.y() - h - 3, w, h)


class WelcomeCard(QFrame):
    """The first-start card: what is new in 2.0 and four commands to click. Dismissed for good with "Got it"."""

    def __init__(self, win, on_command: Callable[[str], None], on_dismiss: Callable[[], None], examples: list):
        super().__init__(win)
        self.setObjectName("welcome20")
        self.setStyleSheet("QFrame#welcome20 { background:#1b2230; border:1px solid #4c9be8; border-radius:8px; } "
                           "QLabel { background:transparent; color:#c0caf5; }")
        v = QVBoxLayout(self)
        v.setContentsMargins(16, 12, 16, 12)
        v.setSpacing(8)
        head = QHBoxLayout()
        title = QLabel("<span style='font-size:15px; font-weight:600;'>Welcome to OpenCAE Studio 2.0</span>")
        head.addWidget(title, 1)
        x = QToolButton()
        x.setText("×")
        x.setToolTip("Close (shown again next start)")
        x.setStyleSheet("QToolButton { border:none; color:#8b95a5; font-size:16px; } QToolButton:hover { color:white; }")
        x.clicked.connect(self.hide)
        head.addWidget(x)
        v.addLayout(head)
        body = QLabel("You can now do most things by typing: assign materials and meshes, add loads, run structural, "
                      "motion and kinematic analyses on one part or the whole assembly, and assign a motor. "
                      "Whatever you leave out is assumed, listed, and can be changed. "
                      "Click an example to run it (press <b>F1</b> for every command):")
        body.setWordWrap(True)
        v.addWidget(body)
        chips = QWidget()
        flow = FlowLayout(chips)
        for cmd in examples:
            flow.addWidget(make_chip(cmd, cmd, lambda c, f=self: (on_command(c), f.hide())))
        v.addWidget(chips)
        row = QHBoxLayout()
        row.addStretch(1)
        ok = QPushButton("Got it")
        ok.setStyleSheet("QPushButton { background:#4c9be8; color:white; border:none; border-radius:4px; "
                         "padding:4px 16px; font-weight:600; } QPushButton:hover { background:#6aaef0; }")
        ok.clicked.connect(lambda: (on_dismiss(), self.hide()))
        row.addWidget(ok)
        v.addLayout(row)
        self.chip_widget = chips
        self.setFixedWidth(540)
        self.hide()

    def place(self, win) -> None:
        self.setFixedHeight(self.layout().totalHeightForWidth(self.width()))
        self.move(max(10, (win.width() - self.width()) // 2), 90)
        self.raise_()


def install_chip_fix() -> None:
    """The 1.0 ChipBar left the old chips visible until Qt deleted them (they drew over the new ones) and let long
    labels run on. Chips are removed at once, long labels are elided (the tooltip keeps the whole command)."""
    from opencae.ui.console import ChipBar
    if getattr(ChipBar, "_fixed2", False):
        return

    def set_chips(self, items: list) -> None:
        for b in self.chips:
            b.hide()
            self.flow.removeWidget(b)
            b.setParent(None)
            b.deleteLater()
        self.chips = []
        seen: set = set()
        for it in items:
            label, command = (it, it) if isinstance(it, str) else it
            if command in seen:
                continue
            seen.add(command)
            b = make_chip(label if len(label) <= 42 else label[:40] + "…", command, self.on_click)
            b.setToolTip(command)
            self.flow.addWidget(b)
            self.chips.append(b)
        self.setVisible(bool(self.chips))
        self.updateGeometry()
        self.flow.invalidate()
    ChipBar.set_chips = set_chips
    ChipBar._fixed2 = True
