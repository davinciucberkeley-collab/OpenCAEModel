"""Assumptions dock: every value the engine assumed because it was not given (id, what, value, why, status).

*Change* opens a small editor and issues ``change assumption A3 to <value>``; *Confirm* issues ``confirm assumption
A3``. Both go through the engine and are echoed in the console as ``# did: ...``. The list refreshes after every
command. ``install(main_window)`` is called by ``opencae.ui.console2``.
"""
from __future__ import annotations

from typing import Optional

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (QAbstractItemView, QDialog, QDialogButtonBox, QDockWidget, QHBoxLayout, QLabel,
                               QLineEdit, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

KEY = "opencae.ui.assumptions_panel"
COLUMNS = ("id", "what", "value", "why", "status")
STATUS_COLOR = {"assumed": "#e0af68", "confirmed": "#9ece6a", "overridden": "#7f849c"}


def ask_new_value(parent, a) -> Optional[str]:
    """The small editor of one assumption. Returns the new value as text, or None when cancelled."""
    dlg = ChangeDialog(parent, a)
    return dlg.value() if dlg.exec() == QDialog.Accepted else None


class ChangeDialog(QDialog):
    def __init__(self, parent, a):
        super().__init__(parent)
        self.setWindowTitle(f"Change assumption {a.id}")
        self.setObjectName("changeAssumption")
        v = QVBoxLayout(self)
        what = f"{a.topic} of {a.target}" if a.target else a.topic
        cur = f"{a.value}{(' ' + a.unit) if a.unit else ''}"
        head = QLabel(f"<b>{what}</b><br>now: {cur}<br><span style='color:#8b95a5;'>why it was assumed: "
                      f"{a.reason or 'no reason recorded'}</span>")
        head.setWordWrap(True)
        v.addWidget(head)
        self.edit = QLineEdit(str(a.value))
        self.edit.setPlaceholderText("new value, in the same words you would use in the command")
        v.addWidget(QLabel("New value:"))
        v.addWidget(self.edit)
        self.cmd = QLabel("")
        self.cmd.setStyleSheet("color:#7f849c; font-family:monospace; font-size:11px;")
        v.addWidget(self.cmd)
        self._id = a.id
        self.edit.textChanged.connect(self._preview)
        self._preview()
        box = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        box.accepted.connect(self.accept)
        box.rejected.connect(self.reject)
        v.addWidget(box)
        self.edit.setFocus()
        self.edit.selectAll()

    def _preview(self) -> None:
        self.cmd.setText(f"change assumption {self._id} to {self.edit.text().strip()}")

    def value(self) -> str:
        return self.edit.text().strip()


class AssumptionsPanel(QWidget):
    def __init__(self, win, ctl):
        super().__init__()
        self.win, self.ctl = win, ctl
        self.dock: Optional[QDockWidget] = None
        v = QVBoxLayout(self)
        v.setContentsMargins(4, 4, 4, 4)
        self.summary = QLabel("")
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet("color:#8b95a5;")
        v.addWidget(self.summary)
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setObjectName("assumptionsTable")
        self.table.setHorizontalHeaderLabels([c.capitalize() for c in COLUMNS])
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.setWordWrap(True)
        self.table.horizontalHeader().setStretchLastSection(False)
        self.table.horizontalHeader().setSectionResizeMode(3, self.table.horizontalHeader().ResizeMode.Stretch)
        self.table.setAlternatingRowColors(True)
        self.table.itemSelectionChanged.connect(self._buttons)
        self.table.itemDoubleClicked.connect(lambda _i: self.change())
        v.addWidget(self.table, 1)
        row = QHBoxLayout()
        self.change_btn = QPushButton("Change…")
        self.change_btn.setToolTip("Replace the assumed value with yours: change assumption <id> to <value>")
        self.confirm_btn = QPushButton("Confirm")
        self.confirm_btn.setToolTip("Accept it as your own decision: confirm assumption <id>")
        self.confirm_all_btn = QPushButton("Confirm all")
        self.confirm_all_btn.setToolTip("confirm assumption all")
        self.change_btn.clicked.connect(lambda: self.change())
        self.confirm_btn.clicked.connect(lambda: self.confirm())
        self.confirm_all_btn.clicked.connect(lambda: self.ctl.did("confirm assumption all"))
        for b in (self.change_btn, self.confirm_btn, self.confirm_all_btn):
            row.addWidget(b)
        row.addStretch(1)
        v.addLayout(row)
        self.items: list = []
        self.refresh()

    # ---- content
    def refresh(self, rep=None) -> None:
        self.items = list(self.ctl.engine.ledger.items)
        sel = self.selected_id()
        t = self.table
        t.setRowCount(len(self.items))
        for r, a in enumerate(self.items):
            val = f"{a.value:g}" if isinstance(a.value, float) else str(a.value)
            cells = (a.id, f"{a.topic} of {a.target}" if a.target else a.topic,
                     val + (f" {a.unit}" if a.unit else ""), a.reason, a.status)
            for c, text in enumerate(cells):
                it = QTableWidgetItem(text)
                it.setToolTip(f"needed by: {a.command}" if a.command else text)
                if c == 4:
                    it.setForeground(QColor(STATUS_COLOR.get(a.status, "#c0caf5")))
                t.setItem(r, c, it)
        t.resizeColumnsToContents()
        t.horizontalHeader().setSectionResizeMode(3, t.horizontalHeader().ResizeMode.Stretch)
        for r, a in enumerate(self.items):
            if a.id == sel:
                t.selectRow(r)
        live = [a for a in self.items if a.status == "assumed"]
        mode = self.ctl.engine.assume_mode
        self.summary.setText(
            ("Nothing has been assumed." if not self.items else
             f"{len(live)} of {len(self.items)} still assumed: results that use them are labelled conditional.")
            + f"  Mode: {mode}.")
        if self.dock is not None:
            self.dock.setWindowTitle(f"Assumptions ({len(live)})" if live else "Assumptions")
        self._buttons()

    def selected_id(self) -> str:
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        if rows and rows[0].row() < len(self.items):
            return self.items[rows[0].row()].id
        return ""

    def _buttons(self) -> None:
        aid = self.selected_id()
        a = next((x for x in self.items if x.id == aid), None)
        self.change_btn.setEnabled(a is not None and a.status != "overridden")
        self.confirm_btn.setEnabled(a is not None and a.status == "assumed")
        self.confirm_all_btn.setEnabled(any(x.status == "assumed" for x in self.items))

    # ---- actions
    def change(self, aid: str = "", value: Optional[str] = None) -> None:
        """Change one assumption. Without ``value`` the small editor opens."""
        aid = aid or self.selected_id()
        a = next((x for x in self.items if x.id == aid), None)
        if a is None:
            return
        if value is None:
            value = ask_new_value(self.win, a)
        if value:
            self.ctl.did(f"change assumption {a.id} to {value}")

    def confirm(self, aid: str = "") -> None:
        aid = aid or self.selected_id()
        if aid:
            self.ctl.did(f"confirm assumption {aid}")

    def show_dock(self) -> None:
        if self.dock is not None:
            self.dock.show()
            self.dock.raise_()


def install(win):
    existing = getattr(win, "extensions", {}).get(KEY)
    if existing is not None:
        return existing
    ctl = getattr(win, "_console2", None) or getattr(win, "extensions", {}).get("opencae.ui.console2")
    if ctl is None:
        raise RuntimeError("the Assumptions panel needs Console 2.0 (opencae.ui.console2)")
    panel = AssumptionsPanel(win, ctl)
    dock = QDockWidget("Assumptions", win)
    dock.setObjectName("assumptionsDock")
    dock.setWidget(panel)
    dock.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable | QDockWidget.DockWidgetClosable)
    dock.setToolTip("What was assumed because you did not give it")
    win.addDockWidget(Qt.RightDockWidgetArea, dock)
    props = getattr(win, "props_dock", None)
    if props is not None:
        try:
            win.tabifyDockWidget(props, dock)
            props.raise_()
        except Exception:  # noqa: BLE001
            pass
    panel.dock = dock
    for a in win.menuBar().actions():
        if a.text().replace("&", "") == "View" and a.menu() is not None:
            act = dock.toggleViewAction()
            act.setText("Assumptions")
            a.menu().addAction(act)
            break
    ctl.panels.append(panel)
    ctl.assumptions_panel = panel
    panel.refresh()
    return panel
