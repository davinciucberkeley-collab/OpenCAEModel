"""Motors tab of Motion mode: the motors of the assembly and "Assign motor…".

The dialog lets you choose the component that IS the motor (from a list, by clicking the part in the 3-D view or its
row in the assembly tree), shows the axis found from its round faces drawn in the viewport, and takes the ratings with
the evidence they come from. It never computes anything itself: it builds the engine command (shown live in the
dialog), issues it through Console 2 (the console echoes ``# did: assign motor ...``) and refreshes. Ratings left empty
are estimated from the motor's size by the engine, labelled "assumed", and listed in the Assumptions panel.
"""
from __future__ import annotations

import logging
import math
from typing import Optional

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QDialog, QFormLayout, QHBoxLayout, QLabel, QLineEdit,
                               QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from opencae.ui.console2.motionhook import add_ribbon_action, on_workspace

log = logging.getLogger("opencae.console2")
KEY = "opencae.ui.motors_panel"
AUTO = "(automatic)"
EVIDENCE = (("datasheet", "datasheet"), ("measured", "measured"), ("my own value", "user"))
FIELDS = (("stall", "Stall torque (N·m)", "stall"), ("noload", "No-load speed (rpm)", "noload"),
          ("rated", "Rated torque (N·m)", "rated"), ("gear", "Gear ratio N", "gear"),
          ("eff", "Gearbox efficiency (0-1)", "eff"), ("inertia", "Rotor inertia (kg·m²)", "inertia"))
UNITS = {"stall": "Nm", "noload": "rpm", "rated": "Nm", "gear": "", "eff": "", "inertia": ""}


def _fnum(text: str) -> Optional[float]:
    text = text.strip()
    if not text:
        return None
    return float(text)


class AssignMotorDialog(QDialog):
    """Non-modal so that a part can be clicked in the 3-D view while it is open."""

    def __init__(self, panel: "MotorsPanel"):
        super().__init__(panel.win)
        self.panel, self.ws = panel, panel.ws
        self.setObjectName("assignMotorDialog")
        self.setWindowTitle("Assign motor")
        self.setModal(False)
        self.detected: dict = {}
        v = QVBoxLayout(self)
        intro = QLabel("Choose the part that IS the motor. Its axis is read from its round faces and drawn in the "
                       "3-D view. Leave a rating empty and it is estimated from the motor's size and labelled "
                       "'assumed'.")
        intro.setWordWrap(True)
        intro.setStyleSheet("color:#8b95a5;")
        v.addWidget(intro)
        form = QFormLayout()
        row = QHBoxLayout()
        self.component = QComboBox()
        self.component.setObjectName("motorComponent")
        self.pick_btn = QPushButton("Pick in 3-D view")
        self.pick_btn.setToolTip("Then click the motor part in the viewport (or its row in the assembly tree)")
        self.pick_btn.clicked.connect(self.begin_pick)
        row.addWidget(self.component, 1)
        row.addWidget(self.pick_btn)
        form.addRow("Motor part", row)
        self.axis_label = QLabel("")
        self.axis_label.setWordWrap(True)
        self.axis_label.setObjectName("motorAxisLabel")
        form.addRow("Axis", self.axis_label)
        arow = QHBoxLayout()
        self.axis_override = QComboBox()
        self.axis_override.addItems([AUTO, "x", "y", "z"])
        self.axis_override.setToolTip("Only needed when the part has no round face")
        self.at_edit = QLineEdit()
        self.at_edit.setPlaceholderText("point on the axis x,y,z (optional)")
        arow.addWidget(self.axis_override)
        arow.addWidget(self.at_edit, 1)
        form.addRow("Set the axis myself", arow)
        self.driven = QComboBox()
        self.driven.addItem(AUTO)
        self.joint = QComboBox()
        self.joint.addItem(AUTO)
        form.addRow("Drives (body)", self.driven)
        form.addRow("About joint", self.joint)
        self.edits: dict = {}
        for key, label, _opt in FIELDS:
            e = QLineEdit()
            e.setPlaceholderText("(estimate from size)")
            e.setObjectName(f"motor_{key}")
            e.textChanged.connect(self.update_command)
            self.edits[key] = e
            form.addRow(label, e)
        self.evidence = QComboBox()
        for text, _val in EVIDENCE:
            self.evidence.addItem(text)
        self.evidence.setToolTip("Where the numbers you typed come from. Only datasheet or measured values let a "
                                 "motor check pass.")
        self.evidence.setCurrentIndex(2)          # "my own value" until the person says it is a datasheet / measured
        form.addRow("The values above are", self.evidence)
        v.addLayout(form)
        self.problem = QLabel("")
        self.problem.setStyleSheet("color:#f7768e;")
        self.problem.setWordWrap(True)
        v.addWidget(self.problem)
        self.cmd_label = QLabel("")
        self.cmd_label.setObjectName("motorCommand")
        self.cmd_label.setWordWrap(True)
        self.cmd_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.cmd_label.setStyleSheet("color:#7aa2f7; font-family:Consolas,'DejaVu Sans Mono',monospace; "
                                     "font-size:11px;")
        v.addWidget(self.cmd_label)
        btns = QHBoxLayout()
        btns.addStretch(1)
        self.cancel_btn = QPushButton("Close")
        self.ok_btn = QPushButton("Assign motor")
        self.ok_btn.setObjectName("primary")
        self.cancel_btn.clicked.connect(self.close)
        self.ok_btn.clicked.connect(self.assign)
        btns.addWidget(self.cancel_btn)
        btns.addWidget(self.ok_btn)
        v.addLayout(btns)
        self.component.currentIndexChanged.connect(self._component_changed)
        for w in (self.driven, self.joint, self.axis_override, self.evidence):
            w.currentIndexChanged.connect(self.update_command)
        self.at_edit.textChanged.connect(self.update_command)
        self.ws.selection_changed.connect(self._selected)
        self.fill()
        self.resize(520, self.sizeHint().height())

    # ---- content
    def fill(self) -> None:
        asm = self.ws.assembly
        used = {c for m in asm.motors for c in m.component_ids}
        self.component.blockSignals(True)
        cur = self.component.currentText()
        self.component.clear()
        for c in asm.components:
            if c.id not in used:
                self.component.addItem(c.name, c.id)
        if cur:
            i = self.component.findText(cur)
            if i >= 0:
                self.component.setCurrentIndex(i)
        self.component.blockSignals(False)
        for combo, names in ((self.driven, [b.name for b in asm.bodies]), (self.joint, [j.name for j in asm.joints])):
            keep = combo.currentText()
            combo.blockSignals(True)
            combo.clear()
            combo.addItem(AUTO)
            combo.addItems(names)
            i = combo.findText(keep)
            combo.setCurrentIndex(max(0, i))
            combo.blockSignals(False)
        self._component_changed()

    def set_component(self, name_or_id: str) -> bool:
        for i in range(self.component.count()):
            if name_or_id in (self.component.itemText(i), self.component.itemData(i)):
                self.component.setCurrentIndex(i)
                return True
        return False

    def _component_changed(self, *_a) -> None:
        self.detect()
        self.update_command()

    def detect(self) -> dict:
        """Find the motor axis of the chosen part and draw it in the viewport."""
        cid = self.component.currentData()
        self.detected = {}
        vp = self.ws.viewport
        vp.clear_group("motor_axis")
        if not cid:
            self.axis_label.setText("No part left to make a motor.")
            vp.plotter.render()
            return {}
        try:
            from opencae.assembly.motors import detect_motor_axis
            self.detected = detect_motor_axis(self.ws.session, cid)
        except Exception as exc:  # noqa: BLE001 - shown, never hidden
            self.detected = {"axis": None, "confidence": 0.0, "why": f"The axis could not be read: {exc}"}
        d = self.detected
        if d.get("axis") is not None and d.get("confidence", 0) > 0:
            a, o = d["axis"], d["origin"]
            self.axis_label.setText(
                f"found from the round faces: direction ({a[0]:.3g}, {a[1]:.3g}, {a[2]:.3g}) through "
                f"({o[0]:.4g}, {o[1]:.4g}, {o[2]:.4g}), radius {d.get('radius_mm', 0):.3g}, "
                f"confidence {100 * d['confidence']:.0f} %")
            self.draw_axis(o, a, d.get("radius_mm") or 0.0)
        else:
            self.axis_label.setText(d.get("why") or "No axis found: give it below (x, y or z and a point on it).")
        return d

    def draw_axis(self, origin, axis, radius: float = 0.0) -> None:
        from opencae.ui.assembly.workspace import arrow_mesh
        vp = self.ws.viewport
        vp.clear_group("motor_axis")
        axis = np.asarray(axis, float)
        axis = axis / (np.linalg.norm(axis) or 1.0)
        L = max(2.6 * radius, 0.3 * (vp.model_size or 100.0))
        o = np.asarray(origin, float) - 0.5 * L * axis
        vp._add("motor_axis", "motor_axis_arrow", arrow_mesh(o, axis, L), color="#ff9e64", pickable=False)
        vp.plotter.render()

    # ---- picking
    def begin_pick(self) -> None:
        self.ws.begin_pick("body", self.on_pick)

    def on_pick(self, pick) -> None:
        """A part was clicked in the viewport."""
        c = next((c for c in self.ws.assembly.components if c.body_id == getattr(pick, "body", None)), None)
        self.ws.end_pick()
        if c is not None:
            self.set_component(c.id)
        self.raise_()

    def _selected(self, kind: str, ident: str) -> None:
        if not self.isVisible():
            return
        asm = self.ws.assembly
        if kind == "component":
            self.set_component(ident)
        elif kind == "body":
            rb = asm.body(ident)
            if rb is not None and rb.component_ids:
                for cid in rb.component_ids:
                    if self.set_component(cid):
                        break

    # ---- the command
    def values(self) -> dict:
        out = {}
        for key, e in self.edits.items():
            v = _fnum(e.text())
            if v is not None:
                out[key] = v
        return out

    def command(self) -> str:
        name = self.component.currentText()
        parts = ["assign motor", name]
        if self.driven.currentText() != AUTO:
            parts += ["drives", self.driven.currentText()]
        if self.joint.currentText() != AUTO:
            parts += ["about", self.joint.currentText()]
        given = self.values()
        for key, _label, opt in FIELDS:
            if key in given:
                parts.append(f"{opt}={given[key]:g}{UNITS[key]}")
        if self.axis_override.currentText() != AUTO:
            parts.append(f"axis={self.axis_override.currentText()}")
        if self.at_edit.text().strip():
            parts.append(f"at={self.at_edit.text().strip().replace(' ', '')}")
        if given:
            parts.append("status=" + dict(EVIDENCE)[self.evidence.currentText()])
        return " ".join(parts)

    def check(self) -> str:
        """The first problem with what is typed ('' when it can be assigned)."""
        if not self.component.count():
            return "There is no part left to make a motor."
        try:
            v = self.values()
        except ValueError:
            return "Ratings must be plain numbers (for example 0.012 or 1.5e-7)."
        for k in ("stall", "noload", "rated", "inertia"):
            if k in v and v[k] <= 0:
                return f"{k} must be above zero."
        if "gear" in v and v["gear"] < 1.0 / 1e6:
            return "The gear ratio must be above zero."
        if "eff" in v and not 0 < v["eff"] <= 1:
            return "The efficiency must be between 0 and 1."
        if self.axis_override.currentText() == AUTO and not self.detected.get("axis"):
            return "This part has no round face: choose the axis x, y or z (and a point on it)."
        if self.at_edit.text().strip():
            try:
                pts = [float(x) for x in self.at_edit.text().replace(" ", "").split(",")]
                if len(pts) != 3:
                    raise ValueError
            except ValueError:
                return "The point on the axis is three numbers: x,y,z."
        return ""

    def update_command(self, *_a) -> None:
        msg = self.check()
        self.problem.setText(msg)
        self.ok_btn.setEnabled(not msg)
        if self.axis_override.currentText() != AUTO or self.detected.get("axis") is None:
            self._draw_manual()
        self.cmd_label.setText(("Command: " + self.command()) if not msg or self.component.count() else "")

    def _draw_manual(self) -> None:
        ax = self.axis_override.currentText()
        if ax == AUTO:
            return
        try:
            at = [float(x) for x in self.at_edit.text().replace(" ", "").split(",")]
            if len(at) != 3:
                raise ValueError
        except ValueError:
            at = list(self.detected.get("origin") or [0.0, 0.0, 0.0])
        self.draw_axis(at, {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[ax])

    def assign(self) -> Optional[object]:
        if self.check():
            return None
        line = self.command()
        rep = self.panel.ctl.did(line)
        self.panel.refresh(rep)
        if rep is not None and rep.kind in ("ok", "info"):
            self.close()
        else:
            self.fill()
        return rep

    def closeEvent(self, ev) -> None:  # noqa: N802
        try:
            self.ws.end_pick()
            self.ws.viewport.clear_group("motor_axis")
            self.ws.viewport.plotter.render()
            self.ws.selection_changed.disconnect(self._selected)
        except Exception:  # noqa: BLE001
            pass
        super().closeEvent(ev)


class MotorsPanel(QWidget):
    COLUMNS = ("Motor", "Drives", "Joint", "Stall N·m", "No-load rpm", "Evidence")

    def __init__(self, ws, ctl):
        super().__init__()
        self.ws, self.ctl, self.win = ws, ctl, ws.mw
        self.dialog: Optional[AssignMotorDialog] = None
        v = QVBoxLayout(self)
        v.setContentsMargins(6, 6, 6, 6)
        self.help = QLabel("A motor is a part of your CAD that turns a joint. Assigning it finds its axis, mounts "
                           "it on the body it touches and lets the motion study check whether it is strong enough.")
        self.help.setWordWrap(True)
        self.help.setStyleSheet("color:#8b95a5;")
        v.addWidget(self.help)
        self.table = QTableWidget(0, len(self.COLUMNS))
        self.table.setObjectName("motorsTable")
        self.table.setHorizontalHeaderLabels(list(self.COLUMNS))
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.itemSelectionChanged.connect(self._selection)
        v.addWidget(self.table, 1)
        self.detail = QLabel("")
        self.detail.setWordWrap(True)
        self.detail.setObjectName("motorDetail")
        v.addWidget(self.detail)
        row = QHBoxLayout()
        self.assign_btn = QPushButton("Assign motor…")
        self.assign_btn.setObjectName("primary")
        self.assign_btn.setToolTip("Make a part the motor: assign motor <part> ...")
        self.check_btn = QPushButton("Check motor")
        self.check_btn.setToolTip("Is it strong enough for the last motion run? check motor <name>")
        self.info_btn = QPushButton("Details")
        self.info_btn.setToolTip("motor info <name>")
        self.remove_btn = QPushButton("Remove")
        self.remove_btn.setToolTip("remove motor <name>")
        self.assign_btn.clicked.connect(lambda: self.open_dialog())
        self.check_btn.clicked.connect(lambda: self.act("check motor"))
        self.info_btn.clicked.connect(lambda: self.act("motor info"))
        self.remove_btn.clicked.connect(lambda: self.act("remove motor"))
        for b in (self.assign_btn, self.check_btn, self.info_btn, self.remove_btn):
            row.addWidget(b)
        v.addLayout(row)
        self.motors: list = []
        self.refresh()

    def refresh(self, rep=None) -> None:
        asm = self.ws.assembly
        self.motors = list(asm.motors)
        t = self.table
        t.setRowCount(len(self.motors))
        sel = self.selected()
        for r, m in enumerate(self.motors):
            ev = sorted({str(m.values_status.get(k, "")) for k in ("stall_torque_Nm", "no_load_speed_rpm")} - {""})
            joint = asm.joint(m.joint)
            rb = asm.body(m.rotor_body)
            cells = (m.name, rb.name if rb else m.rotor_body, joint.name if joint else m.joint,
                     "" if m.stall_torque_Nm is None else f"{m.stall_torque_Nm:.4g}",
                     "" if m.no_load_speed_rpm is None else f"{m.no_load_speed_rpm:.4g}", " / ".join(ev) or "missing")
            for c, text in enumerate(cells):
                t.setItem(r, c, QTableWidgetItem(text))
        t.resizeColumnsToContents()
        if sel is not None:
            for r, m in enumerate(self.motors):
                if m.id == sel.id:
                    t.selectRow(r)
        if not self.motors:
            self.detail.setText("No motor yet. Press Assign motor… or type: assign motor <part>.")
        if rep is not None and (rep.data or {}).get("command") == "check motor":
            self.detail.setText(rep.text)
        if self.dialog is not None and self.dialog.isVisible():
            self.dialog.fill()
        self._selection()

    def selected(self):
        rows = self.table.selectionModel().selectedRows() if self.table.selectionModel() else []
        return self.motors[rows[0].row()] if rows and rows[0].row() < len(self.motors) else None

    def _selection(self) -> None:
        m = self.selected()
        for b in (self.check_btn, self.info_btn, self.remove_btn):
            b.setEnabled(m is not None)
        if m is not None:
            ev = ", ".join(f"{k.split('_')[0]}: {v}" for k, v in sorted(m.values_status.items()) if v)
            self.detail.setText(f"{m.name}: evidence of the ratings - {ev or 'none recorded'}.")

    def act(self, verb: str) -> None:
        m = self.selected()
        if m is None:
            return
        rep = self.ctl.did(f"{verb} {m.name}")
        self.refresh(rep)

    def open_dialog(self, component: str = "") -> AssignMotorDialog:
        if self.dialog is None or not self.dialog.isVisible():
            self.dialog = AssignMotorDialog(self)
        self.dialog.fill()
        if component:
            self.dialog.set_component(component)
        self.dialog.show()
        self.dialog.raise_()
        return self.dialog


def install(win):
    existing = getattr(win, "extensions", {}).get(KEY)
    if existing is not None:
        return existing
    ctl = getattr(win, "_console2", None) or getattr(win, "extensions", {}).get("opencae.ui.console2")
    if ctl is None:
        raise RuntimeError("the Motors panel needs Console 2.0 (opencae.ui.console2)")
    holder = {}

    def attach(ws) -> None:
        panel = MotorsPanel(ws, ctl)
        ws.motors_panel = panel
        ws.tabs.insertTab(1, panel, "Motors")
        ctl.panels.append(panel)
        holder["panel"] = panel

    def assign() -> None:
        ext = win.extensions["opencae.ui.assembly"]
        ws = ext._in_mode()
        panel = getattr(ws, "motors_panel", None)
        if panel is not None:
            ws.tabs.setCurrentWidget(panel)
            panel.open_dialog()

    on_workspace(win, attach)
    add_ribbon_action(win, "mo_assign_motor", "Assign motor…", "Assign motor", "animate",
                      "Make a part of your CAD the motor: finds its axis and checks it against the motion",
                      assign, before="mo_settings")
    return holder
