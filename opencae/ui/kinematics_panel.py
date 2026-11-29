"""Kinematics tab of Motion mode: how the mechanism moves and why.

Shows the analysis that ``run kinematics`` stores next to the motion result (``opencae.mbd.kinematics``): the
explanation in plain words, path traces drawn in the 3-D viewport (colour = speed), joint range bars, plots and the
motor check verdict. The buttons issue ``run kinematics`` / ``explain motion`` through Console 2. Nothing is computed
here except drawing what the analysis already holds.
"""
from __future__ import annotations

import logging
from pathlib import Path
from typing import Optional

import numpy as np
import pyvista as pv
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QComboBox, QHBoxLayout, QLabel, QProgressBar, QPushButton, QScrollArea, QTextBrowser,
                               QVBoxLayout, QWidget)

from opencae.ui.console2.motionhook import add_ribbon_action, on_workspace

log = logging.getLogger("opencae.console2")
KEY = "opencae.ui.kinematics_panel"
GROUP = "kin_paths"
BAR = "speed mm/s"


class KinematicsPanel(QWidget):
    def __init__(self, ws, ctl):
        super().__init__()
        self.ws, self.ctl = ws, ctl
        self.rep: Optional[dict] = None
        self.items: list = []
        outer = QVBoxLayout(self)
        outer.setContentsMargins(6, 6, 6, 6)
        row = QHBoxLayout()
        self.run_btn = QPushButton("Run kinematics")
        self.run_btn.setObjectName("primary")
        self.run_btn.setToolTip("run kinematics: paths, speeds, ranges and an explanation")
        self.explain_btn = QPushButton("Explain motion")
        self.explain_btn.setToolTip("explain motion")
        self.run_btn.clicked.connect(lambda: self.ctl.did("run kinematics"))
        self.explain_btn.clicked.connect(lambda: self.ctl.did("explain motion"))
        row.addWidget(self.run_btn)
        row.addWidget(self.explain_btn)
        row.addStretch(1)
        outer.addLayout(row)
        self.status = QLabel("")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color:#8b95a5;")
        outer.addWidget(self.status)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        inner = QWidget()
        self.body = QVBoxLayout(inner)
        self.body.setContentsMargins(0, 0, 0, 0)
        self.explanation = QTextBrowser()
        self.explanation.setObjectName("kinExplanation")
        self.explanation.setMinimumHeight(210)
        self.explanation.setMaximumHeight(340)
        self.explanation.setStyleSheet("QTextBrowser { background:#11131a; color:#c0caf5; border:1px solid #2a2e3f; }")
        self.body.addWidget(self.explanation)
        self.verdict = QLabel("")
        self.verdict.setObjectName("kinVerdict")
        self.verdict.setWordWrap(True)
        self.body.addWidget(self.verdict)
        self.ranges_box = QVBoxLayout()
        self.body.addWidget(QLabel("<b>Joint ranges</b>"))
        self.body.addLayout(self.ranges_box)
        prow = QHBoxLayout()
        prow.addWidget(QLabel("<b>Plot</b>"))
        self.plot_combo = QComboBox()
        self.plot_combo.currentIndexChanged.connect(self.draw_plot)
        prow.addWidget(self.plot_combo, 1)
        self.body.addLayout(prow)
        from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
        from matplotlib.figure import Figure
        self.fig = Figure(figsize=(4, 2.4), facecolor="#1b1e26")
        self.canvas = FigureCanvasQTAgg(self.fig)
        self.canvas.setMinimumHeight(190)
        self.body.addWidget(self.canvas)
        self.body.addStretch(1)
        scroll.setWidget(inner)
        outer.addWidget(scroll, 1)
        self.refresh()

    # ---- data
    def _dir(self, study_id: str) -> Path:
        return Path(self.ws.session.data_dir) / "results" / study_id

    def load(self, study_id: str = "") -> Optional[dict]:
        from opencae.mbd import kinematics as K
        sid = study_id or self.ws.study_id
        if not sid:
            return None
        d = self._dir(sid)
        if not K.is_fresh(d):
            return None
        return K.load(d)

    def refresh(self, rep=None) -> None:
        data = getattr(rep, "data", None) or {}
        sid = data.get("study_id", "") if data.get("command") == "run kinematics" else ""
        if sid and self.ws.project.study_by_id(sid) is not None and sid != self.ws.study_id:
            self.ws.set_study(sid)
        self.rep = self.load(sid)
        self.show_report()

    # ---- display
    def show_report(self) -> None:
        r = self.rep
        self.clear_paths()
        if r is None:
            self.status.setText("No kinematic analysis of this motion study yet. Press Run kinematics (it runs the "
                                "motion study first if needed).")
            self.explanation.setPlainText("")
            self.verdict.setText("")
            self._ranges([])
            self.plot_combo.clear()
            self.fig.clear()
            self.canvas.draw_idle()
            return
        n = sum(1 for p in r["points"] if p.get("show", True))
        self.status.setText(f"Study '{r['study']}': {n} tracked point(s), {r['duration_s']:.3g} s. "
                            "Paths are drawn in the 3-D view, coloured by speed.")
        self.explanation.setHtml("<ul>" + "".join(f"<li>{_esc(s)}</li>" for s in r["explanation"]) + "</ul>")
        self._ranges(r["joint_ranges"])
        self._verdict()
        self.draw_paths()
        from opencae.mbd import kinematics as K
        self.items = K.plot_items(r)
        self.plot_combo.blockSignals(True)
        self.plot_combo.clear()
        for it in self.items:
            self.plot_combo.addItem(it["title"].split(": ", 1)[-1])
        self.plot_combo.blockSignals(False)
        self.draw_plot()

    def _ranges(self, ranges: list) -> None:
        while self.ranges_box.count():
            w = self.ranges_box.takeAt(0).widget()
            if w is not None:
                w.hide()
                w.setParent(None)
                w.deleteLater()
        self.bars = []
        for jr in ranges:
            used = jr.get("used_pct")
            bar = QProgressBar()
            bar.setTextVisible(False)
            bar.setFixedHeight(8)
            bar.setRange(0, 100)
            bar.setValue(int(round(min(100, max(0, used or 0)))))
            unit = jr.get("unit", "")
            lim = jr.get("limit")
            lim_txt = f" of {lim[0]:g} … {lim[1]:g}" if lim else ""
            text = (f"{jr['joint']}: {jr['min']:.3g} … {jr['max']:.3g} {unit}{lim_txt}"
                    + (f" ({used:.0f} % of the range used)" if used is not None else ""))
            lab = QLabel(text)
            lab.setWordWrap(True)
            self.ranges_box.addWidget(lab)
            bar.setToolTip(text)
            self.ranges_box.addWidget(bar)
            self.bars.append(bar)

    def _verdict(self) -> None:
        ws = self.ws
        asm = ws.assembly
        if not asm.motors or ws.result is None:
            self.verdict.setText("")
            return
        from opencae.assembly.motors import MotorError, missing_ratings, motor_check
        lines = []
        for m in asm.motors:
            miss = missing_ratings(m)
            if miss:
                lines.append(f"<span style='color:#e0af68'>{_esc(m.name)}: not evaluated, missing {', '.join(miss)}.</span>")
                continue
            try:
                chk = motor_check(m, ws.result)
            except (MotorError, KeyError, ValueError) as exc:
                lines.append(f"<span style='color:#e0af68'>{_esc(m.name)}: not evaluated ({_esc(str(exc))}).</span>")
                continue
            col = "#9ece6a" if chk["ok"] else "#f7768e"
            lines.append(f"<span style='color:{col}'><b>Motor {_esc(m.name)}:</b> {_esc(chk['verdict'])}</span>")
        self.verdict.setText("<br>".join(lines))

    # ---- viewport traces
    def clear_paths(self) -> None:
        vp = self.ws.viewport
        vp.clear_group(GROUP)
        try:
            vp.plotter.remove_scalar_bar(BAR, render=False)
        except Exception:  # noqa: BLE001
            pass
        vp.plotter.render()

    def draw_paths(self) -> None:
        r, vp = self.rep, self.ws.viewport
        if r is None:
            return
        from opencae.utilities.units import get_unit_system
        k = {"mm": 1.0, "m": 1e-3, "cm": 10.0}.get(get_unit_system(self.ws.project.unit_system).length, 1.0)
        shown = [p for p in r["points"] if p.get("show", True) and not r["aliased"].get(p["id"])
                 and r["path_length_mm"].get(p["id"], 0) > 0]
        vmax = max([float(np.max(r["speed"][p["id"]])) for p in shown] + [1e-12])
        size = vp.model_size or 100.0
        first = True
        for p in shown:
            X = np.asarray(r["paths"][p["id"]], float) / k
            if len(X) < 2:
                continue
            poly = pv.lines_from_points(X)
            poly["speed mm/s"] = np.asarray(r["speed"][p["id"]], float)
            args = dict(scalars="speed mm/s", cmap="turbo", clim=[0.0, vmax], line_width=5, pickable=False,
                        show_scalar_bar=first)
            if first:
                args["scalar_bar_args"] = {"title": BAR, "vertical": False, "n_labels": 3, "title_font_size": 10,
                                     "label_font_size": 9, "position_x": 0.3, "position_y": 0.04, "width": 0.4,
                                     "height": 0.05, "fmt": "%.0f"}
            vp._add(GROUP, f"kin_path_{p['id']}", poly, **args)
            first = False
            vp._add(GROUP, f"kin_end_{p['id']}", pv.Sphere(radius=0.012 * size, center=X[-1]), color="#e5534b",
                    pickable=False)
            vp._add(GROUP, f"kin_start_{p['id']}", pv.Sphere(radius=0.009 * size, center=X[0]), color="#4cbb7f",
                    pickable=False)
        vp.plotter.render()

    def path_actor_names(self) -> list:
        return [n for n in self.ws.viewport._groups.get(GROUP, []) if n.startswith("kin_path_")]

    # ---- plot
    def draw_plot(self, *_a) -> None:
        self.fig.clear()
        i = self.plot_combo.currentIndex()
        if self.rep is None or not (0 <= i < len(self.items)):
            self.canvas.draw_idle()
            return
        it = self.items[i]
        ax = self.fig.add_subplot(111, facecolor="#1b1e26")
        for s in it["series"]:
            ax.plot(s["x"], [np.nan if v is None else v for v in s["y"]], label=s["name"], lw=1.6)
        ax.set_xlabel("time (s)", color="#c0caf5")
        ax.set_ylabel(f"{it['y']['label']} ({it['y']['unit']})", color="#c0caf5")
        ax.tick_params(colors="#c0caf5")
        for sp in ax.spines.values():
            sp.set_color("#3a414d")
        ax.grid(True, alpha=0.25)
        if len(it["series"]) > 1:
            ax.legend(fontsize=7, facecolor="#1b1e26", labelcolor="#c0caf5")
        self.fig.tight_layout()
        self.canvas.draw_idle()


def _esc(t: str) -> str:
    import html
    return html.escape(str(t))


def install(win):
    existing = getattr(win, "extensions", {}).get(KEY)
    if existing is not None:
        return existing
    ctl = getattr(win, "_console2", None) or getattr(win, "extensions", {}).get("opencae.ui.console2")
    if ctl is None:
        raise RuntimeError("the Kinematics tab needs Console 2.0 (opencae.ui.console2)")
    holder = {}

    def attach(ws) -> None:
        panel = KinematicsPanel(ws, ctl)
        ws.kinematics_panel = panel
        ws.tabs.addTab(panel, "Kinematics")
        ctl.panels.append(panel)
        holder["panel"] = panel

    def show() -> None:
        ws = win.extensions["opencae.ui.assembly"]._in_mode()
        ws.tabs.setCurrentWidget(ws.kinematics_panel)
        ws.kinematics_panel.refresh()

    on_workspace(win, attach)
    add_ribbon_action(win, "mo_kinematics", "Kinematics", "Kinematics", "solve",
                      "How the mechanism moves: paths, speeds, ranges and an explanation", show,
                      before="mo_run")
    return holder
