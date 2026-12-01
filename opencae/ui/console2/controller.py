"""Console 2.0: the command engine behind the 1.0 console dock.

``Console2`` takes over the input and the output of the 1.0 console (``opencae.ui.console.Console``): every typed
line, chip, choice and button action goes to ``Engine.execute``; a line the engine does not know falls back to the
1.0 grammar (and Python mode, the history file and the Ctrl+K palette stay as they were). What it adds:

* ghost text and a one-line hint with the syntax of the command the words match so far (``hints.py``);
* an autocomplete popup from ``Engine.complete`` (commands first, then components, materials, joints ...);
* replies with tables, the assumptions a command made (with *change* / *confirm* links), next-step chips, questions
  answered by clicking a choice, and the Auto / Ask / Off assumption switch;
* heavy commands as jobs of the Progress Monitor (``runner.GuiRunner``): the reply arrives when the job ends;
* a multi-line paste is a script (it waits for a running job before the next line, stops at the first error);
* ``did(line)``: panels run what a button does through the engine and the console echoes ``# did: <command>``.
"""
from __future__ import annotations

import html
import logging
import os
import sys
from typing import Callable, Optional

from PySide6.QtCore import QObject, QSettings, Qt, QTimer, QUrl
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QSizePolicy

from opencae.engine import core
from opencae.engine.core import REGISTRY, Reply
from opencae.ui.console2 import hints
from opencae.ui.console2.render import reply_html
from opencae.ui.console2.runner import GuiRunner
from opencae.ui.console2.widgets import AssumeSwitch, GhostLabel, PopupList, WelcomeCard, install_chip_fix

log = logging.getLogger("opencae.console2")

SETTINGS_ORG = "OpenCAE Studio 2"
WELCOME_KEY = "welcome_2_0_dismissed"
WELCOME_EXAMPLES = ["open gripper_motor", "assign material aluminium to palm", "run kinematics", "help"]
PLACEHOLDER = "Type a command, e.g. assign material aluminium to palm  (Tab completes, F1 lists every command)"
IDLE_HINT = "Type a command. Tab or the arrow keys complete it, F1 lists every command. Missing inputs are assumed and listed."
# commands that only read: no refresh of the model views, allowed while a job runs
READ_ONLY = {"help", "examples", "list", "info", "assumptions", "motors", "motor info", "joints", "loads", "materials",
             "mesh info", "results", "report", "export csv", "explain motion", "path of", "plot", "distance between",
             "check motor", "get", "history", "status", "stop", "motion loads", "show"}


def choice_label(choice: str, choices: list) -> str:
    """Short label for an answer button: the words that differ between the choices ("run structural on Palm" ->
    "Palm"; "... on assembly" -> "Whole assembly"). The button still runs the whole command."""
    split = [c.split() for c in choices]
    n = 0
    if len(split) > 1:
        while all(len(w) > n for w in split) and len({tuple(w[n:n + 1]) for w in split}) == 1:
            n += 1
    words = choice.split()[n:]
    if words and words[0].lower() == "on":
        words = words[1:]
    label = " ".join(words).strip('"') or choice
    return "Whole assembly" if label.lower() in ("assembly", "the assembly", "all") else label


class Console2(QObject):
    def __init__(self, win, console):
        super().__init__(win)
        from opencae.engine.engine import Engine
        self.win, self.console = win, console
        install_chip_fix()
        self.runner = GuiRunner(win)
        self.engine = Engine(session=win.session, assume="auto", runner=self.runner)
        self.engine.listeners.append(self._on_event)
        self.last_reply: Optional[Reply] = None
        self.panels: list = []
        self._queue: list = []
        self._resetting = False
        self.welcome: Optional[WelcomeCard] = None
        self.assumptions_panel = None
        self._patch_console()
        self.sync_mode()

    # =========================================================================================== wiring
    def _patch_console(self) -> None:
        c = self.console
        self._orig = {n: getattr(c, n) for n in ("_command", "run_block", "_link")}
        c._command = self.route
        c.run_block = self.run_block
        c.suggestions = self.suggestions
        c.accept_suggestion = self.accept_suggestion
        c._refresh_popup = self._refresh_popup
        c.hide_popup = self.hide_popup
        c.engine = self.engine
        c.console2 = self
        c.output.anchorClicked.disconnect()
        c.output.anchorClicked.connect(self._link)
        # a window-sized suggestion popup instead of the 1.0 list that is clipped by the dock
        c.popup.hide()
        c.popup.deleteLater()
        self.popup = PopupList(c)
        self.popup.itemClicked.connect(lambda it: self.accept_suggestion(it.text()))
        c.popup = self.popup
        c.input.textEdited.disconnect()
        c.input.textEdited.connect(self._refresh_popup)
        c.input.setPlaceholderText(PLACEHOLDER)
        c.input.installEventFilter(self)
        c.chips.on_click = self.chip_clicked
        # ghost text, hint line, assume switch, assumptions badge
        self.ghost = GhostLabel(c.input)
        c.input.textChanged.connect(self.update_hint)
        c.input.cursorPositionChanged.connect(lambda *_: self.update_hint(c.input.text()))
        lay = c.layout()
        row_idx = next((i for i in range(lay.count()) if lay.itemAt(i).layout() is not None
                        and lay.itemAt(i).layout().indexOf(c.input) >= 0), 2)
        row = lay.itemAt(row_idx).layout()
        self.switch = AssumeSwitch(self.set_assume_mode)
        row.insertWidget(row.indexOf(c.commands_btn), self.switch)
        hint_row = QHBoxLayout()
        hint_row.setContentsMargins(2, 0, 2, 0)
        self.hint_label = QLabel(IDLE_HINT)
        self.hint_label.setObjectName("consoleHint")
        self.hint_label.setStyleSheet("color:#7f849c; font-size:11px;")
        self.hint_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.hint_label.setTextFormat(Qt.PlainText)
        self.badge = QPushButton("")
        self.badge.setObjectName("assumptionBadge")
        self.badge.setFlat(True)
        self.badge.setCursor(Qt.PointingHandCursor)
        self.badge.setStyleSheet("QPushButton { color:#e0af68; font-size:11px; border:none; padding:0 4px; } "
                                 "QPushButton:hover { color:white; }")
        self.badge.setToolTip("Values that were assumed because you did not give them. Click to review them.")
        self.badge.clicked.connect(self.show_assumptions)
        self.badge.hide()
        hint_row.addWidget(self.hint_label, 1)
        hint_row.addWidget(self.badge)
        lay.insertLayout(row_idx + 1, hint_row)
        c.set_chips(["help", "open gripper_motor", "examples", "assumptions"])
        c.say("Console 2.0: commands understand plain words; whatever you leave out is assumed and listed (switch "
              "Auto / Ask / Off next to the input).", "dim")
        pal = getattr(c, "palette", None)
        if pal is not None:
            self._orig["entries"] = pal.entries
            pal.entries = self.palette_entries

    def eventFilter(self, obj, ev):  # noqa: N802
        if obj is self.console.input and ev.type() == ev.Type.FocusOut:
            QTimer.singleShot(200, lambda: None if self.console.input.hasFocus() else self.hide_popup())
        return False

    # =========================================================================================== running
    @property
    def drone_mode(self) -> bool:
        return getattr(self.win, "mode", "") == "drone"

    def _grammar_knows(self, line: str) -> bool:
        try:
            from opencae.ui.commands import grammar as G
            return G.parse(line, self.console._context(fresh=True)).verb not in ("unknown", "empty")
        except Exception:  # noqa: BLE001 - the 1.0 grammar must never break a line
            return False

    _LEGACY_VERBS = {"iterate", "compare", "checks", "clean", "setup", "doctor", "params", "example", "mode", "python"}
    _DRONE_SECTIONS = {"propulsion", "environment", "aero", "materials", "mass", "analyses", "geometry", "roles",
                       "structure", "flight", "control", "requirements", "payload", "battery"}

    def _legacy_first(self, s: str) -> bool:
        """Lines the 1.0 console owns: anything while a drone project is open or Drone mode is shown, drone
        parameter paths (propulsion.battery.cells), the 1.0-only verbs, and `open <drone project>`."""
        import re
        if self.drone_mode:
            return True
        try:
            if getattr(self.console._context(fresh=True), "drone", False):
                return True
        except Exception:  # noqa: BLE001
            pass
        words = s.split()
        first = words[0].lower() if words else ""
        if first in self._LEGACY_VERBS:
            return True
        for w in words[1:]:
            m = re.match(r"^([a-z_]+)\.[a-z_0-9.]+=?", w.lower())
            if m and m.group(1) in self._DRONE_SECTIONS:
                return True
        if first == "show" and len(words) >= 2 and words[1].lower() in ("table", "plot", "playback", "hub", "dashboard"):
            return True                      # the 1.0 views of a parameter study and the motion playback
        if first == "select" and len(words) == 2 and words[1].lower() in ("none", "nothing", "clear"):
            return True
        if first in ("stop", "cancel") and not self.runner.busy():
            return True                      # a 1.0 job (iterate, Studio run button) is what is running
        if first == "open" and len(words) > 1:
            if words[1].lower() in ("results", "dashboard", "hub", "report", "playback", "website"):
                return True
            arg = " ".join(words[1:]).strip('"')
            if ("/" in arg or "\\" in arg) and not __import__("pathlib").Path(arg).suffix:
                return True                  # a folder: the 1.0 drone-project opener
            return self._is_drone_project(" ".join(words[1:]))
        return False

    def _needs_load_form(self, words: list) -> bool:
        """A structural/thermal run of one component that has no load yet: the 1.0 console's inline form asks for
        the load (with sensible fields) before anything runs, which is friendlier than a bare question."""
        try:
            from opencae.engine import resolve as R
            tail = words[3:] if len(words) > 3 and words[2].lower() == "on" else []
            if not tail:
                return False
            ts = R.resolve_targets(self.win.session, " ".join(tail), ("component",))
            if len(ts) != 1:
                return False
            kind = words[1].lower()
            for st in self.win.session.project.studies:
                if st.analysis.analysis_type != kind or ts[0].id not in (st.analysis_body_ids() or [ts[0].id]):
                    continue
                if [x for x in st.loads if not getattr(x, "suppressed", False)]:
                    return False
            return True
        except Exception:  # noqa: BLE001 - any doubt: the engine handles it
            return False

    @staticmethod
    def _is_drone_project(name: str) -> bool:
        from pathlib import Path
        import opencae
        n = name.strip().strip('"')
        p = Path(n)
        if p.is_dir() and (p / "drone.json").is_file():
            return True
        roots = [Path(opencae.__file__).parent / "examples" / "drones", opencae.home() / "projects"]
        return any((r / n / "drone.json").is_file() for r in roots if r.is_dir())

    def route(self, line: str) -> None:
        """Replaces ``Console._command``: the engine first, the 1.0 grammar for what the engine does not know."""
        s = line.strip()
        if not s:
            return
        if s.startswith("#"):
            self.console.say(s, "dim")
            return
        if self.console.python_mode or s.startswith(">>>"):
            return self._orig["_command"](s)
        if " --" in s or (self._legacy_first(s) and self._grammar_knows(s)):
            return self._orig["_command"](s)
        if s.lower() in ("help", "?"):
            self._orig["_command"](s)       # the 1.0 list (drone, parameters, iterate ...) and the Help window
            self.console.say("Studio 2.0 commands (assign material, assign motor, run ... on assembly, kinematics, "
                             "assumptions ...): press F1 or type help <command>, e.g. help assign motor.", "dim")
            return
        cmd = core.match_command(s)[0]
        if cmd is None:
            # the engine's own correction ("selct" -> "select") when it has one; otherwise the 1.0 console, which
            # also knows its own words (clear, iterate ...) and offers "Did you mean" chips for the rest
            if self._grammar_knows(s) or not core.correct(s):
                return self._orig["_command"](s)
            return self.present(self.engine.execute(s))
        if cmd.name == "help" and not s.lower().split(None, 1)[1:]:
            return self.show_help()
        if self.runner.busy() and cmd.name not in READ_ONLY:
            j = self.runner.running()[0]
            seq = ""
            try:
                rid = self.runner.registry_ids.get(j.id)
                reg = getattr(self.win.extensions.get("opencae.ui.jobs"), "reg", None)
                rj = next((x for x in reg.jobs() if x.id == rid), None) if reg is not None and rid else None
                seq = f" — see job #{rj.seq}" if rj is not None else ""
            except Exception:  # noqa: BLE001
                pass
            self.console.say(f"Already running{seq}: '{j.title}' owns the model, so '{cmd.name}' waits until it "
                             "ends. Type status to see it, or stop to cancel it.", "warn")
            self.console.set_chips(["status", "stop"])
            return
        self.dispatch(s)

    def dispatch(self, line: str) -> Reply:
        """Run one line through the engine and show the reply (no echo of the line itself)."""
        rep = self.engine.execute(line)
        self.present(rep)
        return rep

    def did(self, line: str) -> Reply:
        """A button did this: echo ``# did: <command>`` so clicks teach commands, then run it the same way."""
        self.console.say(f"# did: {line}", "dim")
        if self.runner.busy() and (core.match_command(line)[0] or core.Command("", [], "", [], "", None)).name \
                not in READ_ONLY:
            self.console.say("A run is still going; wait for it (or type stop) before changing the model.", "warn")
            return Reply("A run is still going.", "warn")
        return self.dispatch(line)

    run_did = did

    def present(self, rep: Reply) -> None:
        self.last_reply = rep
        c = self.console
        if rep.kind == "question" and rep.choices:
            c.ask(rep.text, [(choice_label(ch, rep.choices), ch) for ch in rep.choices], self.route)
        elif rep.kind == "question":
            c.say(rep.text, "warn")
            c.set_chips(rep.chips)
        else:
            link = ""
            if rep.job:
                link = self.runner.registry_ids.get(rep.job.get("id"), "")
                rj = self._registry_job(link)
                if rj is not None and rep.kind != "running":
                    if f"job #{rj.seq}" not in rep.text:
                        rep.text = f"{rep.text} (job #{rj.seq})"
                    if (rj.outputs or {}).get("opener") and "open results" not in rep.chips:
                        rep.chips = ["open results"] + list(rep.chips)
            body = reply_html(rep, link)
            if body:
                c.output.append(body)
                c._scroll()
            c.set_chips(rep.chips)
        self._after_reply(rep)

    def _after_reply(self, rep: Reply) -> None:
        self.sync_mode()
        self.refresh_panels(rep)

    def refresh_panels(self, rep: Optional[Reply] = None) -> None:
        for p in list(self.panels):
            try:
                p.refresh(rep) if _takes_reply(p) else p.refresh()
            except Exception:  # noqa: BLE001 - one broken panel never stops the console
                log.exception("panel refresh failed")
        n = sum(1 for a in self.engine.ledger.items if a.status == "assumed")
        self.badge.setText(f"{n} assumed - review" if n else "")
        self.badge.setVisible(bool(n))

    # ---- engine events
    def _on_event(self, event: str, payload) -> None:
        try:
            if event == "reply":                       # the end of a background job
                self.present(payload)
                self._refresh_gui("run")
                if payload.kind in ("err", "question"):
                    self._queue = []
                else:
                    self._pump()
            elif event == "executed":
                name = (payload["reply"].data or {}).get("command", "")
                self._refresh_gui(name, payload["reply"])
            elif event == "changed" and payload == "project":
                self._reset_window()
            elif event == "view":
                self._show_view(payload)
            elif event == "selection":
                self._sync_selection(payload or [])
            elif event == "open_file" and payload:
                from PySide6.QtCore import QUrl
                from PySide6.QtGui import QDesktopServices
                QDesktopServices.openUrl(QUrl.fromLocalFile(str(payload)))
        except Exception:  # noqa: BLE001
            log.exception("console2 event %s failed", event)

    def _registry_job(self, rid):
        try:
            reg = getattr(self.win.extensions.get("opencae.ui.jobs"), "reg", None)
            return next((x for x in reg.jobs() if x.id == rid), None) if reg is not None and rid else None
        except Exception:  # noqa: BLE001
            return None

    def _sync_selection(self, ids: list) -> None:
        """`select ...` typed in the console selects in the window exactly like a click (tree, viewport, properties)."""
        from opencae.ui.viewport import Pick
        win = self.win
        bodies = getattr(win.session, "bodies", {})
        ids = [i for i in ids if i in bodies]
        acts = getattr(self.console, "actions", None)
        if len(ids) == 1 and acts is not None and hasattr(acts, "select_entity"):
            from opencae.ui.commands.grammar import Entity
            acts.select_entity(Entity(bodies[ids[0]].name, "component", ids[0], {"geometry": ids[0]}))
        else:
            win._select([Pick("body", g) for g in ids])

    def _reset_window(self) -> None:
        """The engine opened or created a project: bring the window in line with it."""
        self._resetting = True
        try:
            self.win._reset_after_load()
            try:
                self.win._select([])          # a newly opened project starts with nothing selected
            except Exception:  # noqa: BLE001
                pass
            self._sync_motion(fit=True)
        finally:
            self._resetting = False

    def _refresh_gui(self, name: str, rep: Optional[Reply] = None) -> None:
        if name in READ_ONLY or (rep is not None and rep.kind in ("err", "question")):
            return
        if not self._resetting and name not in ("open", "new"):
            if name == "save":
                self.win.dirty = False
            elif name:
                self.win.dirty = True
            self.win.refresh_all()
        self._sync_motion()
        self.refresh_panels(rep)

    def _sync_motion(self, fit: bool = False) -> None:
        ext = getattr(self.win, "extensions", {}).get("opencae.ui.assembly")
        ws = getattr(ext, "_ws", None)
        if ws is not None:
            try:
                ws.sync(fit=fit)
            except Exception:  # noqa: BLE001
                log.exception("motion workspace sync failed")

    def _show_view(self, v: dict) -> None:
        w = self.win
        try:
            sid = v.get("study")
            if sid and w.session.project.active_study != sid:
                w.session.set_active_study(sid)
            if v.get("key"):
                w._current_result = v["key"]
            w.refresh_all()
            if v.get("field") == "mesh":
                w.set_view_mode("mesh")
            elif w.session.results is not None:
                w.set_view_mode("results")
                if v.get("key") and hasattr(w, "cmd_result"):     # the same switch as the Results combo
                    w.cmd_result(v["key"])
        except Exception:  # noqa: BLE001
            log.exception("could not show %s", v)

    def sync_mode(self) -> None:
        self.switch.set_mode(self.engine.assume_mode)

    def set_assume_mode(self, mode: str) -> None:
        self.did(f"assume {mode}")

    # =========================================================================================== scripts
    def run_block(self, text: str) -> None:
        c = self.console
        lines = text.replace("\r\n", "\n").strip("\n").split("\n")
        if c.python_mode or lines[0].lstrip().startswith(">>>"):
            return self._orig["run_block"](text)
        c.say(f"Running {len([x for x in lines if x.strip() and not x.strip().startswith('#')])} lines as a script.",
              "dim")
        self._queue = [ln for ln in lines if ln.strip()]
        self._pump()

    def _pump(self) -> None:
        c = self.console
        while self._queue:
            if self.runner.busy():
                return                                   # resumed when the job's reply arrives
            line = self._queue.pop(0)
            if line.strip().startswith("#"):
                c.say(line.strip(), "dim")
                continue
            self.last_reply = None
            c.execute(line)
            r = self.last_reply
            if r is not None and r.kind in ("err", "question"):
                if self._queue:
                    c.say(f"Script stopped here; {len(self._queue)} line(s) were not run.", "warn")
                self._queue = []
                return

    # =========================================================================================== links, chips
    def chip_clicked(self, command: str) -> None:
        if "<" in command or command.endswith((" ", "=")):
            self.console.insert_example(command)           # needs your input: put it in the input, do not run it
        else:
            self.console.execute(command)

    def _link(self, url) -> None:
        s = url.toString(QUrl.FullyDecoded)
        scheme, _, rest = s.partition(":")
        if scheme == "chg":
            self.change_assumption(rest)
        elif scheme == "ok":
            self.did(f"confirm assumption {rest}")
        else:
            self._orig["_link"](url)

    def change_assumption(self, aid: str) -> None:
        a = self.engine.ledger.get(aid)
        if a is None:
            self.console.say(f"There is no assumption {aid}.", "err")
            return
        from opencae.ui.assumptions_panel import ask_new_value
        value = ask_new_value(self.win, a)
        if value:
            self.did(f"change assumption {a.id} to {value}")

    def show_assumptions(self) -> None:
        p = self.assumptions_panel
        if p is not None:
            p.show_dock()

    def show_help(self) -> None:
        groups: dict = {}
        for cmd in REGISTRY.values():
            groups.setdefault(cmd.group, []).append(cmd.name)
        c = self.console
        c.say(f"{len(REGISTRY)} commands (click Help or press F1 for syntax, examples and options):", "info")
        for g, names in groups.items():
            c.say(f"  {g}: " + ", ".join(sorted(names)), "dim")
        c.say("help <command> explains one, for example: help assign motor.", "dim")
        c.set_chips(["help assign material", "help run", "help assign motor", "examples"])
        ctl = getattr(self.win, "extensions", {}).get("opencae.ui.help") or getattr(self.win, "_help_controller", None)
        if ctl is not None:
            ctl.show("commands")

    # =========================================================================================== typing aids
    def update_hint(self, text: str) -> None:
        c = self.console
        if c.python_mode or text.lstrip().startswith((">>>", "!")):
            self.ghost.hide()
            self.hint_label.setText("Python mode: your code runs as written.")
            return
        h = hints.hint_for(text) if text.strip() else None
        if h is None:
            self.ghost.hide()
            self.hint_label.setText(IDLE_HINT if not text.strip() else
                                    "No command starts like this. Press Tab for suggestions, F1 lists every command.")
            return
        self.ghost.show_text(h.ghost)
        more = f"   options: {h.options_text}" if h.options else ""
        self.hint_label.setText(f"{h.syntax}  -  {h.summary}{more}")
        self.hint_label.setToolTip(f"{h.syntax}\n{h.summary}" + (f"\nOptions: {h.options_text}" if h.options else ""))

    def suggestions(self, text: str, limit: int = 8) -> list:
        c = self.console
        if c.python_mode or text.lstrip().startswith(">>>") or not text.strip():
            return []
        out: list = []
        try:
            out = [s for s in self.engine.complete(text, limit) if s.strip() != text.strip()]
        except Exception:  # noqa: BLE001 - completion must never break typing
            log.exception("completion failed")
        if len(out) < limit:                              # the 1.0 completions (paths, drone parameters, ...)
            try:
                for s in self._orig_suggestions(text, limit):
                    if s not in out:
                        out.append(s)
            except Exception:  # noqa: BLE001
                pass
        return out[:limit]

    def _orig_suggestions(self, text: str, limit: int) -> list:
        from opencae.ui.console import Console
        return Console.suggestions(self.console, text, limit)

    def _refresh_popup(self, text: str) -> None:
        c = self.console
        c._navigated = False
        cands = self.suggestions(text)
        if not cands:
            self.hide_popup()
            return
        self.popup.clear()
        for s in cands:
            self.popup.addItem(s)
        self.popup.setCurrentRow(-1)
        self.popup.place(c.input, len(cands))
        self.popup.show()

    def hide_popup(self) -> None:
        self.popup.hide()
        self.console._navigated = False

    def accept_suggestion(self, line: str) -> None:
        c = self.console
        c.input.setText(line + ("" if line.endswith((" ", "=")) else " "))
        c.input.setFocus()
        c.input.setCursorPosition(len(c.input.text()))
        self.hide_popup()
        self._refresh_popup(c.input.text())

    # =========================================================================================== palette
    def palette_entries(self) -> list:
        from opencae.ui.commands.palette import Entry
        out = list(self._orig["entries"]())
        seen = {e.command for e in out}
        for cmd in REGISTRY.values():
            for ex in (cmd.examples or [cmd.syntax])[:3]:
                if ex not in seen:
                    seen.add(ex)
                    out.append(Entry(ex, cmd.summary[:70], edit_only="<" in ex or "{" in ex))
        return out

    # =========================================================================================== welcome card
    def settings(self) -> QSettings:
        return QSettings(SETTINGS_ORG, SETTINGS_ORG)

    def welcome_wanted(self) -> bool:
        if os.environ.get("OPENCAE_NO_WELCOME") == "1":
            return False
        return not self.settings().value(WELCOME_KEY, False, type=bool)

    def dismiss_welcome(self) -> None:
        s = self.settings()
        s.setValue(WELCOME_KEY, True)
        s.sync()

    def show_welcome(self) -> WelcomeCard:
        if self.welcome is None:
            self.welcome = WelcomeCard(self.win, self._welcome_command, self.dismiss_welcome, WELCOME_EXAMPLES)
        self.welcome.show()
        self.welcome.place(self.win)
        return self.welcome

    def _welcome_command(self, cmd: str) -> None:
        self.dismiss_welcome()
        dock = getattr(self.console, "dock", None)
        if dock is not None:
            dock.show()
            dock.raise_()
        self.console.execute(cmd)

    def maybe_welcome(self) -> None:
        if "pytest" in sys.modules or not self.welcome_wanted() or not self.win.isVisible():
            return
        self.show_welcome()


def _takes_reply(p) -> bool:
    import inspect
    try:
        return len(inspect.signature(p.refresh).parameters) >= 1
    except (TypeError, ValueError):
        return False
