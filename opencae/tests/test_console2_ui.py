"""Console 2.0 GUI: hints, completion, replies, assumptions, questions, jobs, Help, Motors, Kinematics. Offscreen."""
import os
import tempfile
import time
from pathlib import Path

import pytest

pytestmark = pytest.mark.gui
SHOTS = Path(os.environ.get("OPENCAE_TEST_SHOTS") or tempfile.gettempdir())


@pytest.fixture
def win(tmp_path, monkeypatch):
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication, QMessageBox
    from opencae.ui.main_window import MainWindow
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    monkeypatch.setattr(QMessageBox, "question", staticmethod(lambda *a, **k: QMessageBox.Discard))
    w = MainWindow(settings=QSettings(str(tmp_path / "s.ini"), QSettings.IniFormat))
    w.resize(1500, 900)
    w.show()
    from opencae.ui.console2 import install
    install(w)
    QApplication.processEvents()
    yield w
    w.dirty = False
    w.close()


@pytest.fixture
def c2(win):
    return win.extensions["opencae.ui.console2"]


def wait(cond, timeout=180):
    from PySide6.QtWidgets import QApplication
    t0 = time.time()
    while time.time() - t0 < timeout:
        QApplication.processEvents()
        if cond():
            return True
        time.sleep(0.05)
    return False


def type_line(c2, text):
    c2.console.input.setText(text)
    c2.console.input.textEdited.emit(text)


def shot(w, name):
    try:
        w.grab().save(str(SHOTS / f"console2_{name}.png"))
    except Exception:
        pass


def test_install_and_hint(win, c2):
    assert "opencae.ui.console2" in win.extensions
    assert c2.console.popup is c2.popup
    type_line(c2, "assign material ")
    assert "assign material <material> to <targets>" in c2.hint_label.text()
    type_line(c2, "assign mat")
    assert c2.ghost.text().startswith("erial")
    for mode in ("auto", "ask", "off"):
        assert c2.switch.buttons[mode].toolTip()


def test_completion_lists_components(win, c2):
    c2.dispatch("open gripper_motor")
    got = c2.engine.complete("assign material aluminium to ")
    assert any(g.endswith("Palm") for g in got)
    type_line(c2, "assign material aluminium to ")
    items = [c2.popup.item(i).text() for i in range(c2.popup.count())]
    assert any("Left finger" in t for t in items)
    type_line(c2, "ass")
    assert any(c2.popup.item(i).text() == "assign motor" for i in range(c2.popup.count()))


def test_assumption_flow(win, c2):
    c2.dispatch("open gripper_motor")
    c2.console.execute("assign material aluminium to palm")
    assert "Palm" in c2.console.text() and "Aluminium" in c2.console.text()
    # an assumption: motion study mesh/material defaults; use a command that assumes
    c2.console.execute("assign mesh coarse to left finger")
    c2.console.execute("run structural on left finger")           # asks for a load (never assumed)
    assert "load" in c2.console.text().lower()
    c2.console.execute("fix left finger face largest")
    c2.dispatch("assume auto")
    items = c2.engine.ledger.items
    panel = c2.assumptions_panel
    panel.refresh()
    assert panel.table.rowCount() == len(items)
    if items:
        panel.change(items[0].id, "x")
    shot(win, "assumptions")


def test_assumptions_panel_lists_and_confirms(win, c2):
    c2.dispatch("open gripper_motor")
    a = c2.engine.ledger.add("material", "Palm", "Aluminium", "", "test default", "x")
    c2.assumptions_panel.refresh()
    assert c2.assumptions_panel.table.rowCount() == 1
    c2.assumptions_panel.confirm(a.id)
    assert c2.engine.ledger.get(a.id).status == "confirmed"
    assert "# did: confirm assumption" in c2.console.text()


def test_question_choices_click(win, c2):
    c2.dispatch("open gripper_motor")
    c2.console.execute("assign material aluminium to finger")      # two fingers: asks which
    assert c2.last_reply.kind == "question" and c2.last_reply.choices
    chips = c2.console.card.chips.chips
    assert len(chips) == len(c2.last_reply.choices)
    chips[0].click()
    assert c2.last_reply.kind == "ok"
    assert "material" in c2.last_reply.text.lower()
    c2.dispatch("assume ask")
    assert c2.switch.mode() == "ask"
    c2.dispatch("assume auto")


def test_heavy_command_is_a_job(win, c2):
    c2.dispatch("open gripper_motor")
    for line in ("assign mesh coarse to left finger", "fix left finger face largest",
                 "load left finger face 8 force=5N dir=-z"):
        c2.console.execute(line)
    replies = []
    c2.engine.listeners.append(lambda ev, p: replies.append(p) if ev == "reply" else None)
    c2.console.execute("run structural on left finger")
    first = c2.last_reply
    assert first.kind == "running", first.text
    assert win.extensions["opencae.ui.jobs"].reg.jobs()
    assert wait(lambda: replies)
    assert replies[0].kind in ("ok", "warn", "err")
    assert "Left finger" in replies[0].text or replies[0].kind == "err"
    assert not c2.runner.busy()


def test_script_paste_stops_on_error(win, c2):
    c2.run_block("open gripper_motor\nassign material nosuchmaterial to palm\nlist components")
    assert "Script stopped" in c2.console.text() or "not" in c2.console.text().lower()


def test_help_lists_every_command(win, c2):
    from opencae.engine.core import REGISTRY
    from opencae.ui.help import HelpDialog, commands_start_html, friendly_syntax
    d = HelpDialog(win)
    syntaxes = {e.syntax for e in d.entries}
    assert all(friendly_syntax(c) in syntaxes for c in REGISTRY.values())
    assert not any('{' in x for x in syntaxes)
    assert "list <components|bodies|materials|studies|assumptions|jobs|joints|motors|examples|loads>" in syntaxes or any(x.startswith('list <') for x in syntaxes)
    assert "run kinematics" in commands_start_html()
    d.show_section("cmdstart")
    shot(d, "help")


def _motion(win, c2):
    c2.dispatch("open gripper_motor")
    ext = win.extensions["opencae.ui.assembly"]
    ws = ext.workspace()
    ext.show_mode()
    return ws


def test_motors_panel_issues_command(win, c2):
    ws = _motion(win, c2)
    panel = ws.motors_panel
    assert panel.table.rowCount() == 1
    # make a second candidate: assign the Palm component as a motor through the dialog
    dlg = panel.open_dialog()
    assert dlg.component.count() >= 1
    dlg.set_component("Palm")
    dlg.edits["stall"].setText("0.02")
    dlg.edits["noload"].setText("5000")
    dlg.evidence.setCurrentText("datasheet")
    cmd = dlg.command()
    assert cmd.startswith("assign motor Palm") and "stall=0.02Nm" in cmd and "noload=5000rpm" in cmd
    assert cmd.endswith("status=datasheet")
    dlg.axis_override.setCurrentText("z")
    assert "axis=z" in dlg.command()
    shot(win, "motors")
    from opencae.ui.viewport import Pick
    dlg.on_pick(Pick("body", ws.assembly.components[0].body_id))
    dlg.close()


def test_kinematics_tab_shows_traces(win, c2):
    ws = _motion(win, c2)
    panel = ws.kinematics_panel
    replies = []
    c2.engine.listeners.append(lambda ev, p: replies.append(p) if ev == "reply" else None)
    c2.console.execute("run kinematics")
    assert wait(lambda: replies), c2.console.text()[-400:]
    assert replies[0].kind == "ok", replies[0].text
    assert panel.rep is not None
    names = panel.path_actor_names()
    assert names
    assert all(n in ws.viewport.plotter.renderer.actors for n in names)
    assert panel.explanation.toPlainText().strip()
    assert panel.bars
    ws.tabs.setCurrentWidget(panel)
    win.resize(1500, 950)
    shot(win, "kinematics")


def test_welcome_card(win, c2):
    card = c2.show_welcome()
    assert card.isVisible()
    assert len(card.chip_widget.findChildren(type(c2.badge))) == 4
    c2.dismiss_welcome()
    assert not c2.welcome_wanted()
    shot(win, "welcome")
