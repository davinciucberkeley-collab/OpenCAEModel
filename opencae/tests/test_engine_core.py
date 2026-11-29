"""Command engine core: parsing, name resolution, quantities, faces, help, autocomplete, scripts, ledger, runner.
No solver, no display."""
import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from opencae.engine import core, resolve as R
from opencae.engine.assumptions import Assumption, AssumptionLedger, conditional_label
from opencae.engine.core import CommandError, NeedInput
from opencae.engine.engine import Ctx, Engine
from opencae.engine.runner import HeadlessRunner, Runner

EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "projects"


@pytest.fixture
def gripper(tmp_path):
    """Engine on a private copy of the gripper example (the shipped file is never opened in place)."""
    from opencae.app.session import Session
    dst = tmp_path / "gripper.ocae"
    shutil.copy(EXAMPLES / "gripper.ocae", dst)
    s = Session()
    s.open(dst)
    return Engine(s)


# ------------------------------------------------------------------------------------------------ parsing
@pytest.mark.parametrize("line,name,args,opts", [
    ("assign material aluminium to palm", "assign material", {"material": "aluminium", "targets": "palm"}, {}),
    ("assign mesh fine to left finger", "assign mesh", {"level": "fine", "targets": "left finger"}, {}),
    ("assign mesh coarse order=1 to assembly", "assign mesh", {"level": "coarse", "targets": "assembly"},
     {"order": "1"}),
    ("fix palm face largest", "fix", {"target": "palm", "where": "largest"}, {}),
    ("fix palm", "fix", {"target": "palm"}, {}),
    ("load left finger face tip force=5N dir=-y", "load", {"target": "left finger", "where": "tip"},
     {"force": "5N", "dir": "-y"}),
    ("pressure palm face top 0.2MPa", "pressure", {"target": "palm", "where": "top", "p": "0.2MPa"}, {}),
    ("run structural on left finger", "run", {"analysis": "structural", "target": "left finger"}, {}),
    ("run modal on palm modes=6", "run", {"analysis": "modal", "target": "palm"}, {"modes": "6"}),
    ("run motion", "run", {"analysis": "motion"}, {}),
    ("mesh info", "mesh info", {}, {}),
    ("mesh left finger", "mesh", {"targets": "left finger"}, {}),
    ("change assumption A3 to steel", "change assumption", {"id": "A3", "value": "steel"}, {}),
    ("rename left finger to finger A", "rename", {"a": "left finger", "b": "finger A"}, {}),
    ("list faces of left finger", "list", {"target": "left finger"}, {}),
    ("save as out.ocae", "save", {"file": "out.ocae"}, {}),
    ("gravity on dir=-y", "gravity", {"state": "on"}, {"dir": "-y"}),
    ('assign material "Structural steel (example, S235/ASTM A36-like)" to palm', "assign material",
     {"material": "Structural steel (example, S235/ASTM A36-like)", "targets": "palm"}, {}),
])
def test_lines_match_the_right_command(gripper, line, name, args, opts):
    cmd, got, o = core.match_command(line)
    assert cmd is not None and cmd.name == name
    for k, v in args.items():
        assert got[k] == v
    assert o == opts


def test_plain_run_does_not_shadow_the_motion_loads_command(gripper):
    """The matcher prefers the pattern with more fixed words (contract: S1 owns the motion-loads run)."""
    @core.command("zz probe", "run structural on {target} with motion loads [at {when}]", "probe", [], "Run")
    def probe(ctx, args, opts):
        return core.Reply("probe")
    try:
        cmd, args, _ = core.match_command("run structural on palm with motion loads at peak")
        assert cmd.name != "run"
        assert args["target"] == "palm"
    finally:
        core.REGISTRY.pop("zz probe", None)
    cmd, args, _ = core.match_command("run structural on palm")
    assert cmd.name == "run" and "with_motion_loads" not in args


def test_unknown_command_is_an_error_reply_with_suggestions(gripper):
    r = gripper.execute("frobnicate the palm")
    assert r.kind == "err" and not r.ok and "frobnicate" in r.text and "help" in r.chips
    r = gripper.execute("asign material steel to palm")
    assert r.kind == "err" and any("assign material" in s for s in r.data["suggestions"])


def test_execute_never_raises_and_empty_lines_are_skipped(gripper):
    assert gripper.execute("").data.get("skipped") and gripper.execute("# a comment").data.get("skipped")
    @core.command("zz boom", "zz boom", "raises", [], "Session")
    def boom(ctx, args, opts):
        raise RuntimeError("kaputt")
    try:
        r = gripper.execute("zz boom")
        assert r.kind == "err" and "kaputt" in r.text
    finally:
        core.REGISTRY.pop("zz boom", None)


# ------------------------------------------------------------------------------------------------ resolution
def test_resolve_exact_case_insensitive_and_fuzzy(gripper):
    ctx = Ctx(gripper, "info left fingr")
    assert [t.name for t in ctx.resolve("PALM")] == ["Palm"]
    assert [t.name for t in ctx.resolve("left fingr")] == ["Left finger"]          # typo
    assert [t.name for t in ctx.resolve("the left finger")] == ["Left finger"]
    t = ctx.resolve("palm")[0]
    assert t.kind == "component" and t.id in gripper.session.bodies and t.data["grounded"] is True


@pytest.mark.parametrize("word", ["assembly", "all", "everything", "the assembly", "Two-finger gripper"])
def test_resolve_assembly_words_give_every_component(gripper, word):
    names = [t.name for t in Ctx(gripper, "x").resolve(word)]
    assert names == ["Palm", "Left finger", "Right finger"]


def test_resolve_lists_of_names(gripper):
    ctx = Ctx(gripper, "x")
    assert [t.name for t in ctx.resolve("palm and left finger")] == ["Palm", "Left finger"]
    assert [t.name for t in ctx.resolve("palm, right finger")] == ["Palm", "Right finger"]


def test_ambiguous_name_is_a_question_with_complete_commands(gripper):
    with pytest.raises(NeedInput) as e:
        Ctx(gripper, "info finger").resolve("finger")
    assert e.value.choices == ["info Left finger", "info Right finger"]
    r = gripper.execute("info finger")
    assert r.kind == "question" and r.choices == ["info Left finger", "info Right finger"]
    assert gripper.execute(r.choices[0]).ok


def test_unknown_name_is_an_error_with_close_names(gripper):
    with pytest.raises(CommandError) as e:
        Ctx(gripper, "info thumb").resolve("thumb")
    assert "thumb" in str(e.value) and "Palm" in str(e.value)
    r = gripper.execute("info thumb")
    assert r.kind == "err" and "cannot find 'thumb'" in r.text and "Left finger" in r.text


def test_resolve_studies_and_selection(gripper):
    ctx = Ctx(gripper, "x")
    assert ctx.resolve("B - torque-driven", ("study",))[0].kind == "study"
    with pytest.raises(CommandError):
        ctx.resolve("selection")
    assert gripper.execute("select left finger").ok
    assert [t.name for t in ctx.resolve("selection")] == ["Left finger"]


def test_material_resolution(gripper):
    s = gripper.session
    assert R.resolve_material(s, "aluminium").id == "mat_al6061"
    assert R.resolve_material(s, "aluminum").id == "mat_al6061"            # US spelling
    assert R.resolve_material(s, "steel").id == "mat_steel"
    assert R.resolve_material(s, "petg").id == "db_petg_um"                # from the built-in library
    with pytest.raises(NeedInput):
        R.resolve_material(s, "pla")                                        # several PLA entries: ask
    with pytest.raises(CommandError):
        R.resolve_material(s, "unobtainium")


# ------------------------------------------------------------------------------------------------ quantities
@pytest.mark.parametrize("text,dim,unit,value", [
    ("2mm", "length", "mm", 2.0), ("0.5 cm", "length", "mm", 5.0), ("3", "length", "mm", 3.0),
    ("0.6Nm", "torque", "nm", 0.6), ("30deg", "angle", "rad", 0.5235987755982988), ("300rpm", "speed", "rad/s",
                                                                                31.41592653589793),
    ("5N", "force", "n", 5.0), ("1kN", "force", "n", 1000.0), ("70GPa", "pressure", "pa", 70e9),
    ("80C", "temperature", "c", 80.0), ("300K", "temperature", "c", 26.850000000000023),
    ("5m/s", "velocity", "m/s", 5.0), ("36km/h", "velocity", "m/s", 10.0), ("5W", "power", "w", 5.0),
])
def test_quantity(gripper, text, dim, unit, value):
    assert Ctx(gripper, "x").quantity(text, dim, unit) == pytest.approx(value)


def test_quantity_of_the_wrong_kind_is_an_error(gripper):
    ctx = Ctx(gripper, "x")
    with pytest.raises(CommandError, match="force"):
        ctx.quantity("5mm", "force", "n")
    with pytest.raises(CommandError):
        ctx.quantity("fast", "velocity", "m/s")


def test_direction_words_and_vectors():
    assert R.direction("-y") == [0.0, -1.0, 0.0] and R.direction("z") == [0.0, 0.0, 1.0]
    assert R.direction("0,0,-2") == [0.0, 0.0, -1.0] and R.direction("down") == [0.0, 0.0, -1.0]
    assert R.direction_label([0, -1, 0]) == "-y"
    with pytest.raises(CommandError):
        R.direction("sideways")


# ------------------------------------------------------------------------------------------------ faces
def test_face_words_on_the_gripper(gripper):
    s = gripper.session
    finger = next(b for b in s.bodies.values() if b.name == "Left finger")       # 4 x 60 x 10, y from 0 to 60
    palm = next(b for b in s.bodies.values() if b.name == "Palm")
    one = lambda spec, body=finger: R.resolve_faces(s, body, spec)[0]            # noqa: E731
    assert finger.faces[one("tip")[0]].centroid[1] == pytest.approx(60.0)       # far from the palm
    assert finger.faces[one("base")[0]].centroid[1] == pytest.approx(0.0)
    assert finger.faces[one("top")[0]].normal[2] == pytest.approx(1.0)
    assert finger.faces[one("-x")[0]].normal[0] == pytest.approx(-1.0)
    assert one("3") == [2] and one("1,2") == [0, 1]
    faces, note = R.resolve_faces(s, palm, "largest")
    assert palm.faces[faces[0]].area == pytest.approx(1600.0) and "share the largest area" in note
    faces, note = R.resolve_faces(s, finger, "smallest")
    assert finger.faces[faces[0]].area == pytest.approx(40.0)
    with pytest.raises(CommandError, match="faces 1 to 6"):
        R.resolve_faces(s, finger, "9")
    with pytest.raises(CommandError):
        R.resolve_faces(s, finger, "the shiny one")


# ------------------------------------------------------------------------------------------------ help / complete
def test_help_is_generated_from_the_registry(gripper):
    r = gripper.help()
    syntaxes = [row[1] for row in r.table.rows]
    for name in ("assign material", "assign mesh", "fix", "load", "run", "results", "assumptions", "undo"):
        assert core.friendly(core.REGISTRY[name].syntax) in syntaxes
    one = gripper.execute("help assign material")
    assert one.kind == "info" and "assign material <material> to <targets>" in one.text
    assert "assign material aluminium to palm" in one.data["examples"]
    assert gripper.execute("help nonsense words").kind == "err"
    for cmd in core.REGISTRY.values():           # every command is documented
        assert cmd.summary and cmd.group and cmd.patterns


def test_complete_commands_then_values(gripper):
    assert "assign material" in gripper.complete("ass") and "assumptions" in gripper.complete("ass")
    assert gripper.complete("run structural on l") == ["run structural on Left finger"]
    assert "fix Palm" in gripper.complete("fix pa")
    assert "run modal" in gripper.complete("run ") and "run structural" in gripper.complete("run s")
    assert any("Aluminium" in c for c in gripper.complete("assign material al"))
    assert "show stress" in gripper.complete("show ")
    assert "assume ask" in gripper.complete("assume a")
    assert gripper.complete("zzz") == []


# ------------------------------------------------------------------------------------------------ scripts, history
def test_script_runs_lines_skips_comments_and_stops_on_error(gripper):
    text = """
    # set-up
    select palm      # inline comment
    info palm
    info thumb
    info left finger
    """
    rs = gripper.execute_script(text)
    assert [r.kind for r in rs] == ["ok", "info", "err"]            # stopped at the unknown name
    rs = gripper.execute_script(text, stop_on_error=False)
    assert [r.kind for r in rs] == ["ok", "info", "err", "info"]
    assert gripper.history[-1] == "info left finger"
    h = gripper.execute("history")
    assert "info palm" in h.data["history"]


def test_script_and_record_commands(gripper, tmp_path):
    rec = tmp_path / "session.ocmd"
    assert gripper.execute(f"record start {rec}").ok
    gripper.execute("select palm")
    gripper.execute("hide left finger")
    r = gripper.execute("record stop")
    assert r.ok and r.data["lines"] == ["select palm", "hide left finger"]
    assert rec.read_text().splitlines()[1:] == ["select palm", "hide left finger"]
    assert gripper.execute("record stop").kind == "info"
    gripper.execute("show left finger")
    r = gripper.execute(f"script {rec}")
    assert r.ok and len(r.data["replies"]) == 2 and gripper.session.project.geometry.hidden_bodies
    assert gripper.execute(f"script {tmp_path / 'missing.ocmd'}").kind == "err"


# ------------------------------------------------------------------------------------------------ ledger
def test_ledger_ids_describe_statuses_and_scope():
    class P:
        assumptions: list = []
    p = P()
    p.assumptions = []
    led = AssumptionLedger(lambda: p)
    a1 = led.add("material", "Left finger", "Aluminium 6061-T6", "",
                 "no material was assigned; a common structural default", "run structural on left finger",
                 {"bodies": ["b1"]})
    a2 = led.add("mesh", "Left finger", "medium", "", "no mesh was assigned", "run", {"study": "s1", "bodies": ["b1"]})
    assert (a1.id, a2.id) == ("A1", "A2") and len(led) == 2
    assert a1.describe() == ("material of Left finger = Aluminium 6061-T6 (no material was assigned; a common "
                             "structural default)")
    assert isinstance(p.assumptions[0], dict) and json.dumps(p.assumptions)       # stored as plain data
    assert Assumption.from_dict(p.assumptions[1]).value == "medium"
    assert [a.id for a in led.active_for("s1", ["b1"])] == ["A1", "A2"]
    assert [a.id for a in led.active_for("s2", ["b1"])] == ["A1"]                # mesh belongs to study s1
    assert [a.id for a in led.active_for("s2", ["b9"])] == []
    assert conditional_label(led.active_for("s1", ["b1"])) == "based on 2 assumptions: A1, A2"
    led.set_status("a1", "confirmed")
    assert [a.id for a in led.active_for("s1", ["b1"])] == ["A2"]
    assert led.find("mesh", "Left finger", "s1").id == "A2" and led.find("mesh", "Left finger", "s2") is None
    assert led.override("mesh", study="s1") == ["A2"] and led.get("A2").status == "overridden"
    assert led.add("x", "y", 1).id == "A3"
    assert led.clear() == 3 and p.assumptions == []


# ------------------------------------------------------------------------------------------------ runner
def test_headless_runner_runs_now_and_keeps_failures():
    said = []
    r = HeadlessRunner(on_say=said.append, lock=False)
    assert isinstance(r, Runner)
    done = []
    j = r.submit("ok job", lambda job: (job.say("half way"), 42)[1], kind="test", on_done=done.append)
    assert j.finished and j.status == "done" and j.result == 42 and said == ["half way"] and done == [j]
    assert j.to_dict()["id"] == "J1" and j.to_dict()["status"] == "done"

    def bad(job):
        raise ValueError("the mesh exploded")
    j2 = r.submit("bad job", bad)
    assert j2.status == "failed" and "the mesh exploded" in j2.error
    assert [x.id for x in r.jobs()] == ["J1", "J2"] and not r.busy() and r.stop() == []


def test_async_runner_gets_a_running_reply_then_a_posted_one(gripper):
    """The GUI runner protocol: submit returns a running job; the final reply arrives through Engine.post."""
    from opencae.engine.core import Reply
    from opencae.engine.runner import Job

    class Later:
        def __init__(self):
            self.pending = []

        def submit(self, title, work, *, kind="", study="", on_done=None):
            job = Job("G1", title, kind, study, status="running")
            self.pending.append((job, work, on_done))
            return job

        def jobs(self):
            return [p[0] for p in self.pending]

        def stop(self, job_id=None):
            return []

        def busy(self):
            return True

    eng = Engine(gripper.session, runner=Later())
    posted = []
    eng.listeners.append(lambda ev, payload: posted.append(payload) if ev == "reply" else None)
    rep = Ctx(eng, "x").run("slow thing", lambda job: 7, lambda job: Reply(f"got {job.result}"), kind="test")
    assert rep.kind == "running" and rep.job["id"] == "G1" and not posted
    job, work, on_done = eng.runner.pending[0]
    job.result, job.status = work(job), "done"
    on_done(job)
    assert posted[0].text == "got 7" and posted[0].job["status"] == "done"


# ------------------------------------------------------------------------------------------------ packaging
def test_engine_imports_without_qt():
    code = ("import sys; import opencae.engine.engine as E; from opencae.engine import load_commands; "
            "load_commands(); bad = [m for m in sys.modules if m.startswith('PySide6')]; "
            "assert not bad, bad; print(len(E.REGISTRY))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                         cwd=str(Path(__file__).resolve().parents[2]))
    assert out.returncode == 0, out.stderr[-2000:]
    assert int(out.stdout.strip()) >= 40
