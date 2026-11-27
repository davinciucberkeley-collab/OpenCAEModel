"""Assumptions: auto / ask / off, the ledger in replies and in the saved project, change / confirm / clear,
conditional labels, and the migration of a schema v3 project."""
import json
import shutil
from pathlib import Path

import pytest

from opencae.engine.engine import Engine
from opencae.project import io as pio

EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "projects"
DASH = "–"
AL = "Aluminium alloy (example, 6061-T6-like)"       # the built-in Aluminium 6061-T6 entry


def bare_gripper(tmp: Path, name: str = "", assume: str = "auto") -> Engine:
    """A copy of the gripper with NO material assigned anywhere (and optionally another project name)."""
    from opencae.app.session import Session
    doc = json.loads((EXAMPLES / "gripper.ocae").read_text())
    for st in doc["project"]["studies"]:
        st["assignments"] = []
    if name:
        doc["project"]["name"] = name
    dst = tmp / "bare.ocae"
    dst.write_text(json.dumps(doc))
    s = Session()
    s.open(dst)
    return Engine(s, assume=assume)


def study(eng, name):
    return next(st for st in eng.session.project.studies if st.name == name)


LOAD = "load left finger face tip force=5N dir=-y"
RUN = "run structural on left finger"


# ------------------------------------------------------------------------------------------------ auto
@pytest.mark.solver
def test_auto_mode_assumes_lists_labels_and_saves(tmp_path):
    eng = bare_gripper(tmp_path)
    assert eng.execute(LOAD).ok
    r = eng.execute(RUN + " mesh=coarse")
    assert r.kind == "ok"
    made = {a.topic: a for a in r.assumptions}
    assert set(made) == {"material", "support"}                           # the mesh was given, so not assumed
    assert made["material"].value == AL and made["material"].status == "assumed"
    assert made["material"].describe() == (f"material of Left finger = {AL} (no material was assigned; a common "
                                           f"structural default)")
    assert made["material"].command == RUN + " mesh=coarse"
    st = study(eng, f"structural {DASH} Left finger")
    lf = st.analysis_body_ids()[0]
    assert eng.session.project.material_for_body(lf, st).id == "mat_al6061"
    # labelled conditional in the reply, the data, the plain text and the study notes
    ids = sorted(a.id for a in r.assumptions)
    assert r.data["conditional"] is True and sorted(r.data["assumption_ids"]) == ids
    assert f"Conditional result, based on 2 assumptions: {', '.join(ids)}" in r.text
    assert "assumed: material of Left finger" in r.plain()
    assert "Conditional result, based on 2 assumptions" in st.notes
    # the safety factor uses the assumed material's yield and the solver's stress
    assert r.data["safety_factor"] == pytest.approx(276.0 / r.data["max_von_mises"])
    lst = eng.execute("assumptions")
    assert lst.data["open"] == ids and len(lst.table.rows) == 2
    # a second run records nothing twice
    r2 = eng.execute(RUN)
    assert r2.assumptions == [] and len(eng.ledger) == 2 and r2.data["conditional"] is True
    # saved with the project and back after reopening
    path = tmp_path / "with_ledger.ocae"
    assert eng.execute(f"save as {path}").ok
    doc = json.loads(path.read_text())
    assert doc["schema_version"] == 4 and [a["id"] for a in doc["project"]["assumptions"]] == ids
    from opencae.app.session import Session
    s2 = Session()
    s2.open(path)
    e2 = Engine(s2)
    assert [a.to_dict() for a in e2.ledger.items] == [a.to_dict() for a in eng.ledger.items]
    again = e2.execute("results left finger")
    assert any(row[3] == "solved (conditional)" and row[4] == ", ".join(ids) for row in again.table.rows)

    # --- change: the same setter is applied; the value is the person's now; results are out of date
    mat_id = made["material"].id
    c = e2.execute(f"change assumption {mat_id} to steel")
    assert c.ok and c.data["new"].startswith("Structural steel")
    st2 = study(e2, f"structural {DASH} Left finger")
    assert s2.project.material_for_body(lf, st2).id == "mat_steel"
    assert e2.ledger.get(mat_id).status == "overridden" and not s2.project.results_are_current(st2)
    assert "out of date" in e2.execute("results left finger").table.rows[-1][3]
    r3 = e2.execute(RUN)
    assert r3.kind == "ok" and r3.data["assumption_ids"] == [made["support"].id]
    assert r3.data["safety_factor"] == pytest.approx(250.0 / r3.data["max_von_mises"])     # steel yield now
    # --- change the support: another face is fixed instead
    sup_id = made["support"].id
    c = e2.execute(f"change assumption {sup_id} to face base")
    assert c.ok and c.data["new"] == "fixed face 3"
    cons = study(e2, f"structural {DASH} Left finger").constraints
    assert len(cons) == 1 and cons[0].targets[0].index == 2
    r4 = e2.execute(RUN)
    assert r4.kind == "ok" and r4.data["conditional"] is False and "Conditional" not in r4.text
    assert "Conditional result" not in study(e2, f"structural {DASH} Left finger").notes
    # a cantilever held at its base: tip load along the axis gives uniform stress F/A = 5/40
    assert r4.data["max_von_mises"] == pytest.approx(0.125, rel=0.15)


def test_auto_default_material_is_pla_when_the_project_says_printed(tmp_path):
    eng = bare_gripper(tmp_path, name="3D printed gripper")
    from opencae.engine.cmd_material import default_material
    from opencae.engine.engine import Ctx
    mat, why = default_material(Ctx(eng, "x"))
    assert mat.id == "mat_pla" and "printed" in why
    eng2 = bare_gripper(tmp_path)
    assert default_material(Ctx(eng2, "x"))[0].id == "mat_al6061"


def test_explicit_inputs_override_assumptions_and_confirm_clear(tmp_path):
    eng = bare_gripper(tmp_path)
    assert eng.execute("fix palm").assumptions[0].id == "A1"
    assert eng.execute("gravity on on palm").assumptions[0].id == "A2"
    assert [a.status for a in eng.ledger.items] == ["assumed", "assumed"]
    r = eng.execute("confirm assumption A2")
    assert r.ok and eng.ledger.get("A2").status == "confirmed"
    assert eng.execute("assumptions").data["open"] == ["A1"]
    assert eng.execute("confirm assumption A9").kind == "err"
    assert eng.execute("change assumption A9 to x").kind == "err"
    assert eng.execute("change assumption A1 to face 99").kind == "err"       # bad value: nothing changes
    assert eng.ledger.get("A1").status == "assumed"
    assert eng.execute("fix palm face top").ok and eng.ledger.get("A1").status == "overridden"
    assert eng.execute("undo").ok and eng.ledger.get("A1").status == "assumed"   # the ledger is undone too
    assert eng.execute("confirm assumption all").data["confirmed"] == ["A1"]
    assert eng.execute("clear assumptions").data["cleared"] == 2 and len(eng.ledger) == 0
    assert eng.execute("assumptions").data["assumptions"] == []
    assert eng.execute("undo").ok and len(eng.ledger) == 2


# ------------------------------------------------------------------------------------------------ ask / off
def test_ask_mode_stops_with_a_question_and_changes_nothing(tmp_path):
    eng = bare_gripper(tmp_path, assume="ask")
    assert eng.execute(LOAD).ok
    n_studies = len(eng.session.project.studies)
    r = eng.execute(RUN)
    assert r.kind == "question" and not r.ok and "no material" in r.text and AL in r.text
    assert f'assign material "{AL}" to Left finger' in r.choices and len(r.choices) == 3
    assert r.data["missing"] == "material of Left finger" and r.data["retry"] == RUN
    assert r.data["default"] == AL and r.job is None
    assert len(eng.ledger) == 0 and len(eng.session.project.studies) == n_studies
    assert eng.session.project.material_for_body(study(eng, f"structural {DASH} Left finger").analysis_body_ids()[0],
                                                 study(eng, f"structural {DASH} Left finger")) is None
    assert eng.execute(r.choices[0]).ok                                   # answer by running a choice
    r = eng.execute(RUN)                                                  # next missing input: the mesh
    assert r.kind == "question" and r.data["missing"] == "mesh of Left finger"
    assert r.choices == [f"assign mesh {lv} to Left finger" for lv in ("coarse", "medium", "fine")]
    assert eng.execute(r.choices[0]).ok
    r = eng.execute(RUN)                                                  # then the support
    assert r.kind == "question" and r.data["missing"] == "support of Left finger"
    assert "fix Left finger face base" in r.choices and len(eng.ledger) == 0


@pytest.mark.solver
def test_ask_mode_runs_without_assumptions_once_everything_is_answered(tmp_path):
    eng = bare_gripper(tmp_path, assume="ask")
    for ln in (LOAD, "assign material aluminium to left finger", "assign mesh coarse to left finger",
               "fix left finger face base"):
        assert eng.execute(ln).ok
    r = eng.execute(RUN)
    assert r.kind == "ok" and r.assumptions == [] and r.data["conditional"] is False and len(eng.ledger) == 0


def test_off_mode_is_an_error_that_names_the_input(tmp_path):
    eng = bare_gripper(tmp_path, assume="off")
    assert eng.execute(LOAD).ok
    r = eng.execute(RUN)
    assert r.kind == "err" and "Missing input: material of Left finger" in r.text and "nothing was run" in r.text
    assert r.data["missing"] == "material of Left finger" and len(eng.ledger) == 0
    assert any(c.startswith("assign material") for c in r.chips)
    assert eng.execute("fix palm").kind == "err" and eng.execute("gravity on on palm").kind == "err"
    assert eng.execute("assume auto").ok and eng.execute("fix palm").ok


@pytest.mark.parametrize("mode,kind", [("auto", "question"), ("ask", "question"), ("off", "err")])
def test_a_load_is_never_assumed(tmp_path, mode, kind):
    eng = bare_gripper(tmp_path, assume=mode)
    r = eng.execute("run structural on palm")
    assert r.kind == kind and r.assumptions == [] and len(eng.ledger) == 0 and r.job is None
    assert "load" in r.text and r.data["missing"].startswith("load on Palm")
    assert not any(st.name.startswith("structural") for st in eng.session.project.studies)
    r = eng.execute("run structural on assembly")
    assert r.kind == kind and len(eng.ledger) == 0


def test_modal_assumptions_are_recorded_once_and_follow_the_command(tmp_path, monkeypatch):
    """Set-up only (the solver is not needed to check what is assumed)."""
    eng = bare_gripper(tmp_path)
    from opencae.engine import cmd_run
    from opencae.engine.engine import Ctx
    ctx = Ctx(eng, "run modal on palm")
    plan = cmd_run.prepare(ctx, "modal", ctx.resolve("palm"), {})
    assert sorted(a.topic for a in ctx.made) == ["material", "mesh", "modal support", "modes"]
    assert plan.study.analysis.n_modes == 10 and plan.study.mesh_settings.element_order == 2
    diag = (80 ** 2 + 20 ** 2 + 20 ** 2) ** 0.5
    assert plan.study.mesh_settings.size_max == pytest.approx(diag / 25, rel=1e-5)   # documented medium
    ctx2 = Ctx(eng, "run modal on palm modes=6")
    cmd_run.prepare(ctx2, "modal", ctx2.resolve("palm"), {"modes": "6"})
    assert ctx2.made == [] and plan.study.analysis.n_modes == 6
    assert eng.ledger.find("modes", "Palm", plan.study.id, statuses=("overridden",)) is not None
    assert eng.execute("change assumption A2 to fine").ok
    assert plan.study.mesh_settings.size_max == pytest.approx(diag / 50, rel=1e-5)


# ------------------------------------------------------------------------------------------------ schema
def test_v3_project_migrates_to_v4_with_an_empty_ledger(tmp_path):
    src = json.loads((EXAMPLES / "gripper.ocae").read_text())
    assert src["schema_version"] == 3 and "assumptions" not in src["project"]
    assert pio.SCHEMA_VERSION == 4 and 3 in pio.MIGRATIONS
    proj = pio.project_from_dict(src)
    assert proj.assumptions == [] and len(proj.assembly.joints) == 2 and len(proj.studies) == 3
    out = pio.project_to_dict(proj)
    assert out["schema_version"] == 4 and out["project"]["assumptions"] == []
    v1 = json.loads((EXAMPLES / "cantilever_beam.ocae").read_text())      # older files still load too
    assert v1["schema_version"] < 3 and pio.project_from_dict(v1).assumptions == []
    newer = dict(src, schema_version=5)
    with pytest.raises(pio.ProjectFormatError):
        pio.project_from_dict(newer)
    # ledger round trip through the file format
    proj.assumptions.append({"id": "A1", "topic": "material", "target": "Palm", "value": "X", "unit": "",
                             "reason": "r", "command": "c", "time": "t", "status": "assumed", "data": {}})
    p = pio.save_project(proj, tmp_path / "led.ocae")
    assert pio.load_project(p).assumptions == proj.assumptions
