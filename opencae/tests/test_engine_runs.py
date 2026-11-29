"""Run commands end to end, headless, with the real mesher and CalculiX: the gripper flow and the cantilever
example. Every number a reply cites is checked against the stored solver results. Coarse meshes where possible."""
import shutil
from pathlib import Path

import numpy as np
import pytest

from opencae.engine.engine import Engine

EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "projects"
DASH = "–"


def open_copy(tmp: Path, key: str) -> Engine:
    from opencae.app.session import Session
    shutil.copy(EXAMPLES / f"{key}.ocae", tmp / f"{key}.ocae")
    if (EXAMPLES / f"{key}_data").exists():
        shutil.copytree(EXAMPLES / f"{key}_data", tmp / f"{key}_data")
    s = Session()
    s.open(tmp / f"{key}.ocae")
    return Engine(s)


def study(eng, name):
    return next(st for st in eng.session.project.studies if st.name == name)


def solver_summary(eng, name) -> dict:
    """The summary recomputed from the stored result fields of a study (what CalculiX wrote)."""
    _, rs = eng.session.load_study_results(study(eng, name).id)
    assert rs is not None
    return rs.summary()


# ------------------------------------------------------------------------------------------------ gripper flow
@pytest.fixture(scope="module")
def flow(tmp_path_factory):
    """The whole gripper session of the brief, run once: {command: reply} and the engine."""
    eng = open_copy(tmp_path_factory.mktemp("gripper_flow"), "gripper")
    lines = ["assign material aluminium to palm", "assign mesh fine to left finger", "fix palm face largest",
             "load left finger face tip force=5N dir=-y", "run structural on left finger",
             "run structural on assembly", "run modal on palm"]
    return eng, {ln: eng.execute(ln) for ln in lines}


@pytest.mark.solver
def test_setup_commands_of_the_flow_succeed(flow):
    eng, rep = flow
    for ln in list(rep)[:4]:
        assert rep[ln].kind == "ok", (ln, rep[ln].text)
    assert before_untouched()


def before_untouched() -> bool:
    return not (EXAMPLES / "gripper_data").exists()


@pytest.mark.solver
def test_structural_on_left_finger_reports_the_solver_numbers(flow):
    eng, rep = flow
    r = rep["run structural on left finger"]
    name = f"structural {DASH} Left finger"
    assert r.kind == "ok" and r.data["study"] == name and "CalculiX" in r.text
    assert r.job["status"] == "done" and r.job["id"].startswith("J")
    sm = solver_summary(eng, name)
    assert r.data["max_von_mises"] == pytest.approx(sm["max_von_mises_nodal"], rel=1e-12)
    assert r.data["max_displacement"] == pytest.approx(sm["max_displacement"], rel=1e-12)
    assert r.data["max_von_mises"] > 0 and r.data["max_displacement"] > 0
    assert f"{sm['max_von_mises_nodal']:.5g} MPa" in r.text and f"{sm['max_displacement']:.5g} mm" in r.text
    assert r.data["safety_factor"] == pytest.approx(276.0 / sm["max_von_mises_nodal"], rel=1e-9)
    assert f"{r.data['safety_factor']:.4g}" in r.text
    # the fine mesh that was assigned was used; the reaction balances the 5 N load
    st = study(eng, name)
    diag = (4 ** 2 + 60 ** 2 + 10 ** 2) ** 0.5
    assert st.mesh_settings.size_max == pytest.approx(diag / 50, rel=1e-5) and r.data["elements"] > 2000
    from opencae.postprocessing.results import equilibrium_check
    eq = equilibrium_check({**sm, **st.results.summary})                # solver reactions balance the 5 N load
    assert eq["ok"] and eq["applied"] == pytest.approx([0.0, -5.0, 0.0])
    # the palm's support is not this component's: the finger's support was assumed, so the result is conditional
    assert [a.topic for a in r.assumptions] == ["support"] and r.data["conditional"] is True
    assert "Conditional result, based on 1 assumption: A1" in r.text
    assert "Conditional result" in st.notes and "A1" in st.notes
    assert f"show stress on Left finger" in r.chips and "report" in r.chips


@pytest.mark.solver
def test_structural_on_assembly_gives_one_row_per_component(flow):
    eng, rep = flow
    r = rep["run structural on assembly"]
    assert r.table is not None and [row[0] for row in r.table.rows] == ["Palm", "Left finger", "Right finger"]
    assert r.table.columns == ["component", "max von Mises MPa", "safety factor", "max displacement mm", "status",
                               "assumptions"]
    rows = {row[0]: row for row in r.table.rows}
    sm = solver_summary(eng, f"structural {DASH} Left finger")
    assert rows["Left finger"][1] == pytest.approx(sm["max_von_mises_nodal"])
    assert rows["Left finger"][3] == pytest.approx(sm["max_displacement"])
    assert rows["Left finger"][4] == "solved (conditional)" and rows["Left finger"][5] == "A1"
    # no load was given for the palm and the right finger: they are not run, and no number is invented
    for name in ("Palm", "Right finger"):
        assert rows[name][1] is None and rows[name][3] is None and "no load given" in rows[name][4]
    assert r.data["solved"] == ["Left finger"] and r.data["not_run"] == ["Palm", "Right finger"]
    assert {st.name for st in eng.session.project.studies} >= {f"structural {DASH} {n}" for n in rows}


@pytest.mark.solver
def test_modal_on_palm(flow):
    eng, rep = flow
    r = rep["run modal on palm"]
    name = f"modal {DASH} Palm"
    assert r.kind == "ok" and r.data["study"] == name
    sm = solver_summary(eng, name)
    assert r.data["frequencies_hz"] == pytest.approx(sm["frequencies_hz"]) and len(sm["frequencies_hz"]) == 10
    assert r.data["first_frequency_hz"] == pytest.approx(sm["frequencies_hz"][0]) and r.data["rigid_modes"] == 0
    assert f"{sm['frequencies_hz'][0]:.5g} Hz" in r.text
    # the support given with "fix palm" is used; mesh density and mode count were assumed
    assert [c.kind for c in study(eng, name).constraints] == ["fixed"]
    assert sorted(a.topic for a in r.assumptions) == ["mesh", "modes"]
    assert "Conditional result, based on 2 assumptions" in r.text


@pytest.mark.solver
def test_results_show_report_export_after_the_flow(flow, tmp_path):
    eng, _ = flow
    name = f"structural {DASH} Left finger"
    sm = solver_summary(eng, name)
    r = eng.execute("show stress on left finger")
    assert r.data["max"] == pytest.approx(sm["max_von_mises_nodal"]) and r.data["unit"] == "MPa"
    assert eng.view["field"] == "stress" and "A1" in r.text
    r = eng.execute("show displacement on left finger")
    assert r.data["max"] == pytest.approx(sm["max_displacement"]) and r.data["unit"] == "mm"
    r = eng.execute("show frequency on palm")
    assert len(r.table.rows) == 10
    assert eng.execute("show temperature on palm").kind == "err"         # no thermal result: said, not invented
    r = eng.execute("results")
    assert set(r.data["solved"]) == {name, f"modal {DASH} Palm"}
    r = eng.execute("results left finger")
    assert any(row[0] == name and row[3] == "solved (conditional)" for row in r.table.rows)
    out = tmp_path / "finger.html"
    r = eng.execute(f"report left finger to={out}")
    assert r.ok and out.exists() and "Conditional result" in out.read_text(encoding="utf-8")
    csv = tmp_path / "finger.csv"
    r = eng.execute(f"export csv left finger to={csv}")
    assert r.ok and len(csv.read_text().splitlines()) == r.data["nodes"] + 1
    st = eng.execute("status")
    assert len(st.data["jobs"]) >= 3 and all(j["status"] == "done" for j in st.data["jobs"])
    assert eng.execute("list jobs").table.rows[0][2] == "done"
    r = eng.execute("run structural on left finger")                     # nothing changed: not solved again
    assert r.ok and r.data["reused"] is True and "up to date" in r.text


# ------------------------------------------------------------------------------------------------ cantilever
@pytest.mark.solver
def test_cantilever_example_by_commands_matches_beam_theory(tmp_path):
    eng = open_copy(tmp_path, "cantilever_beam")
    r = eng.execute("list components")
    assert r.data["components"] == ["Cantilever beam"]
    r = eng.execute("results")                                           # the shipped results are readable
    assert r.data["solved"] == ["Static Structural"]
    assert eng.execute("assign mesh coarse to cantilever beam").ok
    r = eng.execute("run structural")                                    # one component: no "on ..." needed
    assert r.kind == "ok" and r.data["study"] == "Static Structural" and r.data["reused"] is False
    assert r.assumptions == [] and r.data["conditional"] is False       # everything was given
    sm = solver_summary(eng, "Static Structural")
    assert r.data["max_displacement"] == pytest.approx(sm["max_displacement"])
    # F L^3 / (3 E I) = 1000 * 200^3 / (3 * 200e3 * 20^4 / 12) = 1.0 mm (plus a little shear)
    assert r.data["max_displacement"] == pytest.approx(1.0, rel=0.05)
    assert r.data["safety_factor"] == pytest.approx(250.0 / sm["max_von_mises_nodal"])
    r = eng.execute("run modal on cantilever beam mesh=coarse modes=4")
    assert r.kind == "ok" and len(r.data["frequencies_hz"]) == 4 and r.data["rigid_modes"] == 0
    # first bending mode of a clamped-free steel bar 20 x 20 x 200: 1.875^2/(2 pi L^2) sqrt(E I / rho A) = 417 Hz
    assert r.data["first_frequency_hz"] == pytest.approx(417.0, rel=0.05)
    assert "supports of Static Structural are used" in r.text and r.assumptions == []


@pytest.mark.solver
def test_mesh_command_thermal_run_and_run_all(tmp_path):
    eng = open_copy(tmp_path, "gripper")
    r = eng.execute("mesh right finger mesh=coarse")
    assert r.ok and r.data["elements"] > 0 and r.job["status"] == "done"
    assert eng.execute("mesh info").table.rows[-1][-1] == "current"
    # thermal: a heat input is never assumed
    r = eng.execute("run thermal on palm")
    assert r.kind == "question" and "heat input" in r.text and r.data["why"] == "required"
    assert eng.execute("heat palm face top 5W").ok
    r = eng.execute("run thermal on palm mesh=coarse")
    assert r.kind == "ok" and sorted(a.topic for a in r.assumptions) == ["ambient temperature", "convection"]
    # 5 W leave through 5600 mm² at h = 10 W/m²K above 20 °C: mean surface temperature 20 + 5/(10*0.0056) = 109.3
    assert r.data["min_temperature_C"] < 20 + 5 / (10 * 0.0056) < r.data["max_temperature_C"]
    assert r.data["max_temperature_C"] - r.data["min_temperature_C"] < 2.0
    assert eng.execute("show temperature on palm").data["max"] == pytest.approx(r.data["max_temperature_C"])
    # all = structural + modal (+ motion); the right finger has a load, the motion part asks which study
    assert eng.execute("load right finger face tip force=2N dir=+x").ok
    r = eng.execute("run all on right finger mesh=coarse")
    rows = {row[0]: row for row in r.table.rows}
    assert rows["structural"][3] == "solved (conditional)" and rows["modal"][3] == "solved (conditional)"
    assert rows["motion"][3] == "solved"            # 2.0: the first motion study runs (the others are named)
    assert r.data["parts"]["modal"]["rigid_modes"] == 6               # free-free: assumed and labelled
    assert "modal support" in [a.topic for a in r.assumptions]


@pytest.mark.solver
def test_failed_solve_is_reported_not_hidden(tmp_path, monkeypatch):
    eng = open_copy(tmp_path, "gripper")
    eng.execute("load left finger face tip force=5N dir=-y")
    from opencae.app.session import Session

    def broken(self, *a, **k):
        raise RuntimeError("mesher crashed")
    monkeypatch.setattr(Session, "generate_mesh", broken)
    r = eng.execute("run structural on left finger mesh=coarse")
    assert r.kind == "err" and "mesher crashed" in r.text and "No result exists" in r.text
    assert not eng.session.project.studies[-1].results.completed


def test_missing_calculix_is_said_before_anything_is_created(tmp_path, monkeypatch):
    eng = open_copy(tmp_path, "gripper")
    monkeypatch.setattr(type(eng.session.backend), "executable", lambda self: "")
    n = len(eng.session.project.studies)
    r = eng.execute("run structural on left finger")
    assert r.kind == "err" and "CalculiX" in r.text and "not installed" in r.text
    assert len(eng.session.project.studies) == n


def test_run_errors(tmp_path):
    eng = open_copy(tmp_path, "gripper")
    assert eng.execute("run structural on thumb").kind == "err"
    assert eng.execute("run teleportation on palm").kind == "err"
    r = eng.execute("run structural")                                   # three components: which one?
    assert r.kind == "question" and "run structural on assembly" in r.choices
    r = eng.execute("run structural on palm")                           # no load: asked, never assumed
    assert r.kind == "question" and "never assumed" in r.text and r.data["missing"].startswith("load")
    assert len(eng.session.project.studies) == 3                        # the question left the project as it was


# ------------------------------------------------------------------------------------------------ fluid
def test_fluid_prepares_the_case_and_says_openfoam_is_missing(tmp_path):
    from opencae.cfd.openfoam.install import find_openfoam
    if find_openfoam() is not None:
        pytest.skip("OpenFOAM is installed here; this test covers the machine without it")
    eng = open_copy(tmp_path, "gripper")
    r = eng.execute("run fluid on assembly")
    assert r.kind == "err" and "OpenFOAM" in r.text and "not installed" in r.text
    assert "opencae setup openfoam" in r.text and "no flow result" in r.text
    assert r.data["solver_missing"] == "openfoam"
    st = study(eng, f"fluid {DASH} assembly")                            # the domain and the study exist
    assert st.analysis.analysis_type == "cfd_incompressible" and not st.results.completed
    dom = eng.session.bodies[st.analysis_body_ids()[0]]
    assert dom.bbox[0][0] < -40 and dom.bbox[1][0] > 40                  # a box around the gripper
    inlet = next(x for x in st.loads if x.kind == "velocity_inlet")
    assert inlet.params["magnitude"] == 1.0
    case = Path(r.data["case"])                                         # the OpenFOAM case was written
    assert (case / "system" / "controlDict").exists() and (case / "0").is_dir()
    topics = {a.topic: a for a in r.assumptions}
    assert set(topics) == {"fluid", "inlet speed", "flow direction", "flow model"}
    assert topics["inlet speed"].value == 1.0 and "IMPORTANT: the inlet speed" in r.text
    assert topics["flow model"].value == "laminar" and "Reynolds number" in topics["flow model"].reason
    assert eng.execute("results").data["solved"] == []                  # nothing was faked
    # given inputs are not assumed; a changed assumption is applied to the study
    assert eng.execute("change assumption A2 to 3m/s").ok and inlet.params["magnitude"] == 3.0
    assert eng.execute("change assumption A1 to water").ok and st.analysis.fluid_density == pytest.approx(998.2)
    r2 = eng.execute("run fluid on left finger speed=40m/s dir=-y fluid=air model=sst")
    assert r2.kind == "err" and r2.assumptions == [] and r2.data["setup"]["direction"] == "-y"
    assert eng.execute("run fluid on palm speed=0").kind == "err"


# ------------------------------------------------------------------------------------------------ motion
def test_run_motion_through_the_runner(tmp_path):
    pytest.importorskip("mujoco")
    eng = open_copy(tmp_path, "gripper")
    assert eng.execute("fix palm face bottom").ok
    eng.session.set_active_study(study(eng, f"structural {DASH} Palm").id)
    r = eng.execute("run motion")                 # three motion studies, none active: the first runs, others named
    assert r.ok and r.data["study"] == "A - prescribed closing" and "Others:" in r.text
    r = eng.execute('run motion on "A - prescribed closing"')
    assert r.ok and r.data["study"] == "A - prescribed closing" and r.job["status"] == "done"
    st = study(eng, "A - prescribed closing")
    assert st.results.completed and r.data["instants"] > 10 and r.data["duration_s"] > 0
    from opencae.mbd import MBDResult
    res = MBDResult.load(eng.session.data_dir / st.results.directory)
    hinge = eng.session.project.assembly.joints[0]
    assert r.data["peak_joint_effort"][hinge.name] == pytest.approx(float(np.abs(res.joint_effort[hinge.id]).max()))
    assert eng.execute("run motion on latest").data["study"] == "C - static hold with fingertip load"
    assert eng.execute("run motion on Z - nothing").kind == "err"
    eng.execute("new empty")
    assert eng.execute("run motion").kind == "err"
