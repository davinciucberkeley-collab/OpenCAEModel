"""General commands without a solver: project, model, materials, mesh settings, supports and loads, session.
Every command has its happy path and an error path. Works on a private copy of the gripper example."""
import json
import shutil
from pathlib import Path

import pytest

from opencae.engine.engine import Engine

EXAMPLES = Path(__file__).resolve().parents[1] / "examples" / "projects"


@pytest.fixture
def eng(tmp_path):
    from opencae.app.session import Session
    dst = tmp_path / "gripper.ocae"
    shutil.copy(EXAMPLES / "gripper.ocae", dst)
    s = Session()
    s.open(dst)
    return Engine(s)


def study(eng, name):
    return next(st for st in eng.session.project.studies if st.name == name)


def body_id(eng, name):
    return next(b.id for b in eng.session.bodies.values() if b.name == name)


# ------------------------------------------------------------------------------------------------ project
def test_new_open_save_examples(eng, tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    before = (EXAMPLES / "gripper.ocae").read_bytes()
    r = eng.execute("examples")
    assert r.ok and "gripper" in r.data["examples"] and "open gripper" in r.chips
    r = eng.execute("open gripper")                              # by name: a private copy is opened
    assert r.ok and "Two-finger gripper" in r.text
    assert str(tmp_path / "home") in r.data["path"] and eng.session.path != EXAMPLES / "gripper.ocae"
    assert eng.execute("open cantilever beam").ok and eng.session.project.name == "Cantilever beam"
    assert eng.execute("open no_such_thing_xyz").kind == "err"
    r = eng.execute("new bracket check")
    assert r.ok and eng.session.project.name == "bracket check" and eng.session.path is None
    assert eng.execute("new x units=furlongs").kind == "err"
    assert eng.execute("save").kind == "err"                     # no file yet
    out = tmp_path / "saved" / "mine.ocae"
    r = eng.execute(f"save as {out}")
    assert r.ok and out.exists() and json.loads(out.read_text())["schema_version"] == 4
    assert eng.execute("save").ok
    assert eng.execute(f"open {out}").ok and eng.session.project.name == "bracket check"
    assert (EXAMPLES / "gripper.ocae").read_bytes() == before     # shipped example untouched
    assert not (EXAMPLES / "gripper_data").exists()


def test_import_step_and_bad_files(eng, tmp_path):
    step = tmp_path / "part.step"
    eng.session.export_geometry(step, [body_id(eng, "Left finger")])
    assert eng.execute("new imported").ok
    r = eng.execute(f"import {step}")
    assert r.ok and len(r.data["components"]) == 1
    assert eng.execute("list components").data["components"] == r.data["components"]
    assert eng.execute("undo").ok and eng.execute("list components").data["components"] == []
    assert "not found" in eng.execute(f"import {tmp_path / 'nothing.step'}").text
    bad = tmp_path / "notes.txt"
    bad.write_text("x")
    assert eng.execute(f"import {bad}").kind == "err"


# ------------------------------------------------------------------------------------------------ model
def test_list_info_faces(eng):
    r = eng.execute("list components")
    assert r.data["components"] == ["Palm", "Left finger", "Right finger"] and r.table.rows[0][-1] == "grounded"
    assert eng.execute("components").data["components"] == r.data["components"]
    assert len(eng.execute("list studies").table.rows) == 3
    r = eng.execute("list faces of left finger")
    assert r.data["faces"] == 6 and r.table.rows[3][2] == pytest.approx(40.0)
    assert eng.execute("faces of palm").data["faces"] == 6
    assert eng.execute("list materials").ok and eng.execute("list assumptions").ok and eng.execute("list jobs").ok
    assert eng.execute("list joints").ok
    assert eng.execute("list unicorns").kind == "err"
    r = eng.execute("info left finger")
    assert r.data["volume"] == pytest.approx(2400.0) and "Aluminium" in r.data["material"]
    mass = next(row[1] for row in r.table.rows if row[0] == "mass")
    assert mass.startswith("0.00648 kg")                          # 2400 mm³ x 2700 kg/m³
    assert len(eng.execute("info assembly").table.rows) == 3
    assert eng.execute("info A - prescribed closing").ok
    assert eng.execute("info nothing here").kind == "err"


def test_rename_select_hide_show(eng):
    r = eng.execute("rename left finger to Finger A")
    assert r.ok and eng.execute("list components").data["components"][1] == "Finger A"
    assert eng.session.project.assembly.components[1].name == "Finger A"
    assert eng.execute("rename palm to Finger A").kind == "err"             # name taken
    assert eng.execute("undo").ok and eng.execute("info left finger").ok
    assert eng.execute("rename B - torque-driven to torque case").ok
    assert any(st.name == "torque case" for st in eng.session.project.studies)
    r = eng.execute("select palm and left finger")
    assert r.data["selection"] == ["Palm", "Left finger"] and len(eng.selection) == 2
    assert eng.execute("select thumb").kind == "err"
    assert eng.execute("hide palm").ok
    assert eng.session.project.geometry.hidden_bodies == [body_id(eng, "Palm")]
    assert eng.execute("show palm").ok and eng.session.project.geometry.hidden_bodies == []
    assert eng.execute("hide thumb").kind == "err" and eng.execute("show thumb").kind == "err"


# ------------------------------------------------------------------------------------------------ materials
def test_assign_define_and_list_materials(eng):
    p = eng.session.project
    r = eng.execute("assign material steel to palm")
    assert r.ok and r.data["material_id"] == "mat_steel" and "example handbook values" in r.text
    assert all(p.material_for_body(body_id(eng, "Palm"), st).id == "mat_steel" for st in p.studies)
    r = eng.execute("assign material petg to left finger and right finger")      # from the built-in library
    assert r.ok and p.material_by_id("db_petg_um") is not None
    assert eng.execute("assign material titanium to assembly").data["targets"] == ["Palm", "Left finger",
                                                                                 "Right finger"]
    assert eng.execute("assign material unobtainium to palm").kind == "err"
    assert eng.execute("assign material steel to thumb").kind == "err"
    assert eng.execute("assign material pla to palm").kind == "question"          # several PLA: ask
    r = eng.execute("define material MyAlu E=70GPa nu=0.33 rho=2700 yield=250MPa k=160")
    assert r.ok and r.data["E"] == pytest.approx(70e9) and r.data["yield"] == pytest.approx(250e6)
    p = eng.session.project
    m = next(x for x in p.materials if x.name == "MyAlu")
    assert m.thermal_conductivity == 160 and m.is_example is False
    assert eng.execute("assign material MyAlu to palm").data["material"] == "MyAlu"
    r = eng.execute("define material Half E=2e9")                                 # nothing is guessed
    assert r.kind == "err" and "nu" in r.text and "rho" in r.text
    assert eng.execute("define material Bad E=2e9 nu=0.7 rho=1000").kind == "err"
    r = eng.execute("define material Soft E=1e9 nu=0.4 rho=1100")
    assert r.ok and "no yield strength" in r.text
    r = eng.execute("materials")
    assert "MyAlu" in r.data["materials"] and len(r.data["materials"]) > 8
    steels = eng.execute("materials steel").data["materials"]
    assert steels[0] == "Structural steel (example, S235/ASTM A36-like)"
    assert {"AISI 1045 steel", "AISI 4340 steel"} <= set(steels)        # machining steels (Johnson-Cook data)
    assert eng.execute("materials kryptonite").kind == "err"


# ------------------------------------------------------------------------------------------------ mesh
def test_assign_mesh_levels_sizes_and_info(eng):
    r = eng.execute("assign mesh fine to left finger")
    st = study(eng, "structural – Left finger")
    diag = (4 ** 2 + 60 ** 2 + 10 ** 2) ** 0.5
    assert r.ok and st.mesh_settings.size_max == pytest.approx(diag / 50, rel=1e-5)
    assert eng.execute("assign mesh medium to left finger").data["size"] == pytest.approx(diag / 25, rel=1e-5)
    assert eng.execute("assign mesh coarse order=1 to left finger").data["order"] == 1
    assert st.mesh_settings.size_max == pytest.approx(diag / 12, rel=1e-5) and st.mesh_settings.element_order == 1
    assert eng.execute("assign mesh 2mm to palm").data["size"] == pytest.approx(2.0)
    assert eng.execute("assign mesh 0.5cm to palm").data["size"] == pytest.approx(5.0)
    assert len(eng.execute("assign mesh coarse to assembly").data["rows"]) == 3
    assert eng.execute("assign mesh superfine to palm").kind == "err"
    assert eng.execute("assign mesh 5N to palm").kind == "err"
    assert eng.execute("assign mesh fine order=3 to palm").kind == "err"
    assert eng.execute("assign mesh fine to thumb").kind == "err"
    r = eng.execute("mesh info")
    assert r.ok and {row[0] for row in r.table.rows} >= {"structural – Left finger", "structural – Palm"}
    assert all(row[-1] == "not meshed" for row in r.table.rows)
    # a later study of the same component keeps the density
    from opencae.engine.engine import Ctx
    ctx = Ctx(eng, "x")
    modal, created = ctx.study_for("modal", ctx.resolve("palm"))
    assert created and modal.name == "modal – Palm" and modal.mesh_settings.size_max > 0


# ------------------------------------------------------------------------------------------------ loads
def test_fix_load_pressure_gravity_remove(eng):
    r = eng.execute("fix palm face largest")
    assert r.ok and r.data["study"] == "structural – Palm" and "share the largest area" in r.text
    st = study(eng, "structural – Palm")
    assert st.constraints[0].kind == "fixed" and st.constraints[0].targets[0].index == r.data["faces"][0] - 1
    assert eng.execute("fix palm face 9").kind == "err" and eng.execute("fix thumb face 1").kind == "err"
    r = eng.execute("load left finger face tip force=5N dir=-y")
    fst = study(eng, "structural – Left finger")
    ld = fst.loads[0]
    assert r.ok and ld.params["magnitude"] == 5.0 and ld.params["direction"] == [0.0, -1.0, 0.0]
    assert ld.targets[0].signature["centroid"][1] == pytest.approx(60.0)          # the far end
    assert eng.execute("load left finger face tip force=1kN dir=0,0,-1").data["force_N"] == 1000.0
    for bad in ("load left finger face tip dir=-y", "load left finger face tip force=5N",
                "load left finger force=5N dir=-y", "load left finger face tip force=5mm dir=-y",
                "load left finger face tip force=5N dir=sideways", "load left finger face tip force=0 dir=-y"):
        rep = eng.execute(bad)
        assert rep.kind == "err", bad
    assert "never assumed" in eng.execute("load left finger face tip dir=-y").text
    assert len(fst.loads) == 2
    r = eng.execute("pressure palm face top 0.2MPa")
    assert r.ok and st.loads[0].kind == "pressure" and st.loads[0].params["magnitude"] == pytest.approx(0.2)
    assert eng.execute("pressure palm face top 150kPa").data["pressure_Pa"] == pytest.approx(150e3)
    assert eng.execute("pressure palm face top 5N").kind == "err"
    r = eng.execute("gravity on on palm")                       # no direction given: -z, recorded
    g = next(x for x in st.loads if x.kind == "gravity")
    assert r.ok and g.params["direction"] == [0.0, 0.0, -1.0] and g.params["magnitude"] == pytest.approx(9806.65)
    assert [a.topic for a in r.assumptions] == ["gravity direction"]
    assert eng.execute("change assumption A1 to -y").ok and g.params["direction"] == [0.0, -1.0, 0.0]
    assert eng.execute("gravity off on palm").ok and not [x for x in st.loads if x.kind == "gravity"]
    assert eng.execute("gravity sideways").kind == "err"
    rows = eng.execute("loads").data["rows"]
    assert ["structural – Left finger", "load", "Force 1", "force", "Left finger face 4",
            "5 N towards -y"] in rows
    assert eng.execute("remove load Force 2").ok and len(fst.loads) == 1
    assert eng.execute("remove load Force 99").kind == "err"
    assert eng.execute("remove support Fixed support").ok and not st.constraints
    assert eng.execute("undo").ok and len(study(eng, "structural – Palm").constraints) == 1
    assert eng.execute("redo").ok and not study(eng, "structural – Palm").constraints


def test_fix_without_a_face_is_an_assumption(eng):
    r = eng.execute("fix palm")
    assert r.ok and [a.topic for a in r.assumptions] == ["support"]
    assert study(eng, "structural – Palm").constraints[0].name == "Fixed support (assumed)"
    r = eng.execute("fix palm face bottom")                     # the person's support replaces the assumed one
    st = study(eng, "structural – Palm")
    assert "replaces the assumed support (A1)" in r.text and [c.name for c in st.constraints] == ["Fixed support"]
    assert eng.ledger.get("A1").status == "overridden"


def test_thermal_conditions(eng):
    r = eng.execute("temperature palm face bottom 20C")
    st = study(eng, "thermal – Palm")
    assert r.ok and st.constraints[0].kind == "temperature" and st.constraints[0].params["value"] == 20.0
    assert eng.execute("temperature left finger face base 300K").data["temperature_C"] == pytest.approx(26.85)
    assert eng.execute("temperature palm 20C").kind == "err"            # the face is needed
    assert eng.execute("temperature palm face top hot").kind == "err"
    r = eng.execute("heat palm face top 5W")
    assert r.ok and st.loads[0].kind == "heat_power" and st.loads[0].params["magnitude"] == 5.0
    r = eng.execute("heat left finger 2W")                              # no face: spread over the volume
    lst = study(eng, "thermal – Left finger")
    q = lst.loads[0].params["magnitude"]
    assert lst.loads[0].kind == "heat_generation" and q * 2400e-9 == pytest.approx(2.0)
    assert eng.execute("heat palm face top 5N").kind == "err"
    r = eng.execute("convection palm h=25 T=30C")
    conv = next(x for x in st.loads if x.kind == "convection")
    assert r.ok and conv.params == {"film": 25.0, "ambient": 30.0}
    assert len(conv.targets) == 4                                        # 6 faces minus heated and fixed-T faces
    assert eng.execute("convection palm h=25").kind == "err" and eng.execute("convection palm h=0 T=20C").kind == "err"


# ------------------------------------------------------------------------------------------------ session
def test_set_get_undo_redo(eng):
    assert eng.execute("get finger thickness").data["value"] == 4.0
    r = eng.execute("set finger thickness to 5 mm")
    assert r.ok and r.data == {**r.data, "value": 5.0, "old": 4.0}
    lf = eng.session.bodies[body_id(eng, "Left finger")]
    assert lf.bbox[1][0] - lf.bbox[0][0] == pytest.approx(5.0)
    assert eng.execute("undo").data["undone"] == "set finger thickness"
    assert eng.execute("get finger thickness").data["value"] == 4.0
    assert eng.execute("redo").ok and eng.execute("get finger thickness").data["value"] == 5.0
    assert eng.execute("set finger thickness to -1").kind == "err"
    assert eng.execute("set finger thickness to 5N").kind == "err"
    assert eng.execute("set warp factor 9").kind == "err"
    assert eng.execute("set threads 3").ok and eng.session.study.analysis.threads == 3
    assert eng.execute("set threads many").kind == "err"
    assert eng.execute("set assume ask").ok and eng.assume_mode == "ask"
    assert eng.execute("get assume").data["value"] == "ask"
    assert eng.execute("assume sometimes").kind == "err"
    assert eng.execute("get").ok and eng.execute("get warp factor").kind == "err"
    e2 = Engine(eng.session)
    assert e2.execute("undo").kind == "info" and e2.execute("redo").kind == "info"


def test_status_and_stop_without_jobs(eng):
    r = eng.execute("status")
    assert r.ok and r.data["jobs"] == [] and r.data["assume"] == "auto"
    assert eng.execute("stop").kind == "info"
    assert eng.execute("results").kind == "info" and eng.execute("results").data["solved"] == []
    assert eng.execute("report").kind == "err" and eng.execute("export csv").kind == "err"
    assert eng.execute("show stress on palm").kind == "err"


def test_saving_over_a_1_0_project_keeps_a_1_0_readable_copy(tmp_path):
    """OpenCAE 1.0 refuses schema 4 files. Saving a 1.0 (schema 3) project in 2.0 keeps the old file as a backup
    next to it, once."""
    import json
    from opencae.project import io
    from opencae.project.model import Project
    p = tmp_path / "part.ocae"
    doc = io.project_to_dict(Project(name="part"))
    doc["schema_version"] = 3
    doc["project"].pop("assumptions", None)
    p.write_text(json.dumps(doc))
    io.save_project(io.load_project(p), p)
    backup = tmp_path / "part.v3-backup.ocae"
    assert backup.is_file() and json.loads(backup.read_text())["schema_version"] == 3
    assert json.loads(p.read_text())["schema_version"] == io.SCHEMA_VERSION
    backup.write_text("keep")
    io.save_project(io.load_project(p), p)          # already v4: no new backup, the old one untouched
    assert backup.read_text() == "keep"
