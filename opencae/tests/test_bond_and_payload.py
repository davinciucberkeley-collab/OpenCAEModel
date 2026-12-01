"""bond (parts glued across a gap, solved as one model), stress by part, and apply load (payload in motion)."""
import os
from pathlib import Path

import pytest

pytest.importorskip("OCP")


def _write_step(path: Path, parts: dict) -> Path:
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    doc = TDocStd_Document(TCollection_ExtendedString("t"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    for name, shp in parts.items():
        lab = st.AddShape(shp, False)
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(name))
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.Transfer(doc, STEPControl_AsIs)
    assert w.Write(str(path)) == IFSelect_RetDone
    return path


def _box(x0, y0, z0, dx, dy, dz):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), dx, dy, dz).Shape()


@pytest.fixture()
def eng(tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from opencae.engine.engine import Engine
    return Engine()


@pytest.mark.solver
def test_bond_across_a_gap_solves_as_one(eng, tmp_path):
    if not eng.session.backend.executable():
        pytest.skip("CalculiX not installed")
    step = _write_step(tmp_path / "two.step", {"Holder": _box(0, 0, 0, 20, 10, 10),
                                              "Beam": _box(20.3, 0, 0, 40, 10, 10)})   # 0.3 mm gap
    assert eng.execute(f'import "{step}"').ok
    assert eng.execute("define material Al E=70GPa nu=0.33 rho=2700 yield=200MPa").ok
    assert eng.execute("assign material Al to assembly").ok
    assert eng.execute("fix Holder face -x").ok                                   # before the bond: moved into it
    r = eng.execute("bond assembly gap=0.2mm")
    assert r.kind == "err"                                                         # 0.3 mm gap is not bridged
    r = eng.execute("bond assembly gap=0.5mm")
    assert r.ok, r.text
    assert r.data["bonds"] == 1 and "Fixed support" in r.text
    row = r.table.rows[0]
    assert row[0] == "Holder" and row[1] == "Beam" and abs(row[2] - 0.3) < 1e-6
    assert eng.execute("load Beam face +x force=100N dir=-z").ok
    names = {row[2] for row in eng.execute("loads").table.rows}
    assert {"Fixed support", "Force 1"} <= names
    r = eng.execute("run structural on assembly mesh=coarse")
    assert r.ok, r.text
    assert "bonded" in r.text
    r = eng.execute("stress by part")
    parts = {row[0]: row for row in r.table.rows}
    assert set(parts) == {"Holder", "Beam"}
    assert parts["Beam"][5] > parts["Holder"][5] > 0                              # the beam deflects, held by the bond
    # cantilever check: tip deflection of the beam + holder within a factor of the beam formula
    E, I, L = 70e3, 10 * 10 ** 3 / 12, 60.3
    assert 0.5 < parts["Beam"][5] / (100 * L ** 3 / (3 * E * I)) < 2.0
    s = eng.execute("show stress on Beam")
    assert "Beam (in" in s.text and "Safety factor of Beam" in s.text
    assert eng.execute("bonds").ok
    assert eng.execute("unbond all").ok
    assert eng.execute("bonds").kind == "info"


def test_apply_load_enters_the_motion(eng, tmp_path):
    step = _write_step(tmp_path / "arm.step", {"Base": _box(-10, -10, 0, 20, 20, 10),
                                              "Link": _box(-5, -5, 10, 100, 10, 5)})
    assert eng.execute(f'import "{step}"').ok
    assert eng.execute("define material Al E=70GPa nu=0.33 rho=2700 yield=200MPa").ok
    assert eng.execute("assign material Al to assembly").ok
    assert eng.execute("ground Base").ok
    assert eng.execute("add joint revolute between Base and Link axis=y at=0,0,12 name=J1").ok
    assert eng.execute("drive J1 angle 0 to 0deg in 0.2s").ok
    assert eng.execute("motion settings duration=0.2 gravity=off").ok
    r = eng.execute("apply load Link at 90,0,12 force=2N dir=-z name=Payload")
    assert r.ok, r.text
    assert eng.execute("apply load Link at 90,0,12 dir=-z").kind == "err"          # a load is never assumed
    rows = eng.execute("applied loads").table.rows
    assert rows[0][0] == "Payload" and rows[0][3] == "0, 0, -2"
    r = eng.execute("run motion")
    assert r.ok, r.text
    effort = float(r.text.split("largest joint effort ")[1].split(" ")[0])
    assert effort == pytest.approx(2 * 0.090, rel=0.05)                            # 2 N at 90 mm from the axis
    assert eng.execute("remove applied load Payload").ok
    assert eng.execute("applied loads").table.rows == []


@pytest.mark.solver
def test_conditions_on_bonded_parts_go_to_the_bonded_study(eng, tmp_path):
    """A support asked for during the run (answered with fix ...) lands in the bonded study, and one left on a
    part's own study is moved in at the next run - the question does not come back."""
    if not eng.session.backend.executable():
        pytest.skip("CalculiX not installed")
    step = _write_step(tmp_path / "two.step", {"Holder": _box(0, 0, 0, 20, 10, 10),
                                              "Beam": _box(20.3, 0, 0, 40, 10, 10)})
    assert eng.execute(f'import "{step}"').ok
    assert eng.execute("assume ask").ok
    assert eng.execute("define material Al E=70GPa nu=0.33 rho=2700 yield=200MPa").ok
    assert eng.execute("assign material Al to assembly").ok
    assert eng.execute("bond assembly gap=0.5mm").ok
    assert eng.execute("load Beam face +x force=100N dir=-z").ok
    r = eng.execute("run structural on assembly mesh=coarse")
    assert r.kind == "question" and "no support" in r.text
    r = eng.execute("fix Holder face -x")
    assert r.ok and "bonded parts" in r.text
    r = eng.execute("run structural on assembly mesh=coarse")
    assert r.ok and "solved" in r.text, r.text
    # a support left on a part's own study (as an older version put it) is moved in
    from opencae.engine.cmd_bond import bonded_study
    from opencae.engine.cmd_loads import add_fixed
    p = eng.session.project
    sb = bonded_study(p)
    holder = next(b for b in eng.session.bodies.values() if b.name == "Holder")
    own = eng.session.new_study("Holder alone", "linear_static", [holder.id], activate=False)
    sb.constraints = []
    add_fixed(None, own, holder, [0])
    r = eng.execute("run structural on assembly mesh=coarse")
    assert r.ok and "Moved into" in r.text, r.text
    assert any(c.kind == "fixed" for c in sb.constraints) and not own.constraints


@pytest.mark.solver
def test_bond_ties_only_where_the_faces_meet(eng, tmp_path):
    """A short clamp on a long beam: the beam's face runs the whole length in the plane of the clamp face, so a
    tie over the whole face would glue the free span too. Only the overlap may be tied (a cantilever results)."""
    if not eng.session.backend.executable():
        pytest.skip("CalculiX not installed")
    step = _write_step(tmp_path / "clamp.step", {"Clamp": _box(0, 0, 10.1, 20, 10, 10),     # 0.1 mm gap above
                                                "Beam": _box(0, 0, 0, 200, 10, 10)})
    assert eng.execute(f'import "{step}"').ok
    assert eng.execute("define material Al E=70GPa nu=0.33 rho=2700 yield=200MPa").ok
    assert eng.execute("assign material Al to assembly").ok
    assert eng.execute("fix Clamp face +z").ok
    assert eng.execute("bond assembly gap=0.3mm").ok
    assert eng.execute("load Beam face +x force=10N dir=-z").ok
    r = eng.execute("run structural on assembly mesh=3mm")
    assert r.ok, r.text
    parts = {row[0]: row for row in eng.execute("stress by part").table.rows}
    E, I, L = 70e3, 10 * 10 ** 3 / 12, 180.0
    beam_formula = 10 * L ** 3 / (3 * E * I)                                     # 0.33 mm
    assert 0.5 < parts["Beam"][5] / beam_formula < 2.0


def test_faces_near_a_point(eng, tmp_path):
    step = _write_step(tmp_path / "Beam.step", {"Beam": _box(0, 0, 0, 200, 10, 10)})
    assert eng.execute(f'import "{step}"').ok
    r = eng.execute("load Beam face near(200,5,5,3) force=1N dir=-z")
    assert r.ok, r.text
    r = eng.execute("load Beam face near(500,5,5,3) force=1N dir=-z")
    assert r.kind == "err" and "within" in r.text
