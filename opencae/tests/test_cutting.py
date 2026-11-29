"""Orthogonal cutting: Johnson-Cook data, Merchant hand estimate, CAD reading, the 2-D explicit solver, commands."""
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from opencae.cutting import explicit2d as X
from opencae.cutting import materials as JC
from opencae.cutting import mechanics as ME

HERE = Path(__file__).parent


def test_johnson_cook_flow_stress():
    m = JC.find("1045")
    assert m.name == "AISI 1045 steel" and "Jaspers" in m.source
    assert float(m.flow_stress(0.0)) == pytest.approx(553.1e6)                       # A at zero strain
    assert float(m.flow_stress(1.0)) == pytest.approx((553.1 + 600.8) * 1e6)          # A + B at eps = 1
    assert float(m.flow_stress(0.0, rate=math.e)) == pytest.approx(553.1e6 * (1 + 0.0134))
    Th = m.T_room + 0.5 * (m.T_melt - m.T_room)
    assert float(m.flow_stress(0.0, T=Th)) == pytest.approx(553.1e6 * 0.5)            # m = 1
    assert JC.find("copper").name == "OFHC copper" and JC.find("unobtainium") is None


def test_merchant_relations():
    m = JC.find("1045")
    e = ME.merchant(m, 0.1e-3, 1e-3, 2.0, 5.0, 0.3)
    a, b, phi = math.radians(5), math.atan(0.3), math.radians(e["shear_angle_deg"])
    assert phi == pytest.approx(math.pi / 4 + a / 2 - b / 2)
    assert e["Ft_N"] / e["Fc_N"] == pytest.approx(math.tan(b - a))                     # force circle
    assert e["chip_ratio"] == pytest.approx(math.sin(phi) / math.cos(phi - a))
    assert e["chip_thickness_mm"] == pytest.approx(0.1 / e["chip_ratio"])
    assert e["specific_cutting_energy_N_mm2"] == pytest.approx(e["Fc_N"] / 0.1)
    assert 100 < e["Fc_N"] < 250 and e["shear_plane_temperature_C"] > 100              # steel, d = 0.1 mm
    assert any("Merchant" in a for a in e["assumptions"])


@pytest.fixture(scope="module")
def step_file(tmp_path_factory):
    pytest.importorskip("OCP")
    out = tmp_path_factory.mktemp("cut") / "cutting_assembly.step"
    r = subprocess.run([sys.executable, str(HERE / "data" / "make_cutting_step.py"), str(out)],
                       capture_output=True, text=True, timeout=120)
    assert out.is_file(), r.stderr[-2000:]
    return out


def test_setup_read_from_the_cad(step_file, tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    from opencae.engine.engine import Engine
    from opencae.cutting import geometry as GEO
    eng = Engine()
    assert eng.execute(f'import "{step_file.as_posix()}"').ok
    bodies = list(eng.session.bodies.values())
    work = max(bodies, key=lambda b: (b.bbox[1] - b.bbox[0]).prod())
    tool = next(b for b in bodies if b.id != work.id)
    g = GEO.read_setup(work, tool, 1e-3)
    f = g["found"]
    assert f["length"] == pytest.approx(3e-3) and f["height"] == pytest.approx(1e-3) and f["width"] == pytest.approx(1e-3)
    assert f["rake_deg"] == pytest.approx(5.0, abs=0.05) and f["clearance_deg"] == pytest.approx(4.0, abs=0.05)
    assert f["edge_radius"] == pytest.approx(0.02e-3, rel=0.03)
    assert 0.097e-3 < f["depth"] <= 0.1e-3 and f["direction"] == "-x" and not g["missing"]


def _small(**kw):
    base = dict(length=0.8e-3, height=0.3e-3, depth=0.1e-3, width=1e-3, cut_length=0.4e-3, elements_per_depth=4,
                quality="quick", frames=6)
    base.update(kw)
    return X.CutSetup(**base)


def test_nothing_moves_without_contact(monkeypatch):
    orig = X.tool_polygon
    monkeypatch.setattr(X, "tool_polygon", lambda s, n_arc=10: orig(s, n_arc) + np.array([5e-3, 0.0]))
    r = X.run(JC.find("1045"), _small(cut_length=0.05e-3))
    assert r["final"]["ep"].max() == 0.0 and r["final"]["vm"].max() == 0.0
    assert np.abs(r["final"]["x"] - r["nodes0"]).max() == 0.0


@pytest.mark.slow
def test_chip_forms_with_plausible_forces():
    mat = JC.find("1045")
    s = _small(quality="standard")
    r = X.run(mat, s)
    m = r["summary"]
    est = ME.merchant(mat, s.depth, s.width, s.speed, s.rake_deg, s.mu)
    assert m["status"] == "finished"
    assert 0.6 < m["cutting_force_N"] / est["Fc_N"] < 1.4           # same order as the hand estimate
    assert m["thrust_force_N"] > 0 and m["cutting_force_N"] > m["thrust_force_N"]
    assert m["chip_ratio"] < 1.0 and 10 < m["shear_angle_deg"] < 45   # the chip is thicker than the cut
    assert m["max_plastic_strain"] > 0.5 and m["max_temperature_C"] > 100
    c0 = r["nodes0"][r["elems"]].mean(1)
    deep = c0[:, 1] < s.height - 2.5 * s.depth                         # far below the cut: elastic
    assert r["final"]["ep"][deep].max() < 0.002
    assert m["kinetic_to_plastic_energy"] < 0.1                        # quasi-static despite the mass scaling
    assert 0.25 < m["plastic_work_share"] < 1 and 0 < m["friction_work_share"] < 1
    assert m["deleted_on_cut_line"] > 0
    rel = m["reliability"]
    assert rel["verdict"] in ("indicative", "questionable")            # never "verified"
    assert any("RESULT IS indicative" in x for x in m["limitations"])


@pytest.mark.slow
def test_commands_estimate_run_and_report(step_file, tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    from opencae.engine.engine import Engine
    eng = Engine()
    assert eng.execute(f'import "{step_file.as_posix()}"').ok
    r = eng.execute("cutting estimate")
    assert r.ok and r.table is not None
    topics = {a.topic for a in r.assumptions}
    assert {"cutting speed", "tool-chip friction", "cutting material (Johnson-Cook)"} <= topics  # labelled
    r = eng.execute("run cutting material=1045 speed=2m/s mu=0.3 mesh=coarse length=0.2mm quality=quick")
    assert r.kind in ("ok", "warn") and "INDICATIVE" in r.text, r.text
    page = Path(r.data["report"])
    assert page.is_file() and (page.parent / "fields.png").is_file() and (page.parent / "cutting.npz").is_file()
    assert str(tmp_path / "home") in str(page)                          # unsaved project: kept in the user folder
    assert r.data["summary"]["cutting_force_N"] > 0 and "Merchant" in page.read_text()
    assert eng.execute("show cutting").ok
    assert eng.execute("run cutting material=unobtainium").kind == "err"
    assert eng.execute("cutting materials").ok


def test_setup_steps_drive_the_cutting_model(step_file, tmp_path, monkeypatch):
    """Materials, cutting mesh, supports (fix / displace on the workpiece) and tool motion given as separate
    commands reach the cutting model; nothing among them is assumed once given."""
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    from opencae.engine.engine import Engine
    eng = Engine()
    assert eng.execute(f'import "{step_file.as_posix()}"').ok
    names = [c[0] for c in eng.execute("list components").table.rows]
    work = next(n for n in names if "Workpiece" in n or n.endswith("-1"))
    tool = next(n for n in names if n != work)
    assert eng.execute(f'assign material "AISI 1045 steel" to "{work}"').ok
    assert eng.execute(f'assign material "Tungsten carbide WC-Co (example, cutting tool)" to "{tool}"').ok
    assert eng.execute("cutting mesh 0.02mm").ok
    assert eng.execute(f'displace "{work}" face -y uy=0').ok                       # roller support at the bottom
    assert eng.execute(f'fix "{work}" face -x').ok
    assert eng.execute(f'fix "{work}" face +y').ok                                 # the cut surface: ignored
    assert eng.execute("tool motion speed=180m/min mu=0.4 length=0.3mm").ok
    assert eng.execute("tool motion speed=0m/s").kind == "err"
    r = eng.execute("cutting setup")
    assert r.ok, r.text
    rows = {row[0]: row[2] for row in r.table.rows}
    assert rows["supports"] == "bottom held vertically, far end fixed"
    assert rows["loading (tool motion)"] == "3 m/s over 0.3 mm"
    assert rows["friction tool-chip"] == "0.4" and "AISI 1045" in rows["workpiece"]
    assert rows["mesh (workpiece)"].startswith("5 elements")                      # 0.1 mm / 0.02 mm
    assert "cut surface" in r.text and "Tungsten carbide" in r.text
    topics = {a.topic for a in r.assumptions}
    assert not topics & {"cutting speed", "tool-chip friction", "cutting supports", "cutting material (Johnson-Cook)"}
    # nothing holds the workpiece -> refused, not assumed
    eng2 = Engine()
    assert eng2.execute(f'import "{step_file.as_posix()}"').ok
    assert eng2.execute(f'fix "{work}" face +y').ok
    assert eng2.execute("cutting setup").kind == "err"


def test_tool_loads_from_the_estimate(step_file, tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    from opencae.engine.engine import Engine
    eng = Engine()
    assert eng.execute(f'import "{step_file.as_posix()}"').ok
    r = eng.execute("cutting tool loads")
    assert r.ok, r.text
    assert r.data["Fc_N"] > 0 and len(r.data["hold"]) == 2 and "hand estimate" in r.text
    names = [row[2] for row in eng.execute("loads").table.rows]
    assert "Force 1" in names and "Force 2" in names


def test_supports_option_in_the_solver():
    m = JC.find("1045")
    with pytest.raises(ValueError):
        X.run(m, _small(supports={"bottom": "none", "left": "none"}))
    with pytest.raises(ValueError):
        X.run(m, _small(supports={"bottom": "glued"}))


def test_tool_motion_time(step_file, tmp_path, monkeypatch):
    """time= sets how long the tool moves: cut length = speed x time; a cut longer than the part is refused."""
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    from opencae.engine.engine import Engine
    eng = Engine()
    assert eng.execute(f'import "{step_file.as_posix()}"').ok
    r = eng.execute("tool motion speed=3m/s time=0.15ms")
    assert r.ok and "0.45 mm of cut" in r.text, r.text
    rows = {row[0]: row[2] for row in eng.execute("cutting setup").table.rows}
    assert rows["loading (tool motion)"] == "3 m/s over 0.45 mm"
    r = eng.execute("tool motion speed=3m/s time=1ms")                 # 3 mm on a 3 mm workpiece
    assert r.kind == "err" and "does not fit" in r.text
    assert eng.execute("tool motion speed=3m/s time=150us").ok
    assert eng.execute("tool motion speed=3m/s time=0.1ms length=0.3mm").kind == "err"
    rows = {row[0]: row[2] for row in eng.execute("cutting setup time=0.1ms").table.rows}
    assert rows["loading (tool motion)"] == "3 m/s over 0.3 mm"               # run option overrides
