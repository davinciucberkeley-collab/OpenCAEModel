"""Grasp analysis: scooping statics (Begey, Yigit & Gosselin 2025, Eq. 1-2 and Fig. 6), the closed-loop linkage
solver, pins found in a STEP file, drive chains, the contact simulation and the commands."""
import math
import os

import numpy as np
import pytest

from opencae.grasp import drive as D
from opencae.grasp import linkage as L
from opencae.grasp import statics as S

BOOK = dict(m=0.15, h=0.012, l=0.120, lc=0.080, alpha=math.radians(35), phi=0.0, mu_t=0.4, mu_f=0.8)


# ------------------------------------------------------------------------------------------------ statics
def test_paper_fig6_values():
    """Fig. 6: the f_c,min lines cross the cone at about 6.7, 4.2 and 1.6 N for f_r = 0, -0.5, -1 N."""
    r = S.scoop(S.ScoopCase(**BOOK), [0.0, -0.5, -1.0])
    got = [row["fc_min_N"] for row in r["rows"]]
    assert got == pytest.approx([6.680, 4.163, 1.647], abs=2e-3)
    assert r["a_s"] == pytest.approx(0.6013, abs=1e-4) and r["b_s"] == pytest.approx(1.3272, abs=1e-4)
    assert r["fbd_check"] < 1e-9
    assert all(row["contacts_compressive"] for row in r["rows"])


@pytest.mark.parametrize("phi_deg,fc,fr", [(0, 3.0, 0.0), (12, 5.0, -0.7), (25, 2.0, 0.4)])
def test_free_body_matches_eq1(phi_deg, fc, fr):
    c = S.ScoopCase(**dict(BOOK, phi=math.radians(phi_deg)))
    a_s, b_s = S.coefficients(c)
    assert S.scoop_fbd(c, fc, fr)["ff"] == pytest.approx(a_s * fc + b_s + fr, abs=1e-9)
    assert S.fbd_coefficients(c, mu_s=0.0) == pytest.approx((a_s, b_s), abs=1e-9)


def test_feasible_interval_and_pull_window():
    assert S.feasible_fc(0.6, 1.3, 0.0, 0.8) == pytest.approx((6.5, math.inf))
    assert S.feasible_fc(0.9, 1.3, 0.0, 0.8) is None                     # mu_f < a_s and nothing pulls
    lo, hi = S.feasible_fc(0.9, -1.0, 0.0, 0.8)                          # mu_f < a_s: an upper limit appears
    assert lo == pytest.approx(1.0 / 1.7) and hi == pytest.approx(10.0)
    c = S.ScoopCase(**BOOK)
    w = S.pull_window(c, 5.0)
    assert w["fc_low_N"] == pytest.approx(6.680, abs=2e-3)               # friction limit = Eq. 2 with f_r = 0
    assert w["fc_high_N"] == pytest.approx((5.0 - 1.3272) / 0.6013, abs=1e-2)
    assert S.pull_window(c, 5.0, mu_s=0.3)["fc_low_N"] > w["fc_low_N"]  # an object on a pile needs more


def test_pinch():
    p = S.pinch(0.15, 0.6, accel=0.0, safety=2.0)
    assert p["grip_force_N"] == pytest.approx(2 * 0.15 * 9.81 / 1.2)


# ------------------------------------------------------------------------------------------------ linkage
def _hoekens(theta_deg=180.0):
    A, D_ = np.array([0.0, 0.0]), np.array([2.0, 0.0])
    th = math.radians(theta_deg)
    B = A + np.array([math.cos(th), math.sin(th)])
    mid, dd = (B + D_) / 2, np.linalg.norm(D_ - B)
    n = np.array([-(D_ - B)[1], (D_ - B)[0]]) / dd
    C = mid + math.sqrt(2.5 ** 2 - (dd / 2) ** 2) * n
    if C[1] < 0:
        C = mid - math.sqrt(2.5 ** 2 - (dd / 2) ** 2) * n
    P = B + 2 * (C - B)
    m = L.Mechanism({"g": "g", "crank": "crank", "coupler": "coupler", "rocker": "rocker"}, {"g"},
                    [L.Pin("A", "g", "crank", A), L.Pin("B", "crank", "coupler", B), L.Pin("C", "coupler", "rocker", C),
                     L.Pin("D", "g", "rocker", D_)], {"crank": A, "coupler": B, "rocker": D_, "g": A})
    return m, P


def test_hoekens_straight_line():
    """Chebyshev lambda (Hoekens) linkage: the coupler point runs on a near-straight line over about half the crank
    turn; with crank 1 the straight part is longer than 4 within 0.2 % of its length."""
    m, P = _hoekens()
    s = L.Solver(m, "A")
    mob = s.mobility()
    assert mob["dof"] == 1 and mob["redundant_constraints"] == 0 and mob["dof_with_input"] == 0
    res = s.sweep(-math.pi, math.pi, math.radians(2), 2.0)
    assert res["stopped_low"] is None and res["stopped_high"] is None    # a crank turns fully (Grashof)
    path = L.point_paths(s, res, {"P": ("coupler", P)})["P"]
    st = L.straightness(path, 0.01)
    assert st["straight_length"] > 4.2 and st["straight_deviation"] <= 0.01
    # loop closure along the whole sweep
    assert max(np.abs(s.F(z, q)).max() for z, q in zip(res["z"], res["q"])) < 1e-8


def test_sweep_stops_at_a_dead_point():
    """Driven from its rocker, the Hoekens linkage cannot turn through: the sweep stops at the rocker's dead
    points (crank and coupler in line) and every pose it reports closes the loop."""
    m, P = _hoekens()
    s = L.Solver(m, "D")
    res = s.sweep(-math.pi, math.pi, math.radians(2), 2.0)
    assert res["stopped_low"] is not None and res["stopped_high"] is not None
    swing = math.degrees(res["q"][-1] - res["q"][0])
    assert 20 < swing < 180
    assert max(np.abs(s.F(z, q)).max() for z, q in zip(res["z"], res["q"])) < 1e-8
    with pytest.raises(ValueError):                                       # a pin that does not exist
        L.Solver(m, "nope")


# ------------------------------------------------------------------------------------------------ drive
def test_drive_chain_and_worm():
    ch = D.parse_stages("24,7:5b,20w")
    assert ch.ratio == pytest.approx(24 * 1.4 * 20)
    assert [s.kind for s in ch.stages] == ["gearhead", "belt", "worm"]
    w = ch.worm()
    assert w["self_locking"] and 0.3 < w["forward"] < 0.5                 # 4 deg lead, mu 0.1
    ch.worm_lead_deg = 20.0
    assert not ch.worm()["self_locking"]
    assert D.parse_torque("4.4mNm") == pytest.approx(4.4e-3)
    assert D.parse_stiffness("10Nmm/deg") == pytest.approx(0.01 * 180 / math.pi)
    with pytest.raises(ValueError):
        D.parse_stages("24,0")


# ------------------------------------------------------------------------------------------------ CAD + commands
@pytest.fixture(scope="module")
def gripper_engine(tmp_path_factory):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    home = tmp_path_factory.mktemp("home")
    os.environ["OPENCAE_HOME"] = str(home)
    from opencae.engine.engine import Engine
    from opencae.examples.roller_gripper import build
    step = build(home / "roller_gripper.step")
    e = Engine()
    r = e.execute(f'import "{step}"')
    assert r.ok, r.text
    return e


def test_step_part_names_and_pins(gripper_engine):
    e = gripper_engine
    names = set(e.session.project.geometry.body_names.values())
    assert {"Base", "Crank", "Coupler", "Finger", "Roller", "Thumb"} <= names
    r = e.execute("find pins")
    assert r.ok, r.text
    assert len(r.table.rows) == 11 and r.data["mobility"]["dof"] == 1
    assert r.data["mobility"]["dof_with_input"] == 0
    assert "Roller" in r.text and "Thumb" in r.text


def test_run_linkage_on_the_example(gripper_engine):
    r = gripper_engine.execute("run linkage")
    assert r.kind == "ok", r.text
    rows = {row[0]: row[2] for row in r.table.rows}
    assert rows["straight-line stroke"] > 85                              # Hoekens with crank 20 mm: ~92 mm
    assert rows["deviation from the line on that stroke"] <= 0.5
    assert rows["finger rotation on that stroke"] < 1e-6                  # parallelogram: the finger stays parallel
    lo, hi = (float(v) for v in rows["opening on the straight part"].split(" - "))
    assert lo < 10 and 85 < hi < 110                                      # about the paper's 90 mm opening
    assert "Base-Crank" in r.text


def test_scoop_check_commands(gripper_engine):
    e = gripper_engine
    r = e.execute("scoop analysis preset=paper")
    assert r.ok, r.text
    assert [round(float(x[1]), 2) for x in r.table.rows] == [6.68, 4.16, 1.65]
    r = e.execute("finger drive torque=4.4mNm ratio=24,7:5b,20w")
    assert r.ok and "self-locking" in r.text
    r = e.execute("roller drive torque=4.4mNm ratio=5.4,3:2,40w")
    assert r.ok
    r = e.execute("grasp check")
    assert r.kind in ("ok", "warn"), r.text
    reqs = [row[0] for row in r.table.rows]
    assert any("Eq. 2" in q for q in reqs) and any("pinch" in q for q in reqs)
    assert "radius of 9 mm" in r.text                                    # roller radius read from the CAD
    r = e.execute("show grasp")
    assert r.ok and r.data["report"].endswith("report.html")


# ------------------------------------------------------------------------------------------------ simulation
@pytest.mark.slow
def test_simulated_passive_scoop_matches_eq2():
    from opencae.grasp import scoopsim as SIM
    phi = math.radians(3)
    c = SIM.SimCase(0.15, 0.012, 0.12, 0.06, 0.08, math.radians(35), phi, 0.4, 0.8)
    eq = S.scoop(S.ScoopCase(**dict(BOOK, phi=phi)), [0.0])["rows"][0]["fc_min_N"]
    thr = SIM.threshold(c, "insert")
    assert thr["found"] and thr["fc"] == pytest.approx(eq, rel=0.1)       # measured 3.76 vs 3.90 N


@pytest.mark.slow
def test_simulated_pull_in_window():
    """Roller driven at a speed with 0.05 N m: below the friction limit it slips, inside the window it pulls the
    object in, above the drive limit it stalls (window 3.9 - 8.9 N at phi 3 deg)."""
    from opencae.grasp import scoopsim as SIM
    c = SIM.SimCase(0.15, 0.012, 0.12, 0.06, 0.08, math.radians(35), math.radians(3), 0.4, 0.8)
    out = {fc: SIM.simulate(c, fc, "speed", speed=0.02, torque_limit=0.05)["moved_in"] for fc in (3.0, 6.0, 15.0)}
    assert out[3.0] < 2e-3 and out[6.0] > 5e-3 and out[15.0] < 2e-3


def test_refine_mesh_command(tmp_path):
    """refine mesh puts a local element size on a face (used for the cut strip of the cutting setup)."""
    from opencae.engine.engine import Engine
    from opencae.examples.cutting_setup import build
    step = build(tmp_path / "cut.step")
    e = Engine()
    assert e.execute(f'import "{step}"').ok
    r = e.execute("faces of Workpiece")
    areas = {int(row[0]): float(row[2]) for row in r.table.rows}
    assert len(areas) == 7 and areas[3] == pytest.approx(0.1)            # the 0.1 mm cut strip is its own face
    assert e.execute("assign mesh 0.15mm to Workpiece").ok
    r = e.execute("refine mesh Workpiece face 3 size=0.02mm")
    assert r.ok, r.text
    st = next(s for s in e.session.project.studies if s.mesh_settings.refinements)
    assert any(abs(rf.size - 0.02) < 1e-12 for rf in st.mesh_settings.refinements)
    assert not e.execute("refine mesh Workpiece face 3").ok             # size is required
