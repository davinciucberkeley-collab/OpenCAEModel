"""Structural analysis of each component under the loads of a motion (multibody) result, and the effect of the
motor system on the body that carries it (``opencae.assembly.motion_loads``, ``opencae.engine.cmd_motionloads``).

Gripper example (``opencae/examples/projects/gripper.ocae``), study C: the fingers are held at 20 deg by the
motor (prescribed hold) with an outward 5 N load on each fingertip, gravity off, at rest.

Left finger hand calculation (CAD frame, mm): a cantilever of length L = 60 from the pivot face y = 0, bent about z
by the -5 N fingertip load along x (thin direction h = 4, width b = 10): I = b h^3 / 12, delta = F L^3 / (3 E I)
= 0.0980 mm with E = 68.9 GPa. The clamped root face restrains Poisson contraction, so the FE value is expected
slightly below (0.0969 mm in test_mbd_transfer.py at 4 elements across h); tolerance 5 %.
"""
from __future__ import annotations

import math
import shutil
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco", reason="MuJoCo is not installed: motion studies are unavailable")

from opencae.app.session import Session
from opencae.assembly import get_mbd
from opencae.assembly import motion_loads as ml
from opencae.examples.mbd_examples import GRIPPER as G
from opencae.mbd import run_study
from opencae.engine.core import Table, match_command

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "projects" / "gripper.ocae"
L, b, h, p, F = G["L"], G["b"], G["h"], G["p"], G["tip_force_N"]
HAND = None  # filled from the material (E) in hand_calc()


def copy_example(dst):
    shutil.copy(EXAMPLE, dst / "gripper.ocae")
    data = EXAMPLE.with_name("gripper_data")
    if data.exists():
        shutil.copytree(data, dst / "gripper_data")
    return dst / "gripper.ocae"


def study(session, letter):
    return next(st for st in session.project.studies if st.name.startswith(letter + " "))


def body_named(session, name):
    return next(rb for rb in session.project.assembly.bodies if rb.name == name)


def hand_calc(session):
    mat = session.project.material_for_body(session.project.assembly.components[1].body_id, study(session, "C"))
    E = mat.youngs_modulus * 1e-6  # MPa
    return F * L ** 3 / (3 * E * (b * h ** 3 / 12))


# ------------------------------------------------------------------------------------------------ fixtures
@pytest.fixture(scope="module")
def plain(tmp_path_factory):
    """Gripper without a motor component: (session, study C, result C)."""
    s = Session()
    s.open(copy_example(tmp_path_factory.mktemp("ml_plain")))
    C = study(s, "C")
    return s, C, run_study(s.project, C, data_dir=s.data_dir)


def _motor_session(tmp_path_factory):
    """The gripper with a motor on the left hinge, stator = palm. M1's ``build_gripper_motor`` example when it
    exists; otherwise the plain gripper with a motor entry at the left hinge (no motor geometry: its reaction torque
    is the explicit pair of the hinge actuator torque, applied to the palm)."""
    d = tmp_path_factory.mktemp("ml_motor")
    try:
        from opencae.examples.mbd_examples import build_gripper_motor
    except ImportError:
        build_gripper_motor = None
    s = Session()
    if build_gripper_motor is not None:
        s.open(build_gripper_motor(d))
        return s, "example"
    s.open(copy_example(d))
    asm = s.project.assembly
    jl = asm.joints[0]
    asm.motors = [dict(id="motor_test", name="Left hinge motor (test)", component_ids=[],
                       stator_body=body_named(s, "Palm").id, rotor_body=body_named(s, "Left finger").id,
                       joint=jl.id, origin=list(jl.origin), axis=list(jl.axis))]
    return s, "pair"


@pytest.fixture(scope="module")
def motor(tmp_path_factory):
    s, kind = _motor_session(tmp_path_factory)
    C = study(s, "C")
    return s, C, run_study(s.project, C, data_dir=s.data_dir), kind


@pytest.fixture(scope="module")
def report(plain):
    """All components of the plain gripper at the end of study C, solved once (shared by several tests)."""
    s, C, res = plain
    cases = ml.load_cases(s.project, C, res, time=float(res.t[-1]), components="all", bodies=s.bodies)
    studies = ml.make_studies(s.project, s, cases)
    table = ml.assembly_report(s.project, s, studies)
    return cases, studies, table


def case_of(cases, name):
    return next(c for c in cases if c["body"]["name"] == name)


def load_named(case, needle):
    return [ld for ld in case["loads"] if needle in ld["name"]]


# ------------------------------------------------------------------------------------------------ load cases
def test_finger_case_fingertip_load_and_pivot_support(plain):
    s, C, res = plain
    t = float(res.t[-1])
    (case,) = ml.load_cases(s.project, C, res, time=t, components=["Left finger"], bodies=s.bodies)
    assert case["time_s"] == t and case["time_rule"] == "given"
    assert case["mbd_study"] == {"id": C.id, "name": C.name}
    assert case["units"].startswith("N, mm")
    # support: the pivot face (y = 0) of the finger, at the left hinge (toward ground)
    sup = case["support"]
    assert sup["kind"] == "joint" and sup["joint"] == "Left hinge"
    assert [f["index"] for f in sup["faces"]] == [2]
    assert sup["point"] == pytest.approx([-p, 0.0, 0.0])
    # loads: only the explicit fingertip load (end link; gravity off and at rest -> no body load)
    tip = load_named(case, "Left fingertip load")
    assert len(tip) == 1 and tip[0]["source"] == "applied load"
    assert tip[0]["force_N"] == pytest.approx([-F, 0.0, 0.0], abs=1e-9)
    assert tip[0]["point"] == pytest.approx([-p, L, 0.0]) and [f["index"] for f in tip[0]["faces"]] == [3]
    assert not [ld for ld in case["loads"] if ld["source"] in ("child joint", "motor reaction")]
    assert case["body_load"]["applied"] is False
    # expected support = MBD parent-joint reaction (CAD frame): +F x, moment -r x F about the pivot
    exp = case["expected_support"]
    assert exp["force_N"] == pytest.approx([F, 0.0, 0.0], abs=1e-6)
    assert np.linalg.norm(exp["moment_Nm"]) == pytest.approx(F * L * 1e-3, rel=1e-6)
    assert case["mbd_balance"]["residual_pct"] < 1e-4


def test_palm_case_both_pivot_reactions_no_motor(plain):
    s, C, res = plain
    t = float(res.t[-1])
    (case,) = ml.load_cases(s.project, C, res, time=t, components=["Palm"], bodies=s.bodies)
    sup = case["support"]
    # grounded: the largest planar face farthest from the joints (the back face, y = -20); stated as an assumption
    assert sup["kind"] == "ground" and [f["index"] for f in sup["faces"]] == [2]
    assert any("support" in a for a in case["assumptions"])
    joints = [ld for ld in case["loads"] if ld["source"] == "child joint"]
    assert sorted(ld["joint"] for ld in joints) == ["Left hinge", "Right hinge"]
    snap = res.at(t)
    for ld in joints:
        j = next(j for j in s.project.assembly.joints if j.name == ld["joint"])
        # equal and opposite to the transmitted wrench on the finger (palm frame = assembly frame here)
        assert ld["force_N"] == pytest.approx(-snap["reaction_force_total_assembly"][j.id], abs=1e-9)
        assert ld["moment_Nm"] == pytest.approx(-snap["reaction_moment_total_assembly"][j.id], abs=1e-9)
        assert ld["point"] == pytest.approx(list(j.origin))
        assert [f["index"] for f in ld["faces"]] == [3]  # the palm's front face carries the hinges
    assert case["motor"] is None
    # no motor: the hinge actuator torque is reacted at the hinge (said so)
    assert any("actuator" in w for w in case["assumptions"])
    # the expected support balances the loads
    tot = np.sum([ld["force_N"] for ld in case["loads"]], axis=0)
    assert case["expected_support"]["force_N"] == pytest.approx(-tot, abs=1e-9)


def test_palm_case_with_motor_reaction_torque(motor):
    s, C, res, kind = motor
    t = float(res.t[-1])
    m = ml.motors_of(s.project.assembly)[0]
    palm_id = ml.mget(m, "stator_body")
    (case,) = ml.load_cases(s.project, C, res, time=t, components=[palm_id], bodies=s.bodies)
    assert case["motor"] is not None and case["motor"]["joint"]
    mr = load_named(case, "reaction torque")
    assert len(mr) == 1 and mr[0]["source"] == "motor reaction"
    j = s.project.assembly.joint(ml.mget(m, "joint"))
    eff = float(res.at(t)["joint_effort"][j.id])
    assert abs(eff) > 0.1  # the motor holds both fingers through the transmission
    assert np.linalg.norm(mr[0]["moment_Nm"]) == pytest.approx(abs(eff), rel=1e-9)
    # the motor's hinge carries only the bearing reaction (actuator excluded); sum = transmitted wrench
    bear = next(ld for ld in case["loads"] if ld.get("joint") == j.name)
    snap = res.at(t)
    tot = -np.asarray(snap["reaction_moment_total_assembly"][j.id])
    assert np.asarray(bear["moment_Nm"]) + np.asarray(mr[0]["moment_Nm"]) == pytest.approx(tot, abs=1e-9)
    assert case["mbd_balance"]["residual_pct"] < 1e-4


def test_peak_picks_the_instant_of_max_reaction(plain):
    s, _, _ = plain
    A = study(s, "A")
    res = run_study(s.project, A, data_dir=s.data_dir)
    left = body_named(s, "Left finger")
    jl = s.project.assembly.joints[0]
    (case,) = ml.load_cases(s.project, A, res, time="peak", components=[left.id], bodies=s.bodies)
    n = np.linalg.norm(res.reaction_force_total_assembly[jl.id], axis=1)
    assert case["time_rule"] == "peak" and case["time_s"] == pytest.approx(float(res.t[int(np.argmax(n))]))
    assert case["peak"]["value_N"] == pytest.approx(float(n.max()))
    # gravity is on in study A: a body load is part of the case
    assert case["body_load"]["applied"]


def test_inertial_body_load_balances_the_mbd_reactions(plain):
    """Study B accelerates the fingers: the -m a body load and the inertia moment must close the MBD balance."""
    s, _, _ = plain
    B = study(s, "B")
    res = run_study(s.project, B, data_dir=s.data_dir)
    t = 0.04
    for name in ("Left finger", "Right finger"):
        (case,) = ml.load_cases(s.project, B, res, time=t, components=[name], bodies=s.bodies)
        bl = case["body_load"]
        assert bl["applied"] and np.linalg.norm(bl["accel_m_s2"]) > 0 and np.linalg.norm(bl["inertia_moment_Nm"]) > 0
        assert case["mbd_balance"]["residual_pct"] < 1.0, case["mbd_balance"]


def test_missing_material_is_refused(plain):
    s, C, res = plain
    import copy
    proj = copy.deepcopy(s.project)
    st = study_in(proj, C.id)
    gid = proj.assembly.components[1].body_id
    st.assignments = [a for a in st.assignments if a.body != gid]
    cases = ml.load_cases(proj, st, res, time=float(res.t[-1]), components=["Left finger"], bodies=s.bodies)
    with pytest.raises(ml.MotionLoadsError, match="no material"):
        ml.make_studies(proj, s, cases)


def study_in(project, sid):
    return next(st for st in project.studies if st.id == sid)


# ------------------------------------------------------------------------------------------------ FEA
@pytest.mark.solver
def test_finger_fea_vs_cantilever_hand_calc(plain, report):
    s, C, res = plain
    cases, studies, table = report
    st = next(x for x in studies if x.transfer["body"]["name"] == "Left finger")
    rec = st.transfer
    # provenance, like the static-hold TransferRecord
    assert rec["kind"] == "motion_loads" and rec["source_study"]["name"] == C.name
    assert rec["time_s"] == pytest.approx(float(res.t[-1])) and rec["units"].startswith("N, mm")
    assert "CAD frame" in rec["frame"] and [ld["name"] for ld in rec["loads"]] == ["Left fingertip load"]
    assert [c.kind for c in st.constraints] == ["fixed"]
    mesh, rs = s.load_study_results(st.id)
    tip = np.isclose(mesh.nodes[:, 1], L, atol=1e-6)
    u = float(rs.displacement[tip, 0].mean())
    hand = hand_calc(s)
    print(f"\nleft finger: FE tip u_x = {u:.5g} mm, hand calc {hand:.5g} mm, FE/hand = {abs(u) / hand:.4f}")
    assert u < 0 and abs(u) == pytest.approx(hand, rel=0.05)
    fea = rec["fea"]
    print("equilibrium (FEA support reaction vs MBD hinge reaction):", fea["equilibrium"])
    assert fea["equilibrium"]["residual_pct"] < 2.0
    assert fea["equilibrium"]["support_force_N"] == pytest.approx([F, 0, 0], abs=0.02 * F)
    assert fea["max_von_mises_MPa"] > 0 and fea["safety_factor"] > 0


@pytest.mark.solver
def test_assembly_report_has_one_row_per_component(report, plain):
    s, _, _ = plain
    cases, studies, table = report
    assert isinstance(table, Table)
    assert table.columns[:7] == ["component", "load case", "max von Mises (MPa)", "safety factor vs yield",
                                 "max displacement (mm)", "equilibrium residual (%)", "status"]
    names = [r[0] for r in table.rows]
    assert sorted(names) == sorted(rb.name for rb in s.project.assembly.bodies)
    for r in table.rows:
        print(r)
        assert r[6] in ("ok", "exceeds yield"), r
        assert r[2] > 0 and r[4] > 0 and r[5] < 2.0
    # the two fingers are mirror images: same peak stress within the mesh scatter
    lf, rf = (next(r for r in table.rows if r[0] == n) for n in ("Left finger", "Right finger"))
    assert lf[2] == pytest.approx(rf[2], rel=0.1)


@pytest.mark.solver
def test_palm_with_motor_fea_equilibrium(motor):
    s, C, res, kind = motor
    m = ml.motors_of(s.project.assembly)[0]
    cases = ml.load_cases(s.project, C, res, time=float(res.t[-1]), components=[ml.mget(m, "stator_body")],
                          bodies=s.bodies)
    (st,) = ml.make_studies(s.project, s, cases)
    out = ml.solve_study(s, st)
    print("\npalm with motor:", out["equilibrium"], out["max_von_mises_MPa"], out["max_displacement_mm"])
    assert out["status"] in ("ok", "exceeds yield") and out["equilibrium"]["residual_pct"] < 2.0


@pytest.mark.solver
def test_moving_assembly_with_gravity_inertia_and_motor_mass_balances(motor):
    """Study A (closing, gravity on) at the peak instant: weight, -m a, the inertia moment and (motor example) the
    motor's weight on the palm all go into CalculiX; the FEA support reactions still match the motion result."""
    s, _, _, kind = motor
    A = study(s, "A")
    res = run_study(s.project, A, data_dir=s.data_dir)
    cases = ml.load_cases(s.project, A, res, time="peak", components="all", bodies=s.bodies)
    assert all(c["body_load"]["applied"] for c in cases)
    palm = next(c for c in cases if c["body"]["grounded"])
    if kind == "example":  # the motor can has mass: its weight is a load on the palm's mount face
        assert palm["motor"]["mass_kg"] > 0 and load_named(palm, "weight")
        assert palm["body_load"]["structural_mass_kg"] == pytest.approx(
            palm["body_load"]["mass_kg"] - palm["motor"]["mass_kg"])
    table = ml.assembly_report(s.project, s, ml.make_studies(s.project, s, cases))
    for r in table.rows:
        print(r[:7])
        assert r[6] in ("ok", "exceeds yield") and r[5] < 2.0, r


@pytest.mark.solver
def test_motor_impact_only_when_a_motor_is_present(plain, motor):
    s, C, res = plain
    none = ml.motor_impact(s.project, s, C, res)
    assert none["motor_present"] is False and none["delta_max_von_mises_MPa"] == 0.0
    assert none["delta_max_displacement_mm"] == 0.0 and "no motor" in none["note"]
    s2, C2, res2, kind = motor
    imp = ml.motor_impact(s2.project, s2, C2, res2)
    print("\nmotor impact:", {k: imp[k] for k in ("delta_max_von_mises_MPa", "delta_max_displacement_mm",
                                                   "delta_pct")}, imp["with"]["max_von_mises_MPa"],
          imp["without"]["max_von_mises_MPa"])
    assert imp["motor_present"] and imp["stator_body"]["name"] == "Palm"
    assert abs(imp["delta_max_von_mises_MPa"]) > 1e-3 and abs(imp["delta_max_displacement_mm"]) > 0
    assert imp["with"]["equilibrium"]["residual_pct"] < 2.0
    assert imp["motor"]["reaction_torque_Nm"] > 0.1


# ------------------------------------------------------------------------------------------------ commands
class StubCtx:
    """The parts of E1's ``Ctx`` the motion-load commands use (when the engine is not available)."""

    def __init__(self, session):
        self.session, self.project, self.made = session, session.project, []

    def assume(self, topic, target, value, unit, reason, choices=None):
        self.made.append((topic, target, value, reason))
        return value


def test_commands_are_registered_and_preferred():
    from opencae.engine import cmd_motionloads  # noqa: F401
    cmd, args, opts = match_command("run structural on left finger with motion loads at peak")
    assert cmd.name == "run structural with motion loads" and args["target"] == "left finger"
    assert args["when"] == "peak"
    cmd, args, _ = match_command("run structural on assembly with motion loads")
    assert cmd.name == "run structural with motion loads" and args["target"] == "assembly"
    cmd, args, _ = match_command("motion loads at 0.05s")
    assert cmd.name == "motion loads" and args["when"] == "0.05s"
    assert match_command("motor impact")[0].name == "motor impact"


def test_motion_loads_command_table(plain):
    from opencae.engine import cmd_motionloads as cm
    s, C, res = plain
    ctx = StubCtx(s)
    rep = cm.motion_loads_cmd(ctx, {"when": "peak"}, {"study": "C"})
    assert rep.kind in ("ok", "info") and rep.table is not None
    assert {r[0] for r in rep.table.rows} == {"Palm", "Left finger", "Right finger"}
    assert any(t == "support" for t, *_ in ctx.made)  # the grounded palm's support went through ctx.assume


@pytest.mark.solver
def test_run_structural_with_motion_loads_command(plain):
    from opencae.engine import cmd_motionloads as cm
    s, C, res = plain
    ctx = StubCtx(s)
    rep = cm.run_structural_motion_cmd(ctx, {"target": "left finger", "with_motion_loads": True},
                                       {"study": "C"})
    assert rep.kind == "ok", rep.text
    assert len(rep.table.rows) == 1 and rep.table.rows[0][0] == "Left finger"
    assert "MPa" in rep.text and rep.data["studies"]


def test_engine_end_to_end_if_available(plain):
    eng_mod = pytest.importorskip("opencae.engine.engine", reason="E1's Engine is not built yet")
    s, C, res = plain
    eng = eng_mod.Engine(session=s)
    rep = eng.execute("motion loads study=C")
    assert rep.kind in ("ok", "info"), rep.text


def _execute_with_timeout(eng, line, seconds=600):
    """Engine.execute in a thread: a deadlock on the (non re-entrant) solver lock fails the test, not the run."""
    import threading
    box = {}
    th = threading.Thread(target=lambda: box.setdefault("rep", eng.execute(line)), daemon=True)
    th.start()
    th.join(seconds)
    assert not th.is_alive(), f"'{line}' did not return within {seconds} s (solver-lock deadlock?)"
    return box["rep"]


@pytest.mark.solver
def test_engine_run_structural_on_assembly_at_peak(tmp_path):
    """End to end through E1's Engine.execute on a fresh copy of the gripper (motion study run on demand). The
    runner holds the solver lock for the job; the solves inside must not take it again (no deadlock)."""
    eng_mod = pytest.importorskip("opencae.engine.engine", reason="E1's Engine is not built yet")
    s = Session()
    s.open(copy_example(tmp_path))
    eng = eng_mod.Engine(session=s)
    rep = _execute_with_timeout(
        eng, 'run structural on assembly with motion loads at peak study="C - static hold with fingertip load"')
    print("\n" + rep.plain())
    assert rep.kind == "ok", rep.text
    assert rep.job and rep.job["status"] == "done"  # it ran as a runner job (lock held by the runner)
    assert sorted(r[0] for r in rep.table.rows) == ["Left finger", "Palm", "Right finger"]
    assert all(r[5] < 2.0 for r in rep.table.rows)
    assert len(rep.data["studies"]) == 3


@pytest.mark.solver
def test_engine_motor_impact(motor):
    eng_mod = pytest.importorskip("opencae.engine.engine", reason="E1's Engine is not built yet")
    s, C, res, kind = motor
    eng = eng_mod.Engine(session=s)
    rep = _execute_with_timeout(eng, 'motor impact study="C - static hold with fingertip load"')
    print("\n" + rep.plain())
    assert rep.kind == "ok", rep.text
    assert rep.job and rep.job["status"] == "done"
    assert abs(rep.data["delta_max_von_mises_MPa"]) > 1e-3
