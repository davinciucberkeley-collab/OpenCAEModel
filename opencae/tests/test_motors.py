"""Built-in motors: axis detection from CAD, assignment (merge into the stator body, revolute joint at the detected
axis), the DC torque-speed line, motor-limited multibody runs and the motor check, persistence, and the motion
commands (through the engine when it is available, else through a minimal stand-in for its ``Ctx``).

Hand calculations use the example constants ``GRIPPER`` and ``GRIPPER_MOTOR`` (mm, N, s):
finger inertia about its pivot I_p = m (h^2 + L^2) / 12 + m (L / 2)^2, m = rho L b h; with the mirror coupling
(ratio -1) and the motor rotor reflected through the gearbox, I_total = 2 I_p + J N^2 at the motor joint.
DC line at the output: T(w) = T_s N eta (1 - |w| N / w0).
"""
import copy
import math
import re

import numpy as np
import pytest

from opencae.app.session import Session
from opencae.assembly import Assembly, Component, Driver, Joint, Motor, Profile, RigidBody, get_mbd, set_mbd
from opencae.assembly.massprops import update_body_masses
from opencae.assembly.motors import (MotorError, assign_motor, detect_motor_axis, motor_check, torque_available)
from opencae.engine import core
from opencae.examples.mbd_examples import GRIPPER as G
from opencae.examples.mbd_examples import GRIPPER_MOTOR as GM
from opencae.examples.mbd_examples import build_gripper_motor
from opencae.project.model import Feature

RHO = 2700.0  # mat_al6061 (library)
L, b, h = G["L"] * 1e-3, G["b"] * 1e-3, G["h"] * 1e-3
M_FINGER = RHO * L * b * h
I_PIVOT = M_FINGER * (h ** 2 + L ** 2) / 12 + M_FINGER * (L / 2) ** 2
# the example's fingers also have a pin joint at the root: a half-disc eye (radius Re, width b, y <= 0, no overlap
# with the box) and a full pin bore (radius rp) on the pivot axis, so about the pivot:
# I_p = I_box + m_eye Re^2 / 2 - m_bore rp^2 / 2, m_eye = rho pi Re^2 b / 2, m_bore = rho pi rp^2 b
RE, RP = GM["eye_r"] * 1e-3, GM["pin_r"] * 1e-3
I_PIVOT += RHO * math.pi * RE ** 2 * b / 2 * RE ** 2 / 2 - RHO * math.pi * RP ** 2 * b * RP ** 2 / 2
N, ETA = GM["gear_ratio"], GM["efficiency"]
T_OUT = GM["stall_torque_Nm"] * N * ETA                   # stall torque at the output
W_OUT = GM["no_load_speed_rpm"] * 2 * math.pi / 60 / N    # no-load speed at the output (rad/s)
I_TOTAL = 2 * I_PIVOT + GM["rotor_inertia_kgm2"] * N ** 2


# --------------------------------------------------------------------------------------------- helpers
def _part(s, name, shape, params, material="mat_al6061", grounded=False, body=True):
    f = s.add_feature(Feature("primitive", {"shape": shape, **params}), name)
    s.project.assign_material(f.id, material)
    comp = Component(name=name, body_id=f.id, source=f"{shape} primitive")
    s.project.assembly.components.append(comp)
    rb = None
    if body:
        rb = RigidBody(name=name, component_ids=[comp.id], grounded=grounded)
        s.project.assembly.bodies.append(rb)
    return comp, rb


def _bench():
    """Palm (grounded box), a motor can standing on the palm, a finger hanging from the palm front face whose
    pivot line is the motor axis (x = -30, y = 0, along z)."""
    s = Session()
    s.new("motor bench", "mm-N-s")
    palm_c, palm = _part(s, "Palm", "box", {"dx": 80, "dy": 20, "dz": 20, "position": [-40, -20, -10]},
                         grounded=True)
    mot_c, mot = _part(s, "Motor", "cylinder", {"radius": 12, "height": 25, "position": [-30, 0, 10]},
                       material="mat_steel")
    fin_c, fin = _part(s, "Finger", "box", {"dx": 4, "dy": 60, "dz": 10, "position": [-32, 0, -5]})
    assert not update_body_masses(s.project, bodies=s.bodies)
    return s, dict(palm=palm, motor=mot, finger=fin, palm_c=palm_c, motor_c=mot_c, finger_c=fin_c)


RATING = dict(stall_torque_Nm=GM["stall_torque_Nm"], no_load_speed_rpm=GM["no_load_speed_rpm"],
              gear_ratio=N, efficiency=ETA, rotor_inertia_kgm2=GM["rotor_inertia_kgm2"])


# --------------------------------------------------------------------------------------------- axis detection
def test_detect_axis_on_cylinder_exact():
    s = Session()
    s.new("cyl", "mm-N-s")
    c, _ = _part(s, "Can", "cylinder", {"radius": 12.0, "height": 25.0, "position": [5.0, -3.0, 7.0]})
    d = detect_motor_axis(s, c.id)
    assert np.allclose(d["axis"], [0, 0, 1], atol=1e-12)
    assert np.allclose(d["origin"], [5.0, -3.0, 7.0 + 12.5], atol=1e-9)  # axial centre of the can
    assert d["radius_mm"] == pytest.approx(12.0, abs=1e-9)
    assert d["length_mm"] == pytest.approx(25.0, abs=1e-9)
    assert d["confidence"] > 0.9 and d["why"]
    # a tilted can: axis along (1, 1, 0) / sqrt 2, sign normalised; also accepts the geometry body id
    c2, _ = _part(s, "Tilted", "cylinder", {"radius": 5.0, "height": 10.0, "position": [100, 0, 0],
                                            "axis": [-1, -1, 0]})
    d2 = detect_motor_axis(s, c2.body_id)
    k = 1 / math.sqrt(2)
    assert np.allclose(d2["axis"], [k, k, 0], atol=1e-12)
    assert np.allclose(d2["origin"], [100 - 5 * k, -5 * k, 0], atol=1e-9)
    assert d2["radius_mm"] == pytest.approx(5.0) and d2["length_mm"] == pytest.approx(10.0)


def test_detect_axis_on_planar_part_has_zero_confidence():
    s = Session()
    s.new("box", "mm-N-s")
    c, _ = _part(s, "Block", "box", {"dx": 10, "dy": 20, "dz": 30})
    d = detect_motor_axis(s, c.id)
    assert d["confidence"] == 0.0
    assert d["axis"] is None and d["origin"] is None
    assert "planar" in d["why"] and "axis=" in d["why"]


# --------------------------------------------------------------------------------------------- assignment
def test_assign_motor_merges_body_and_creates_joint():
    s, p = _bench()
    asm = s.project.assembly
    palm_mass = p["palm"].mass.mass_kg
    motor_mass = p["motor"].mass.mass_kg
    m, notes = assign_motor(s.project, s, p["motor_c"].id, driven=p["finger"].id, **RATING)
    # the motor component is now part of the palm body; its own body is gone
    assert p["motor_c"].id in asm.body(p["palm"].id).component_ids
    assert asm.body(p["motor"].id) is None
    assert asm.body(p["palm"].id).mass.mass_kg == pytest.approx(palm_mass + motor_mass, rel=1e-12)
    assert m.stator_body == p["palm"].id and m.rotor_body == p["finger"].id
    j = asm.joint(m.joint)
    assert j.kind == "revolute" and j.parent == p["palm"].id and j.child == p["finger"].id
    assert np.allclose(j.z_axis(), [0, 0, 1])
    # joint origin = the finger's COM projected on the motor axis
    assert np.allclose(j.origin, [-30, 0, 0], atol=1e-9)
    assert m.values_status["stall_torque_Nm"] == "user" and m.values_status["rated_torque_Nm"] == "missing"
    assert asm.motors == [m] and not asm.validate()
    assert any("merged" in n for n in notes)


def test_assign_motor_finds_driven_body_on_axis_and_reuses_coaxial_joint():
    s, p = _bench()
    asm = s.project.assembly
    jx = Joint(name="Hinge", kind="revolute", parent=p["palm"].id, child=p["finger"].id, origin=[-30, 0, 0],
               axis=[0, 0, 1], reversed=True)
    asm.joints.append(jx)
    m, notes = assign_motor(s.project, s, p["motor_c"].id)
    assert m.rotor_body == p["finger"].id and m.joint == jx.id and len(asm.joints) == 1
    assert m.stall_torque_Nm is None and m.values_status["stall_torque_Nm"] == "missing"
    with pytest.raises(MotorError):  # already a motor
        assign_motor(s.project, s, p["motor_c"].id)


def test_assign_motor_without_cylinder_needs_axis():
    s = Session()
    s.new("x", "mm-N-s")
    _, base = _part(s, "Base", "box", {"dx": 50, "dy": 50, "dz": 10, "position": [-25, -25, -10]}, grounded=True)
    mc, _ = _part(s, "Block motor", "box", {"dx": 10, "dy": 10, "dz": 10, "position": [-5, -5, 0]})
    _, arm = _part(s, "Arm", "box", {"dx": 4, "dy": 40, "dz": 4, "position": [-2, 0, 10]})
    update_body_masses(s.project, bodies=s.bodies)
    with pytest.raises(MotorError, match="axis"):
        assign_motor(s.project, s, mc.id, driven=arm.id)
    m, _ = assign_motor(s.project, s, mc.id, driven=arm.id, axis=[0, 0, 1], origin=[0, 0, 10])
    assert m.stator_body == base.id and np.allclose(s.project.assembly.joint(m.joint).z_axis(), [0, 0, 1])


# --------------------------------------------------------------------------------------------- torque line
def test_torque_available_exact():
    m = Motor(name="m", **RATING)
    assert torque_available(m, 0.0) == pytest.approx(T_OUT, rel=1e-15)
    assert torque_available(m, W_OUT / 2) == pytest.approx(T_OUT / 2, rel=1e-12)
    assert torque_available(m, -W_OUT / 2) == pytest.approx(T_OUT / 2, rel=1e-12)
    assert torque_available(m, W_OUT) == pytest.approx(0.0, abs=1e-12)
    assert torque_available(m, 2 * W_OUT) == 0.0
    plain = Motor(name="direct", stall_torque_Nm=0.5, no_load_speed_rpm=60.0)  # w0 = 2 pi rad/s
    assert torque_available(plain, math.pi) == pytest.approx(0.25, rel=1e-12)
    with pytest.raises(MotorError, match="stall"):
        torque_available(Motor(name="none"), 0.0)


# --------------------------------------------------------------------------------------------- example + runs
pytest.importorskip("mujoco", reason="MuJoCo is not installed: motion runs are unavailable")
from opencae.mbd import MBDResult, run_study  # noqa: E402


@pytest.fixture(scope="module")
def example(tmp_path_factory):
    path = build_gripper_motor(tmp_path_factory.mktemp("gm"))
    s = Session()
    s.open(path)
    return s


def pick(project, letter):
    return next(st for st in project.studies if st.name.startswith(letter + " "))


def test_example_structure(example):
    asm = example.project.assembly
    assert len(asm.motors) == 1 and not asm.validate()
    m = asm.motors[0]
    palm = next(b for b in asm.bodies if b.name == "Palm")
    assert m.stator_body == palm.id and len(palm.component_ids) == 2 and palm.grounded
    j = asm.joint(m.joint)
    assert np.allclose(j.origin, [-G["p"], 0, 0], atol=1e-9) and np.allclose(np.abs(j.z_axis()), [0, 0, 1])
    assert asm.couplings[0].leader == j.id and asm.couplings[0].ratio == -1.0
    names = [st.name for st in example.project.studies]
    assert any(n.startswith("A ") for n in names) and any(n.startswith("C ") for n in names)


def test_stall_limited_torque_run_vs_hand_calc(example):
    st = pick(example.project, "B")
    res = run_study(example.project, st, data_dir=example.data_dir)
    m = example.project.assembly.motors[0]
    jid = m.joint
    t, qd, qdd, eff = res.t, res.joint_qd[jid], res.joint_qdd[jid], res.joint_effort[jid]
    cmd = get_mbd(st).drivers[0].profile.value
    assert cmd > T_OUT  # the command is above what the motor can give: the stall line limits it
    # from rest: alpha0 = T_stall N eta / I_total (rotor reflected J N^2 + both fingers through the coupling)
    alpha0 = T_OUT / I_TOTAL
    assert qdd[0] == pytest.approx(alpha0, rel=2e-3)
    assert eff[0] == pytest.approx(T_OUT, rel=1e-12)
    # first-order response: w(t) = w_out (1 - exp(-t / tau)), tau = I_total w_out / T_out
    tau = I_TOTAL * W_OUT / T_OUT
    w_hand = W_OUT * (1 - np.exp(-t / tau))
    assert np.max(np.abs(qd - w_hand)) < 5e-3 * W_OUT
    assert qd[-1] == pytest.approx(W_OUT, rel=5e-3) and qd[-1] <= W_OUT * (1 + 1e-9)
    assert np.all(eff <= cmd + 1e-12) and eff[-1] < 0.05 * T_OUT
    assert res.meta["motors"][0]["mode"].startswith("torque-limited")
    chk = motor_check(m, res)
    assert chk["ok"] is True and chk["saturated"] is True


def test_prescribed_run_required_torque_and_check(example):
    """A velocity ramp 0 -> 3 rad/s in 20 ms (alpha = 150 rad/s^2) needs I_total alpha; the motor's available
    torque falls with speed and is exceeded when T_out (1 - w / w_out) < I_total alpha."""
    proj = example.project
    st = copy.deepcopy(pick(proj, "A"))
    jid = proj.assembly.motors[0].joint
    alpha, w1, t1 = 150.0, 3.0, 0.02
    S = get_mbd(st)
    S.drivers = [Driver(name="fast", joint=jid, mode="velocity", profile=Profile("ramp", t0=0, t1=t1, v0=0, v1=w1))]
    S.duration_s, S.dt_s, S.output_dt_s, S.gravity = 0.03, 1e-4, 1e-3, [0.0, 0.0, 0.0]
    set_mbd(st, S)
    res = run_study(proj, st)
    eff = res.joint_effort[jid]
    req_hand = I_TOTAL * alpha
    assert eff[5] == pytest.approx(req_hand, rel=2e-3)
    chk = motor_check(proj.assembly.motors[0], res)
    assert chk["ok"] is False
    w_cross = W_OUT * (1 - req_hand / T_OUT)
    t_cross = w_cross / alpha  # hand calc of the first instant the motor falls short
    assert t_cross < chk["exceeds_at_s"] <= t_cross + 1e-3 + 1e-12
    assert chk["required_peak_Nm"] == pytest.approx(req_hand, rel=2e-3)
    assert "not enough" in chk["verdict"] and f"{chk['exceeds_at_s']:.3g}" in chk["verdict"]


def test_example_studies_a_and_c_check(example):
    proj = example.project
    m = proj.assembly.motors[0]
    ra = run_study(proj, pick(proj, "A"))
    ca = motor_check(m, ra)
    assert ca["ok"] is True and ca["required_peak_Nm"] > 0
    assert "not a verified pass" in ca["verdict"]  # ratings are example values, not datasheet
    rc = run_study(proj, pick(proj, "C"))
    cc = motor_check(m, rc)
    hold = 2 * G["tip_force_N"] * G["L"] * 1e-3  # both fingertip loads reach the motor through the coupling
    assert cc["required_peak_Nm"] == pytest.approx(hold, rel=2e-3)
    assert cc["ok"] is True and cc["continuous_ok"] is False  # above the rated (continuous) output torque


def test_save_reopen_keeps_motor(example, tmp_path):
    p = example.save(tmp_path / "again.ocae")
    s2 = Session()
    s2.open(p)
    a, b2 = example.project.assembly.motors[0], s2.project.assembly.motors[0]
    assert a.to_dict() == b2.to_dict()
    assert Assembly.from_dict({"components": [], "bodies": []}).motors == []


# --------------------------------------------------------------------------------------------- commands
_Q = {"deg": math.pi / 180, "rad": 1.0, "rpm": 2 * math.pi / 60, "rad/s": 1.0, "nm": 1.0, "n*m": 1.0, "mnm": 1e-3,
      "s": 1.0, "ms": 1e-3, "kgm2": 1.0, "kg*m^2": 1.0}


class FakeCtx:
    """Minimal stand-in for E1's engine context (contract: resolve, assume, quantity, save_point)."""

    def __init__(self, session):
        self.session, self.engine, self.ledger, self.runner = session, None, None, None
        self.assumed = []

    @property
    def project(self):
        return self.session.project

    def resolve(self, text, kinds=("component", "assembly", "all")):
        names = {self.project.geometry.body_names.get(b, b).lower(): b for b in self.session.bodies}
        key = text.strip().lower()
        if key not in names:
            raise core.CommandError(f"no component named '{text}'")
        return [core.Target("component", names[key], text)]

    def assume(self, topic, target, value, unit, reason, choices=None):
        self.assumed.append(dict(topic=topic, target=target, value=value, unit=unit, reason=reason))
        return value

    def quantity(self, text, dimension, default_unit):  # value in default_unit, like the engine
        mo = re.fullmatch(r"\s*([-+0-9.eE]+)\s*([A-Za-z/*^0-9]*)\s*", str(text))
        unit = (mo.group(2) or default_unit).lower()
        return float(mo.group(1)) * _Q[unit] / _Q[default_unit.lower()]

    def save_point(self, label):
        pass


def _engine_or_fake(session):
    try:
        from opencae.engine.engine import Engine
    except Exception:
        return None
    return Engine(session=session, assume="auto")


def _runner(session, mode):
    import opencae.engine.cmd_motion  # noqa: F401  (registers the commands)
    eng = _engine_or_fake(session) if mode == "engine" else None
    if mode == "engine" and eng is None:
        pytest.skip("the command engine (opencae.engine.engine) is not available")
    if eng is not None:
        def run(line, err=False):
            r = eng.execute(line)
            assert (r.kind == "err") == err, r.plain()
            return r
        return run, None
    ctx = FakeCtx(session)

    def run(line, err=False):
        cmd, args, opts = core.match_command(line)
        assert cmd is not None, line
        if err:
            with pytest.raises(core.CommandError):
                cmd.handler(ctx, args, opts)
            return None
        return cmd.handler(ctx, args, opts)
    return run, ctx


@pytest.mark.parametrize("mode", ["engine", "fake"])
def test_motion_commands(tmp_path, mode):
    s = Session()
    s.new("cmd bench", "mm-N-s")
    for name, shape, prm, mat in (
            ("Palm", "box", {"dx": 80, "dy": 20, "dz": 20, "position": [-40, -20, -10]}, "mat_al6061"),
            ("Motor", "cylinder", {"radius": 12, "height": 25, "position": [-30, 0, 10]}, "mat_steel"),
            ("Finger", "box", {"dx": 4, "dy": 60, "dz": 10, "position": [-32, 0, -5]}, "mat_al6061"),
            ("Finger2", "box", {"dx": 4, "dy": 60, "dz": 10, "position": [28, 0, -5]}, "mat_al6061")):
        f = s.add_feature(Feature("primitive", {"shape": shape, **prm}), name)
        s.project.assign_material(f.id, mat)
    run, ctx = _runner(s, mode)
    r = run("ground Palm")
    assert r.ok and any(b.grounded for b in s.project.assembly.bodies)
    r = run("assign motor Motor drives Finger")
    asm = s.project.assembly
    assert r.ok and len(asm.motors) == 1
    m = asm.motors[0]
    # no rating was given: both values are labelled estimates through the assumption ledger, never silent
    assert m.values_status["stall_torque_Nm"] == "assumed" and m.values_status["no_load_speed_rpm"] == "assumed"
    assert m.stall_torque_Nm > 0 and m.no_load_speed_rpm > 0
    if ctx is None:
        topics = [a.topic for a in r.assumptions]
    else:
        topics = [a["topic"] for a in ctx.assumed]
    assert "motor stall torque" in topics and "motor no-load speed" in topics
    run("assign motor Motor", err=True)  # second time: refused
    r2 = run("motors")
    assert r2.table is not None and r2.table.rows[0][0] == m.name
    r = run(f"motor info {m.name} ")
    assert "stall" in r.text.lower()
    r = run("add joint revolute between Palm and Finger2 axis=z at=30,0,0")
    j2 = next(j for j in asm.joints if j.child == asm.body_of_component(
        next(c.id for c in asm.components if c.name == "Finger2")).id)
    assert np.allclose(j2.origin, [30, 0, 0]) and np.allclose(j2.z_axis(), [0, 0, 1])
    run(f"couple {asm.joint(m.joint).name} to {j2.name}", err=True)  # a ratio is never assumed
    run(f"couple {asm.joint(m.joint).name} to {j2.name} ratio=-1")
    assert asm.couplings and asm.couplings[0].ratio == -1.0
    r = run("joints")
    assert len(r.table.rows) == 2
    run(f"drive {m.name} torque 2Nm")
    run("motion settings duration=0.02 dt=1e-4 gravity=off")
    st = next(x for x in s.project.studies if x.analysis.analysis_type == "mbd")
    S = get_mbd(st)
    assert S.duration_s == 0.02 and S.gravity == [0.0, 0.0, 0.0]
    assert S.drivers[0].mode == "effort" and S.drivers[0].profile.value == 2.0
    run(f"drive {m.name} angle 0 to 20deg in 0.01s")
    S = get_mbd(st)
    assert len(S.drivers) == 1 and S.drivers[0].mode == "position"
    assert S.drivers[0].profile.v1 == pytest.approx(math.radians(20)) and S.drivers[0].profile.t1 == 0.01
    s.save(tmp_path / "cmd.ocae")
    run_study(s.project, st, data_dir=s.data_dir)
    s.save()
    r = run(f"check motor {m.name}")
    assert "required" in r.text.lower() and "data" in r.__dict__ and "ok" in r.data
    run(f"drive {m.name} speed 10rpm")
    assert get_mbd(st).drivers[0].mode == "velocity"
    r = run(f"remove motor {m.name}")
    assert asm.motors == [] and asm.joint(m.joint) is not None  # the joint stays, only the motor record goes
