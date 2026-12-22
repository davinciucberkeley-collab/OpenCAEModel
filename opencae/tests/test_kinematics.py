"""Kinematics analysis (opencae.mbd.kinematics), its commands (opencae.engine.cmd_kinematics) and the hub additions
(path traces, Kinematics panel).

Hand calculations come from the gripper example's geometry constants (``GRIPPER``): fingers hang along +y from the
pivots (-+p, 0, 0), length L, closing angle theta(t) = closed * t (study A, 1 s); the tip centre is at distance L from
its pivot, the inner tip corners give gap(theta) = 2 p - h cos(theta) - 2 L sin(theta) (the existing gripper tests).
Drone rotors: velocity ramp to 6000 rpm, rotor radius ``DRONE['rotor_r']``.
"""
import base64
import json
import math
import os
import re
import shutil
import subprocess
import sys
import textwrap
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco", reason="MuJoCo is not installed (python -m pip install mujoco)")

from opencae.app.session import Session
from opencae.examples.mbd_examples import DRONE, GRIPPER as G, gripper_gap_mm
from opencae.hub import motion as HM
from opencae.mbd import kinematics as K
from opencae.mbd import run_study

REPO = Path(__file__).resolve().parents[2]
EXAMPLES = REPO / "opencae" / "examples"
WEB = REPO / "opencae" / "web"
SHOTS_ENV = os.environ.get("OPENCAE_TEST_SHOTS")
L, P, H = G["L"], G["p"], G["h"]
OMEGA = math.radians(G["closed_deg"])           # rad/s: theta(t) = OMEGA t (study A)


# ------------------------------------------------------------------------------------------------ fixtures
def _copy_example(tmp: Path, name: str) -> Path:
    shutil.copy(EXAMPLES / "projects" / f"{name}.ocae", tmp / f"{name}.ocae")
    src = EXAMPLES / "projects" / f"{name}_data"
    if src.is_dir():
        shutil.copytree(src, tmp / f"{name}_data")
    return tmp / f"{name}.ocae"


def _open_run(path: Path, prefix: str):
    s = Session()
    s.open(path)
    st = next(x for x in s.project.studies if x.name.startswith(prefix))
    res = run_study(s.project, st, data_dir=s.data_dir)
    return s, st, res


@pytest.fixture(scope="module")
def gripper(tmp_path_factory):
    path = _copy_example(tmp_path_factory.mktemp("kin_gripper"), "gripper")
    s, a, ra = _open_run(path, "A ")
    _, b, rb = _open_run(path, "B ")
    rep_a = K.analyse(s.project, a, ra, session=s)
    rep_b = K.analyse(s.project, b, rb, session=s)
    return {"path": path, "session": s, "A": a, "B": b, "res_a": ra, "res_b": rb, "rep_a": rep_a, "rep_b": rep_b}


@pytest.fixture(scope="module")
def rotors(tmp_path_factory):
    path = _copy_example(tmp_path_factory.mktemp("kin_rotors"), "drone_rotors")
    s, st, res = _open_run(path, "Rotor")
    return {"path": path, "session": s, "study": st, "res": res, "rep": K.analyse(s.project, st, res, session=s)}


def pt(rep, name):
    return next(p for p in rep["points"] if p["name"] == name)


# ------------------------------------------------------------------------------------------------ gripper vs geometry
def test_tracked_points_of_the_gripper(gripper):
    rep = gripper["rep_a"]
    kinds = Counter(p["kind"] for p in rep["points"])
    assert kinds == {"com": 2, "tip": 2, "gap_tip": 2}                 # the palm is grounded: not tracked
    tip = pt(rep, "Left finger tip")
    assert tip["ref"] == pytest.approx([-P, L, 0.0], abs=1e-9)         # centre of the tip face
    assert pt(rep, "Right finger tip")["ref"] == pytest.approx([P, L, 0.0], abs=1e-9)
    assert pt(rep, "Left finger COM")["ref"] == pytest.approx([-P, L / 2, 0.0], abs=1e-9)
    assert pt(rep, "Left finger inner tip")["ref"] == pytest.approx([-P + H / 2, L, 0.0], abs=1e-9)
    assert not pt(rep, "Left finger inner tip")["show"]
    again = K.tracked_points(gripper["session"].project, gripper["A"], gripper["res_a"], session=gripper["session"])
    assert [p["id"] for p in again] == [p["id"] for p in rep["points"]]


def test_fingertip_path_is_an_arc_about_the_pivot(gripper):
    rep = gripper["rep_a"]
    tip = pt(rep, "Left finger tip")
    pivot = np.array([-P, 0.0, 0.0])
    r = float(np.linalg.norm(np.asarray(tip["ref"]) - pivot))
    assert r == pytest.approx(L, rel=1e-12)                              # pivot-to-tip distance from the geometry
    X = rep["paths"][tip["id"]]
    assert np.linalg.norm(X - pivot, axis=1) == pytest.approx(r, rel=1e-6)   # every sample on the circle
    assert rep["shape"][tip["id"]] == "arc"
    assert rep["radius_of_curvature"][tip["id"]] == pytest.approx(r, rel=1e-6)
    arc = rep["arc"][tip["id"]]
    assert arc["centre"] == pytest.approx(pivot, abs=1e-6 * r)
    assert arc["about"] == "Left hinge"
    assert arc["joint_swing_deg"] == pytest.approx(G["closed_deg"], rel=1e-9)
    # the right finger mirrors it
    rt = pt(rep, "Right finger tip")
    assert rep["radius_of_curvature"][rt["id"]] == pytest.approx(r, rel=1e-6) and rep["arc"][rt["id"]]["about"] == "Right hinge"
    assert rep["paths"][rt["id"]][:, 0] == pytest.approx(-rep["paths"][tip["id"]][:, 0], abs=1e-6)   # mirror about x = 0
    assert rep["paths"][rt["id"]][:, 1] == pytest.approx(rep["paths"][tip["id"]][:, 1], abs=1e-6)


def test_arc_length_is_radius_times_angle(gripper):
    rep = gripper["rep_a"]
    tip = pt(rep, "Left finger tip")["id"]
    dth = math.radians(G["closed_deg"])
    assert rep["path_length_mm"][tip] == pytest.approx(L * dth, rel=1e-5)           # sum of chords: error (dtheta^2)/24
    assert rep["net_displacement_mm"][tip] == pytest.approx(2 * L * math.sin(dth / 2), rel=1e-9)   # the chord
    com = pt(rep, "Left finger COM")["id"]
    assert rep["path_length_mm"][com] == pytest.approx(L / 2 * dth, rel=1e-5)
    assert rep["path_length_method"][tip].startswith("sum of")


def test_gap_matches_the_closed_form(gripper):
    rep, res = gripper["rep_a"], gripper["res_a"]
    assert len(rep["distances"]) == 1
    d = rep["distances"][0]
    assert d["kind"] == "gap" and "Left finger tip" in d["name"] and "Right finger tip" in d["name"]
    th = OMEGA * res.t
    expected = np.array([gripper_gap_mm(x) for x in th])
    assert d["d"] == pytest.approx(expected, abs=1e-3)                  # same tolerance as the existing gripper test
    assert d["start"] == pytest.approx(2 * P - H, abs=1e-9)             # 56 mm open
    assert d["end"] == pytest.approx(gripper_gap_mm(math.radians(G["closed_deg"])), abs=1e-3)
    assert d["min"] == d["end"] and d["t_min"] == pytest.approx(res.t[-1])


def test_transmission_ratio_is_minus_one(gripper):
    for rep, tol in ((gripper["rep_a"], 1e-9), (gripper["rep_b"], 1e-6)):
        (tr,) = rep["transmission"]
        assert tr["from"] == "Left hinge" and tr["to"] == "Right hinge"
        assert tr["ratio"] == pytest.approx(G["ratio"], abs=tol) and tr["ratio_set"] == G["ratio"]


def test_mechanical_advantage_is_one_over_radius(gripper):
    rep = gripper["rep_a"]
    tip = pt(rep, "Left finger tip")["id"]
    ma = next(m for m in rep["mechanical_advantage"] if m["point"] == tip)
    assert ma["unit"] == "N per N m" and ma["driver"] == "Left hinge" and ma["kind"] == "single"
    assert ma["N_per_Nm"] == pytest.approx(1000.0 / L, rel=1e-9)         # 1 / (0.060 m) = 16.67 N per N m
    assert ma["mean"] == pytest.approx(1000.0 / L, rel=1e-9)
    right = next(m for m in rep["mechanical_advantage"] if m["point"] == pt(rep, "Right finger tip")["id"])
    assert right["N_per_Nm"] == pytest.approx(1000.0 / L, rel=1e-9)       # through the coupling, same lever
    shared = next(m for m in rep["mechanical_advantage"] if m["kind"] == "shared")
    assert shared["N_per_Nm"] == pytest.approx(1000.0 / (2 * L), rel=1e-9)  # the motor's work shared by two tips
    com = next(m for m in rep["mechanical_advantage"] if m["point"] == pt(rep, "Left finger COM")["id"])
    assert com["mean"] == pytest.approx(1000.0 / (L / 2), rel=1e-9)


def test_joint_range_used_against_the_limits(gripper):
    rep = gripper["rep_a"]
    left = next(r for r in rep["joint_ranges"] if r["joint"] == "Left hinge")
    assert left["unit"] == "deg" and left["min"] == pytest.approx(0.0, abs=1e-12)
    assert left["max"] == pytest.approx(G["closed_deg"], rel=1e-12)
    assert left["limit"] == pytest.approx([-G["limit_open_deg"], G["limit_closed_deg"]])
    span = G["limit_open_deg"] + G["limit_closed_deg"]
    assert left["used_pct"] == pytest.approx(G["closed_deg"] / span * 100, rel=1e-9)         # 50 %
    assert left["margin_to_limit"] == pytest.approx(G["limit_closed_deg"] - G["closed_deg"], rel=1e-9)
    assert left["at_limit"] is False
    right = next(r for r in rep["joint_ranges"] if r["joint"] == "Right hinge")
    assert right["min"] == pytest.approx(-G["closed_deg"]) and right["max"] == pytest.approx(0.0, abs=1e-12)
    assert right["limit"] == pytest.approx([-G["limit_closed_deg"], G["limit_open_deg"]])


def test_speed_is_radius_times_joint_rate_and_steady(gripper):
    rep = gripper["rep_a"]
    tip = pt(rep, "Left finger tip")["id"]
    sp = rep["speed"][tip]
    assert sp[:-1] == pytest.approx(L * OMEGA, rel=1e-9)                # the last sample's rate is the end-of-ramp zero
    assert rep["peak_speed"][tip]["value"] == pytest.approx(L * OMEGA, rel=1e-9) and rep["peak_speed"][tip]["steady"]
    # no gravity-free centripetal surprise: |a| = r omega^2 on the arc
    assert rep["accel"][tip][:-1] == pytest.approx(L * OMEGA ** 2, rel=1e-6)


def test_analytic_velocity_and_acceleration_match_finite_differences(gripper):
    """Torque-driven study B accelerates: |v| and |a| from the joint chain agree with the numerical derivatives of
    the stored path (central differences, error O(dt^2))."""
    rep, res = gripper["rep_b"], gripper["res_b"]
    tip = pt(rep, "Left finger tip")["id"]
    X, t = rep["paths"][tip], res.t
    v_fd = np.gradient(X, t, axis=0)
    sp = rep["speed"][tip]
    assert np.linalg.norm(v_fd, axis=1)[1:-1] == pytest.approx(sp[1:-1], rel=3e-3, abs=1e-3 * sp.max())
    a_fd = np.gradient(v_fd, t, axis=0)
    ac = rep["accel"][tip]
    assert np.linalg.norm(a_fd, axis=1)[3:-3] == pytest.approx(ac[3:-3], rel=2e-2, abs=1e-2 * ac.max())
    # the torque-driven run starts from rest and the closing gap shrinks to the number in the explanation text
    assert sp[0] == 0.0 and not rep["peak_speed"][tip]["steady"]
    assert rep["peak_speed"][tip]["t"] == pytest.approx(res.t[-1])
    assert rep["driver_effort"]["Left hinge"]["peak"] == pytest.approx(G["motor_torque_Nm"], rel=1e-12)


def test_events_and_workspace(gripper):
    rep = gripper["rep_a"]
    assert rep["events"][0]["text"] == "motion starts" and rep["events"][0]["t"] == 0.0
    ws = rep["workspace"]
    assert ws["max"][1] == pytest.approx(L, rel=1e-9) and ws["min"][0] == pytest.approx(-P, rel=1e-9)
    assert ws["unit"] == "mm"


# ------------------------------------------------------------------------------------------------ drone rotors
def test_rotor_tip_speed_is_omega_times_radius(rotors):
    rep = rotors["rep"]
    omega = DRONE["rpm"] * 2 * math.pi / 60
    tips = [p for p in rep["points"] if p["kind"] == "tip"]
    assert len(tips) == 4
    for p in tips:
        pid = p["id"]
        assert rep["aliased"][pid]                                          # 6000 rpm at 100 samples/s: samples alias
        assert rep["speed"][pid][-1] == pytest.approx(omega * DRONE["rotor_r"], rel=1e-9)
        assert rep["peak_speed"][pid]["value"] == pytest.approx(omega * DRONE["rotor_r"], rel=1e-9)
        assert rep["radius_of_curvature"][pid] == pytest.approx(DRONE["rotor_r"], rel=1e-6)   # a circle, analytic
        assert rep["arc"][pid]["about"].endswith("axis")
        ramp = DRONE["ramp_s"]
        # path length = integral of the analytic speed: ramp (half) + constant part
        expected = DRONE["rotor_r"] * omega * (ramp / 2 + (DRONE["duration_s"] - ramp))
        assert rep["path_length_mm"][pid] == pytest.approx(expected, rel=2e-3)
        assert "analytic speed" in rep["path_length_method"][pid]
    assert rep["mechanical_advantage"] == []                                # thrust-model rotors: no tip-force claim
    assert rep["workspace"] is None                                         # aliased paths are not drawn
    assert any("too far apart" in s for s in rep["explanation"])


# ------------------------------------------------------------------------------------------------ the explanation
TOKEN = re.compile(r"[−-]?\d+(?:\.\d+)?")


def _names(rep):
    out = {rep["study"], rep.get("project", "")}
    for p in rep["points"]:
        out |= {p["name"], p["body_name"]}
    for r in rep["joint_ranges"]:
        out.add(r["joint"])
    for tr in rep["transmission"]:
        out |= {tr["from"], tr["to"]}
    for d in rep["drivers"]:
        out.add(d["joint"])
    return sorted((n for n in out if n), key=len, reverse=True)


def unmatched_numbers(rep, sentences=None):
    """Numbers printed in the sentences (names removed) that are not in the report's register of computed numbers."""
    avail = Counter(e["text"] for e in rep["explanation_numbers"])
    bad = []
    for s in (rep["explanation"] if sentences is None else sentences):
        text = s
        for n in _names(rep):
            text = text.replace(n, " ")
        for tok in TOKEN.findall(text):
            if avail[tok] > 0:
                avail[tok] -= 1
            else:
                bad.append((tok, s))
    return bad


def resolve_source(rep, source):
    """The report value ``source`` names (a dotted path; ``limit_span`` is the width of a joint's limit range)."""
    cur = rep
    for part in source.split("."):
        if part == "limit_span":
            return cur["limit"][1] - cur["limit"][0]
        cur = cur[int(part)] if isinstance(cur, list) else cur[part]
    return cur


def check_register(rep):
    """Every registered number equals the report field it names, and its text is that value to the digits shown."""
    for e in rep["explanation_numbers"]:
        v = resolve_source(rep, e["source"])
        assert v == pytest.approx(e["value"], rel=1e-9, abs=1e-12), e
        txt = e["text"].replace("−", "-")
        dec = len(txt.split(".")[1]) if "." in txt else 0
        # three significant digits: the digits after the point, or the leading three digits of a large number
        assert abs(float(txt) - e["value"]) <= max(0.5 * 10 ** (-dec), 5e-3 * abs(e["value"])) + 1e-12, e


@pytest.mark.parametrize("which", ["rep_a", "rep_b"])
def test_explanation_contains_only_computed_numbers(gripper, which):
    rep = gripper[which]
    assert len(rep["explanation"]) >= 8
    assert unmatched_numbers(rep) == []
    check_register(rep)
    # a sentence with an invented number is caught by the same check
    assert unmatched_numbers(rep, rep["explanation"] + ["The left finger tip moves 77.7 mm."]) == [
        ("77.7", "The left finger tip moves 77.7 mm.")]


def test_explanation_sentences_for_study_a_state_the_hand_calc(gripper):
    rep = gripper["rep_a"]
    text = "\n".join(rep["explanation"])
    r = f"{L:.1f}"
    assert f"The Left finger tip moves {L * math.radians(20):.1f} mm along an arc of radius {r} mm about the Left hinge " \
           f"while the joint turns 20.0°." in text
    assert "The Right hinge mirrors the Left hinge through the coupling (ratio −1.00)." in text
    assert f"closes from {2 * P - H:.1f} mm to {gripper_gap_mm(math.radians(20)):.1f} mm in 1.00 s" in text
    assert f"moves at a steady {L * OMEGA:.1f} mm/s" in text
    assert f"{1000 / L:.1f} N per N·m of Left hinge torque" in text
    assert "uses 50.0 % of its 40.0° range" in text


def test_explanation_for_study_b_has_the_peak_and_the_motor_torque(gripper):
    rep = gripper["rep_b"]
    text = "\n".join(rep["explanation"])
    assert re.search(r"Peak speed of the Left finger tip is \d+\.?\d* mm/s at t = 0\.0800 s", text)
    assert "applies the commanded torque, at most 0.00200 N·m" in text
    assert re.search(r"closes from 56\.0 mm to 8\.38 mm in 0\.0800 s", text)
    d = rep["distances"][0]
    assert d["end"] == pytest.approx(gripper_gap_mm(rep["joint_ranges"][0]["end"] * math.pi / 180), abs=1e-3)


def test_explanation_for_rotors_is_consistent(rotors):
    rep = rotors["rep"]
    assert unmatched_numbers(rep) == []
    check_register(rep)


# ------------------------------------------------------------------------------------------------ user points, storage
def test_user_point_and_distance(gripper, tmp_path):
    s = gripper["session"]
    a = gripper["A"]
    res = gripper["res_a"]
    body = s.project.assembly.bodies[1]
    K.add_user_point(s.data_dir, a.id, "Mark", body.id, [-P, 45.0, 0.0], "mm")
    K.add_user_distance(s.data_dir, a.id, "Mark", "Right finger tip")
    try:
        rep = K.analyse(s.project, a, res, session=s, save=False)
        m = pt(rep, "Mark")
        assert m["kind"] == "user" and m["ref"] == pytest.approx([-P, 45.0, 0.0])
        assert rep["speed"][m["id"]][:-1] == pytest.approx(45.0 * OMEGA, rel=1e-9)
        assert rep["radius_of_curvature"][m["id"]] == pytest.approx(45.0, rel=1e-6)
        assert rep["path_length_mm"][m["id"]] == pytest.approx(45.0 * math.radians(20), rel=1e-5)
        d = next(d for d in rep["distances"] if d["kind"] == "distance")
        th = OMEGA * res.t
        # Mark: (-p + 45 sin(th), 45 cos(th)); right tip: (p - L sin(th), L cos(th))
        exp = np.hypot((P - L * np.sin(th)) - (-P + 45 * np.sin(th)), (L - 45) * np.cos(th))
        assert d["d"] == pytest.approx(exp, abs=1e-6)
        assert unmatched_numbers(rep) == []
    finally:
        (s.data_dir / K.POINTS_NAME).unlink(missing_ok=True)
    with pytest.raises(ValueError):
        K.add_user_point(s.data_dir, a.id, "bad", body.id, [1.0, 2.0])
    (s.data_dir / K.POINTS_NAME).unlink(missing_ok=True)


def test_save_load_roundtrip_next_to_mbd_json(gripper):
    s, a, rep = gripper["session"], gripper["A"], gripper["rep_a"]
    d = s.data_dir / "results" / a.id
    assert (d / "mbd.json").exists() and (d / "kinematics.json").exists() and (d / "kinematics.npz").exists()
    js = json.loads((d / "kinematics.json").read_text())
    assert js["format"] == K.FORMAT and js["explanation"] == rep["explanation"] and "paths" not in js
    assert all("N_per_Nm" not in m for m in js["mechanical_advantage"])
    assert K.is_fresh(d)
    back = K.load(d)
    assert back["explanation"] == rep["explanation"] and back["explanation_numbers"] == rep["explanation_numbers"]
    for pid, X in rep["paths"].items():
        assert np.array_equal(back["paths"][pid], X)
        assert np.array_equal(back["speed"][pid], rep["speed"][pid])
    for m, m2 in zip(rep["mechanical_advantage"], back["mechanical_advantage"]):
        assert np.array_equal(m["N_per_Nm"], m2["N_per_Nm"])
    assert np.array_equal(back["distances"][0]["d"], rep["distances"][0]["d"]) and np.array_equal(back["t"], rep["t"])
    assert unmatched_numbers(back) == []
    check_register(back)
    assert K.load(d / "nothing") is None
    # a newer motion result makes the stored analysis stale
    os.utime(d / "mbd.npz", None)
    assert not K.is_fresh(d)
    os.utime(d / "kinematics.json", None)
    assert K.is_fresh(d)
    # the stored analysis survives saving the project somewhere else
    s2 = Session()
    s2.open(gripper["path"])
    new = s2.save(gripper["path"].parent / "copy" / "gripper_copy.ocae")
    assert K.load(s2.data_dir / "results" / a.id)["explanation"] == rep["explanation"] and new.exists()


# ------------------------------------------------------------------------------------------------ the hub payload
def project(path, name="gripper"):
    return {"id": "t", "kind": "studio", "path": str(path), "name": name}


def f32(b64, cols=None):
    a = np.frombuffer(base64.b64decode(b64), dtype="<f4")
    return a.reshape(-1, cols) if cols else a


def test_hub_payload_has_paths_and_the_panel(gripper):
    d = HM.motion(project(gripper["path"]), gripper["A"].id)
    kin = d["kinematics"]
    assert kin and kin["stored"] and "error" not in kin
    assert kin["explanation"] == gripper["rep_a"]["explanation"]
    n = len(d["t"])
    drawn = [p for p in kin["points"] if p["draw"]]
    assert {p["name"] for p in drawn} == {"Left finger COM", "Left finger tip", "Right finger COM", "Right finger tip"}
    for p in drawn:
        X = f32(kin["paths"][p["id"]], 3)
        assert X.shape == (n, 3) and len(kin["speed"][p["id"]]) == n
        assert X == pytest.approx(gripper["rep_a"]["paths"][p["id"]], abs=1e-3)    # decimation keeps every sample (101 < 600)
    assert kin["speed_max"] == pytest.approx(L * OMEGA, rel=1e-6)
    assert {r["joint"] for r in kin["joint_ranges"]} == {"Left hinge", "Right hinge"}
    assert kin["transmission"][0]["ratio"] == pytest.approx(-1.0)
    assert kin["distances"][0]["name"].startswith("gap between") and kin["mechanical_advantage"]
    assert kin["events"][0]["text"] == "motion starts" and d["events"] == kin["events"]
    # joint-name chips and the path of a point are in the payload JSON-safe, and it stays small
    assert len(json.dumps(d)) < 250_000
    # the gap and the tip speed are channels, so the time plot and /api/hub/plots get them
    names = {c["name"] for c in d["channels"]}
    assert any(n_.startswith("gap between") for n_ in names) and "Left finger tip: speed" in names
    for c in d["channels"]:
        assert len(c["values"]) == n


def test_hub_plots_include_gap_speed_and_advantage(gripper):
    pl = HM.plots(project(gripper["path"]), gripper["A"].id)
    q = {i["y"]["label"]: i for i in pl}
    assert {"distance", "point speed", "point acceleration", "mechanical advantage"} <= set(q)
    gap = q["distance"]
    assert gap["y"]["unit"] == "mm" and gap["discipline"] == "mbd"
    t = gripper["res_a"].t
    assert gap["series"][0]["y"] == pytest.approx([gripper_gap_mm(OMEGA * x) for x in t], abs=1e-3)
    assert q["mechanical advantage"]["y"]["unit"] == "N per N·m"


def test_hub_computes_when_nothing_is_stored_and_never_writes(gripper, tmp_path):
    path = _copy_example(tmp_path, "gripper")
    s, a, _ = _open_run(path, "A ")
    d = s.data_dir / "results" / a.id
    assert not (d / "kinematics.json").exists()
    out = HM.motion(project(path), a.id)
    assert out["kinematics"]["explanation"] and out["kinematics"]["stored"] is False
    assert not (d / "kinematics.json").exists()                               # a GET never writes
    assert any(n.startswith("Kinematics: Computed from") for n in out["notes"])


def test_hub_without_a_motion_result_has_no_kinematics(tmp_path):
    path = _copy_example(tmp_path, "gripper")
    d = HM.motion(project(path))
    assert d["kind"] is None and "kinematics" not in d


def test_hub_rotor_paths_are_not_drawn(rotors):
    d = HM.motion(project(rotors["path"], "drone_rotors"), rotors["study"].id)
    kin = d["kinematics"]
    assert kin["paths"] == {} and all(not p["draw"] and p["aliased"] for p in kin["points"])
    assert any("too far apart" in s for s in kin["explanation"])
    assert any(c["name"].endswith("tip: speed") for c in d["channels"])


# ------------------------------------------------------------------------------------------------ commands
@pytest.fixture
def engine(tmp_path):
    from opencae.engine.engine import Engine
    path = _copy_example(tmp_path, "gripper")
    s = Session()
    s.open(path)
    return Engine(session=s)


def test_commands_are_registered():
    from opencae.engine import load_commands
    from opencae.engine.core import REGISTRY, match_command
    load_commands()
    for line, name in (("run kinematics", "run kinematics"), ("run kinematics on A", "run kinematics"),
                       ("explain motion", "explain motion"), ("path of left finger tip", "path of"),
                       ("track point mark on left finger at -30,45,0", "track point"),
                       ("distance between a and b", "distance between"), ("plot gap", "plot")):
        cmd, args, _ = match_command(line)
        assert cmd is not None and cmd.name == name, line
        assert REGISTRY[name].group == "Motion" and REGISTRY[name].examples
    assert match_command("run kinematics on A - prescribed closing")[1]["study"] == "A - prescribed closing"
    assert match_command("track point mark on left finger at -30, 45, 0")[1]["coords"] == "-30, 45, 0"


def test_run_kinematics_runs_the_motion_study_when_needed_and_explains(engine):
    r = engine.execute("run kinematics on A")
    assert r.kind == "ok", r.text
    s = engine.session
    a = next(x for x in s.project.studies if x.name.startswith("A "))
    d = s.data_dir / "results" / a.id
    assert (d / "mbd.json").exists() and (d / "kinematics.json").exists() and (d / "kinematics.npz").exists()
    assert "the motion study was run first" in r.text
    assert "along an arc of radius 60.0 mm about the Left hinge" in r.text
    assert r.table is not None and r.table.columns[0] == "point"
    assert r.data["explanation"] and r.job and r.job["status"] == "done" and "explain motion" in r.chips
    tip = next(p for p in r.data["points"] if p["name"] == "Left finger tip")
    assert tip["radius_of_curvature_mm"] == pytest.approx(L, rel=1e-6)
    # a second run reuses the stored motion result
    r2 = engine.execute("run kinematics on A")
    assert r2.kind == "ok" and "run first" not in r2.text


def test_explain_path_distance_plot_and_track_commands(engine):
    assert engine.execute("run kinematics on A").kind == "ok"
    ex = engine.execute("explain motion")
    assert ex.kind == "ok" and "How 'A - prescribed closing' moves" in ex.text
    assert ex.data["explanation"] and "mirrors" in ex.text
    # a body name gives its tip; a point name works too
    for text in ("left finger tip", "Left finger"):
        p = engine.execute(f"path of {text}")
        assert p.kind == "ok", p.text
        assert p.data["point"]["name"] == "Left finger tip" and p.data["radius_mm"] == pytest.approx(L, rel=1e-6)
        assert p.data["path_length_mm"] == pytest.approx(L * math.radians(20), rel=1e-5) and p.table.rows
    bad = engine.execute("path of the moon")
    assert bad.kind == "err" and "No tracked point" in bad.text and bad.chips
    # track a point, then follow it and measure to it
    t = engine.execute("track point mark on left finger at -30,45,0")
    assert t.kind == "ok", t.text
    assert t.data["body"] == "Left finger" and t.data["path_length_mm"] == pytest.approx(45 * math.radians(20), rel=1e-5)
    pm = engine.execute("path of mark")
    assert pm.kind == "ok" and pm.data["radius_mm"] == pytest.approx(45.0, rel=1e-6)
    dist = engine.execute("distance between mark and right finger tip")
    assert dist.kind == "ok" and dist.data["start"] == pytest.approx(math.hypot(2 * P, L - 45), rel=1e-9)
    assert "smallest" in dist.text
    # the new point and the new distance are now part of the explanation
    ex2 = engine.execute("explain motion")
    assert "The mark moves" in ex2.text and "distance between mark and Right finger tip" in ex2.text
    assert unmatched_numbers(K.load(engine.session.data_dir / "results" /
                                    next(x for x in engine.session.project.studies if x.name.startswith("A ")).id)) == []
    # errors say what is wrong
    assert "three coordinates" in engine.execute("track point x on left finger at 1,2").text
    assert engine.execute("track point x on palm at 1,2,3").kind == "err"
    assert engine.execute("distance between mark and mark").kind == "err"


def test_plot_command_gives_the_series_and_can_save_a_picture(engine, tmp_path):
    assert engine.execute("run kinematics on A").kind == "ok"
    r = engine.execute("plot gap")
    assert r.kind == "ok" and "gap between" in r.text and "▁" in r.text or "█" in r.text
    item = r.data["plot"]
    assert item["y"]["unit"] == "mm" and len(item["series"][0]["y"]) == 101
    assert item["series"][0]["y"][0] == pytest.approx(2 * P - H, abs=1e-3)
    out = tmp_path / "gap.png"
    r2 = engine.execute(f"plot gap save={out}")
    assert r2.kind == "ok" and (out.exists() or "matplotlib is not installed" in r2.text)
    adv = engine.execute("plot advantage")
    assert adv.kind == "ok" and adv.data["plot"]["y"]["unit"] == "N per N·m"
    assert engine.execute("plot weather").kind == "err"
    assert engine.execute("plot speed").data["plot"]["y"]["unit"] == "mm/s"


def test_commands_without_motion_study_or_result_say_so(tmp_path):
    from opencae.engine.engine import Engine
    s = Session()
    s.open(EXAMPLES / "projects" / "cantilever_beam.ocae")
    e = Engine(session=s)
    r = e.execute("explain motion")
    assert r.kind == "err" and "no motion study" in r.text
    e2 = Engine(session=Session())
    assert "no motion study" in e2.execute("run kinematics").text
    path = _copy_example(tmp_path, "gripper")
    s3 = Session()
    s3.open(path)
    e3 = Engine(session=s3)
    r3 = e3.execute("explain motion")
    assert r3.kind == "err" and "no result yet" in r3.text and any("run kinematics" in c for c in r3.chips)
    assert e3.execute("run kinematics on nothing like it").kind == "err"


# ------------------------------------------------------------------------------------------------ front end
def _python_with_playwright():
    for c in (sys.executable, "/usr/local/bin/python3", shutil.which("python3") or "", "/usr/bin/python3"):
        if c and Path(c).exists():
            if subprocess.run([c, "-c", "import playwright.sync_api"], capture_output=True).returncode == 0:
                return c
    return None


DRIVER = textwrap.dedent(r'''
import json, sys, threading, http.server, socketserver
from pathlib import Path
from playwright.sync_api import sync_playwright

cfg = json.load(open(sys.argv[1]))
WEB, DATA, SHOTS = Path(cfg["web"]), Path(cfg["data"]), Path(cfg["shots"])
HTML = """<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<style>:root{--panel:#151d24;--panel2:#1a242c;--ink:#e2e9ef;--ink2:#a7b4bf;--ink3:#7b8893;--rule:#283540;--accent:#f3864a;
--accent2:#79afe0;--stage:#18222a;--stage2:#0f171d}body{margin:0;background:#0e1419;color:#e2e9ef;font:14px system-ui;padding:12px}</style>
</head><body><div id=m></div><script src="/hub/motion.js"></script><script>
const q = new URLSearchParams(location.search);
fetch('/data/' + q.get('d') + '.json').then(r => r.json()).then(d => {
  window.H = HubMotion.mount(document.getElementById('m'), d, {webgl: q.get('gl') === '1'}); window.READY = true; });
</script></body></html>"""

class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        p = self.path.split('?')[0]
        ct = 'application/javascript'
        if p == '/': body, ct = HTML.encode(), 'text/html'
        elif p.startswith('/vendor/'): body = (WEB / 'vendor' / p[8:]).read_bytes()
        elif p == '/hub/motion.js': body = (WEB / 'hub' / 'motion.js').read_bytes()
        elif p.startswith('/data/'): body, ct = (DATA / p[6:]).read_bytes(), 'application/json'
        else:
            self.send_response(404); self.end_headers(); return
        self.send_response(200); self.send_header('Content-Type', ct); self.send_header('Content-Length', str(len(body)))
        self.end_headers(); self.wfile.write(body)

srv = socketserver.ThreadingTCPServer(('127.0.0.1', 0), H)
port = srv.server_address[1]
threading.Thread(target=srv.serve_forever, daemon=True).start()

PIXELS = """() => {
  let out = {n: 0, hash: 0, colours: 0, warm: 0};
  const seen = new Set();
  for (const cv of document.querySelectorAll('.hm-stage canvas')) {
    const t = document.createElement('canvas'); t.width = cv.width; t.height = cv.height;
    const g = t.getContext('2d'); g.drawImage(cv, 0, 0);
    const d = g.getImageData(0, 0, t.width, t.height).data;
    let hash = 0;
    for (let i = 0; i < d.length; i += 4) {
      if (d[i + 3] > 40) { seen.add((d[i] >> 5) * 64 + (d[i + 1] >> 5) * 8 + (d[i + 2] >> 5));
        // speed ramp colours: blue (59,130,246) ... red (232,69,60): saturated pixels the grey/blue-grey bodies never have
        const mx = Math.max(d[i], d[i + 1], d[i + 2]), mn = Math.min(d[i], d[i + 1], d[i + 2]);
        if (mx - mn > 120 && d[i + 3] > 200) out.warm++; }
      hash = (hash * 31 + d[i] + 7 * d[i + 1] + 13 * d[i + 2] + d[i + 3]) >>> 0;
    }
    out.n++; out.hash = (out.hash * 17 + hash) >>> 0;
  }
  out.colours = seen.size;
  return out; }"""

results = []
with sync_playwright() as p:
    for job in cfg["jobs"]:
        args = ["--use-gl=swiftshader", "--enable-unsafe-swiftshader"]
        b = p.chromium.launch(args=args)
        pg = b.new_page(viewport={'width': 1280, 'height': 1700}, device_scale_factor=1)
        msgs = []
        pg.on('console', lambda m: msgs.append(m.text))
        pg.on('pageerror', lambda e: msgs.append('PAGEERROR ' + str(e)))
        pg.goto(f"http://127.0.0.1:{port}/?d={job['data']}&gl={1 if job['webgl'] else 0}")
        pg.wait_for_function('window.READY === true', timeout=30000)
        pg.wait_for_function('H.getState().renderer !== null', timeout=30000)
        pg.wait_for_timeout(500)
        r = {"name": job["name"], "state0": pg.evaluate('H.getState()')}
        pg.evaluate('H.pause(); H.seek(H.getState().T * 0.6)'); pg.wait_for_timeout(500)
        r["pix_on"] = pg.evaluate(PIXELS)
        r["toggle"] = pg.locator('[data-hm=paths-toggle]').count()
        pg.evaluate('H.setPaths(false)'); pg.wait_for_timeout(400)
        r["state_off"] = pg.evaluate('H.getState()'); r["pix_off"] = pg.evaluate(PIXELS)
        pg.evaluate('H.setPaths(true)'); pg.wait_for_timeout(400)
        r["pix_on2"] = pg.evaluate(PIXELS)
        # the visible checkbox switches the traces too
        if r["toggle"]:
            pg.locator('[data-hm=paths-toggle]').click(); pg.wait_for_timeout(300)
            r["state_clicked"] = pg.evaluate('H.getState()')
            pg.locator('[data-hm=paths-toggle]').click(); pg.wait_for_timeout(300)
        # panel
        r["panel"] = pg.locator('[data-hm=kinematics]').count()
        r["expl"] = pg.locator('[data-hm=explanation] li').all_inner_texts()
        r["bars"] = pg.locator('[data-hm=range-bar]').count()
        r["panel_text"] = pg.inner_text('[data-hm=kinematics]')
        r["ramp"] = pg.locator('.hm-ramp').count()
        # a "Plot gap" button selects the gap in the time plot (its legend names it)
        if pg.get_by_text('Plot gap').count():
            pg.get_by_text('Plot gap').first.click(); pg.wait_for_timeout(300)
            r["legend"] = pg.inner_text('.hm-legend')
        if pg.get_by_text('t = 0.000 s').count() == 0 and pg.locator('.hm-kin li button').count():
            pg.locator('.hm-kin li button').first.click(); pg.wait_for_timeout(300)
            r["after_event"] = pg.inner_text('[data-hm=time]')
        pg.evaluate('H.seek(H.getState().T * 0.6)'); pg.wait_for_timeout(400)
        if job.get("shot"):
            pg.screenshot(path=str(SHOTS / job["shot"]), full_page=True)
        pg.evaluate('H.destroy()'); r["after_destroy"] = pg.evaluate("document.getElementById('m').children.length")
        r["errors"] = [m for m in msgs if 'GL Driver' not in m and 'GPU stall' not in m and 'willReadFrequently' not in m]
        results.append(r)
        b.close()
print("RESULTS:" + json.dumps(results))
''')


@pytest.fixture(scope="module")
def frontend_run(gripper, rotors, tmp_path_factory):
    py = _python_with_playwright()
    if py is None:
        pytest.skip("python playwright is not installed")
    tmp = tmp_path_factory.mktemp("kin_front")
    data = tmp / "data"
    data.mkdir()
    (data / "gripper.json").write_text(json.dumps(HM.motion(project(gripper["path"]), gripper["A"].id)))
    (data / "gripper_b.json").write_text(json.dumps(HM.motion(project(gripper["path"]), gripper["B"].id)))
    (data / "rotors.json").write_text(json.dumps(HM.motion(project(rotors["path"], "drone_rotors"),
                                                           rotors["study"].id)))
    shots = Path(SHOTS_ENV) if SHOTS_ENV else tmp / "shots"
    shots.mkdir(parents=True, exist_ok=True)
    jobs = [{"name": "gripper_webgl", "data": "gripper", "webgl": True, "shot": "kin_gripper_webgl.png"},
            {"name": "gripper_2d", "data": "gripper", "webgl": False, "shot": "kin_gripper_2d.png"},
            {"name": "gripper_b_2d", "data": "gripper_b", "webgl": False, "shot": "kin_gripper_b_2d.png"},
            {"name": "rotors_2d", "data": "rotors", "webgl": False, "shot": "kin_rotors_2d.png"}]
    cfg = tmp / "cfg.json"
    cfg.write_text(json.dumps({"web": str(WEB), "data": str(data), "shots": str(shots), "jobs": jobs}))
    drv = tmp / "driver.py"
    drv.write_text(DRIVER)
    r = subprocess.run([py, str(drv), str(cfg)], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stderr[-3000:]
    line = next(x for x in r.stdout.splitlines() if x.startswith("RESULTS:"))
    out = {x["name"]: x for x in json.loads(line[len("RESULTS:"):])}
    out["_shots"] = shots
    return out


@pytest.mark.parametrize("name,renderer,canvases", [("gripper_webgl", "webgl", 1), ("gripper_2d", "2d", 3)])
def test_frontend_path_traces_and_panel(frontend_run, gripper, name, renderer, canvases):
    r = frontend_run[name]
    assert r["errors"] == [], r["errors"]
    s0 = r["state0"]
    assert s0["renderer"] == renderer and s0["canvases"] == canvases and s0["paths"] == 4 and s0["pathsOn"] is True
    assert s0["kinPanel"] is True and r["toggle"] == 1 and r["ramp"] == 1
    # the traces are really drawn: the picture changes when they are switched off, and saturated speed colours appear
    assert r["pix_on"]["hash"] != r["pix_off"]["hash"]
    assert r["pix_on"]["warm"] > r["pix_off"]["warm"] + 20 or r["pix_on"]["colours"] > r["pix_off"]["colours"]
    assert r["pix_on"]["hash"] == r["pix_on2"]["hash"]                    # and back on: the same picture
    assert r["state_off"]["pathsOn"] is False and r["state_clicked"]["pathsOn"] is False   # the checkbox works
    # the panel shows the computed explanation, the range bars and the plot buttons
    assert r["panel"] == 1 and len(r["expl"]) == len(gripper["rep_a"]["explanation"])
    assert r["expl"] == gripper["rep_a"]["explanation"]
    assert r["bars"] == 2
    txt = r["panel_text"]
    low = txt.lower()                                                       # section headings are drawn in capitals
    for needle in ("Joint range used", "Transmission", "Left hinge → Right hinge", "ratio −1.00",
                   "Mechanical advantage", "Gaps and distances", "gap between Left finger tip and Right finger tip",
                   "Tracked points", "Events", "motion starts"):
        assert needle.lower() in low, needle
    assert "gap between" in r["legend"]
    assert r["after_destroy"] == 0


def test_frontend_other_studies_and_rotors(frontend_run):
    r = frontend_run["gripper_b_2d"]
    assert r["errors"] == [] and r["state0"]["paths"] == 4
    assert any("Peak speed of the Left finger tip" in s for s in r["expl"])
    assert r["pix_on"]["hash"] != r["pix_off"]["hash"]
    q = frontend_run["rotors_2d"]
    assert q["errors"] == [] and q["state0"]["paths"] == 0 and q["toggle"] == 0   # nothing to trace: no toggle
    assert q["panel"] == 1 and any("circle of radius 25.0 mm" in s for s in q["expl"])
    assert (frontend_run["_shots"] / "kin_gripper_2d.png").exists()


# ------------------------------------------------------------------------------------------------ motor example (M1)
def test_gripper_motor_explanation_mentions_the_motor_and_its_check(tmp_path):
    from opencae.assembly.motors import motor_check
    src = EXAMPLES / "projects" / "gripper_motor.ocae"
    if not src.exists():
        pytest.skip("the gripper_motor example is not built")
    path = _copy_example(tmp_path, "gripper_motor")
    s = Session()
    s.open(path)
    st = next(x for x in s.project.studies if x.name.startswith("A "))
    res = run_study(s.project, st, data_dir=s.data_dir)
    rep = K.analyse(s.project, st, res, session=s)
    assert rep["motors"] and rep["motors"][0]["checked"]
    m, mo = rep["motors"][0], s.project.assembly.motors[0]
    chk = motor_check(mo, res)
    assert m["required_peak_Nm"] == pytest.approx(chk["required_peak_Nm"]) and m["ok"] == chk["ok"]
    sent = next(x for x in rep["explanation"] if x.startswith(f"The motor {mo.name} drives"))
    assert "the largest torque needed is" in sent
    assert unmatched_numbers(rep) == []
    check_register(rep)
