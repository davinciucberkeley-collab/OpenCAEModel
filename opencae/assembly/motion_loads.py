"""Structural load cases of every component from a motion (multibody) result, and the motor system's effect.

This generalises the single-body static hold of :mod:`opencae.assembly.transfer` to every rigid body of the
assembly, moving or not, carrying other bodies or not, with or without a motor.

Load case of one rigid body B at one instant t (:func:`load_cases`), all vectors in B's CAD frame:

* support: the joint toward ground (B's parent joint): a fixed support on B's faces at that joint, i.e. the
  cylindrical faces coaxial with the joint axis, else the faces nearest the joint origin. A fixed support carries
  the full transmitted wrench (bearing + actuator / transmission torque about the axis). A grounded body has no
  joint toward ground: its mount is the largest planar face farthest from its joints (stated as an assumption;
  the command layer records it through ``ctx.assume``);
* loads, each on the faces of B nearest its point of action (statically exact: a uniform traction plus the moment
  of the offset, ``remote_force`` / ``moment`` loads):
  - every child joint: the wrench of the child on B = minus the transmitted wrench of the parent on the child
    (``reaction_*_total``), at the joint origin;
  - explicit applied loads of the motion study on B (profile factor at t);
  - a motor whose stator is B: its reaction torque ``-effort * axis`` on the motor mount faces (faces of B that
    touch the motor component, else coaxial cylinders, else the faces nearest the motor axis origin); the hinge it
    drives then carries only the bearing reaction (``reaction_*``, actuator excluded); the motor's mass is a load
    ``m_motor (g - a_G)`` at the motor centre of mass on the mount faces;
  - gravity and the inertial body load -m a: see below;
* equilibrium: the support reaction expected from the motion model (the parent-joint transmitted wrench; for a
  grounded body minus the sum of the loads). ``mbd_balance`` checks it against the loads before any FEA; after the
  solve, ``fea.equilibrium`` compares the FEA support reaction (sum of CalculiX RF at the supported nodes minus the
  external load lumped there; moment about the support point) with it.

Gravity and inertia (the documented choice). The rigid-body inertial field of B is
``a(x) = a_G + alpha x (x - G) + omega x (omega x (x - G))``. The structural load used here is its exact resultant:
a uniform body acceleration ``g - a_G`` on every element (the existing ``gravity`` load: CalculiX-equivalent
consistent nodal loads ``rho g_eff int N dV``, as ``*DLOAD GRAV``), plus the inertia moment
``-(I_G alpha + omega x I_G omega)`` distributed over B's surface as a zero-net-force ``moment`` load. The linear
variation of the tangential / centripetal acceleration across the part (``*DLOAD CENTRIF`` would add the
centripetal part) is not resolved: the resultant force and moment are exact, the distribution is approximate. For
the gripper hold (at rest) both are zero; for slender links spun fast this understates the distributed
centrifugal stretch. ``omega``, ``alpha`` and ``a_G`` come from the joint rates of the result (``q_dot``, ``q_ddot``)
propagated down the kinematic tree, not from finite differences.

Frames: as in :mod:`opencae.assembly.transfer`: assembly vector ``v`` -> CAD ``Rp^T R(t)^T v``; reference point
``x`` -> CAD ``Rp^T (x - t_p)``. Units: N, N m in the record; the structural study uses the project units.
"""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Callable, Optional

import numpy as np

from opencae.assembly.model import GROUND, get_mbd
from opencae.assembly.transfer import TransferRecord
from opencae.mbd.results import MBDResult, quat_to_matrix
from opencae.project.model import (AnalysisSettings, Constraint, EntityRef, Load, MaterialAssignment, MeshSettings,
                                   Study)
from opencae.utilities.units import get_unit_system

MOTION_LOADS_NOTE = ("motion loads: quasi-static structural snapshot of one instant of the motion result; "
                     "inertia enters as the rigid-body resultant (uniform g - a_G plus the inertia moment)")
RESIDUAL_LIMIT_PCT = 2.0
REPORT_COLUMNS = ["component", "load case", "max von Mises (MPa)", "safety factor vs yield", "max displacement (mm)",
                  "equilibrium residual (%)", "status", "assumptions"]


class MotionLoadsError(ValueError):
    """A motion load case cannot be made or solved (the message says why, in plain words)."""


# ------------------------------------------------------------------------------------------------ helpers
def mget(obj, key, default=None):
    """Field of a motor (M1's ``Motor`` dataclass, or a plain dict)."""
    if isinstance(obj, dict):
        return obj.get(key, default)
    return getattr(obj, key, default)


def motors_of(asm) -> list:
    """Motors of the assembly (``Assembly.motors``; empty when the model has none)."""
    return list(getattr(asm, "motors", None) or [])


def _v(x) -> np.ndarray:
    return np.asarray(x, float).reshape(3)


def _unit(x) -> np.ndarray:
    x = _v(x)
    n = np.linalg.norm(x)
    return x / n if n > 0 else x


def _load_result(mbd_study, result, data_dir) -> MBDResult:
    if result is not None:
        return result
    rs = getattr(mbd_study, "results", None)
    if data_dir is None or rs is None or not rs.directory:
        raise MotionLoadsError(f"the motion study '{mbd_study.name}' has no result: run it first")
    return MBDResult.load(Path(data_dir) / rs.directory)


def _bodies(project, bodies, data_dir):
    if bodies is not None:
        return bodies
    from opencae.assembly.massprops import _regenerate
    return _regenerate(project, Path(data_dir) if data_dir else None)


def _parent_joint(asm, bid):
    return next((j for j in asm.joints if j.child == bid), None)


def _resolve_bodies(asm, components) -> list:
    """Rigid bodies named by ``components`` ("all"/"assembly", or ids / names of bodies or components)."""
    if components in (None, "all", "assembly", "everything") or components == ["all"]:
        return list(asm.bodies)
    names = [components] if isinstance(components, str) else list(components)
    out = []
    for n in names:
        key = str(n).strip().lower()
        rb = next((b for b in asm.bodies if b.id == n or b.name.lower() == key), None)
        if rb is None:
            c = next((c for c in asm.components if c.id == n or c.body_id == n or c.name.lower() == key), None)
            rb = asm.body_of_component(c.id) if c is not None else None
        if rb is None:
            raise MotionLoadsError(f"'{n}' is not a component or rigid body of the assembly (known: "
                                   + ", ".join(b.name for b in asm.bodies) + ")")
        if rb not in out:
            out.append(rb)
    return out


def _motor_component_ids(asm) -> set:
    return {cid for m in motors_of(asm) for cid in (mget(m, "component_ids") or [])}


# ------------------------------------------------------------------------------------------------ faces
def _face_dist(face, point) -> float:
    lo, hi = (np.asarray(v, float) for v in face.bbox)
    q = np.minimum(np.maximum(point, lo), hi)
    return float(np.linalg.norm(point - q))


def _cylinder_axis(body, index):
    """(point, unit direction) of a cylindrical face, or None."""
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.GeomAbs import GeomAbs_Cylinder
        from opencae.geometry.occ_kernel import faces_of
        from OCP.TopAbs import TopAbs_REVERSED
        face = faces_of(body.shape)[index]
        s = BRepAdaptor_Surface(face)
        if s.GetType() != GeomAbs_Cylinder:
            return None
        ax = s.Cylinder().Axis()
        loc, d = ax.Location(), ax.Direction()
        concave = face.Orientation() == TopAbs_REVERSED  # a bore (hole), not a boss / rounded end
        return np.array([loc.X(), loc.Y(), loc.Z()]), _unit([d.X(), d.Y(), d.Z()]), bool(concave)
    except Exception:  # noqa: BLE001 - no OCC shape: treated as not cylindrical
        return None


def _face_entry(gid, body, index, why) -> dict:
    f = body.faces[index]
    return {"body": gid, "index": int(index), "area": float(f.area), "centroid": [float(x) for x in f.centroid],
            "why": why}


def _coaxial_faces(geo, point, axis) -> list:
    bores, other = [], []
    for gid, body in geo.items():
        tol = 1e-6 * max(body.size, 1.0)
        for f in body.faces:
            if f.surface_type != "cylinder":
                continue
            ca = _cylinder_axis(body, f.index)
            if ca is None:
                continue
            c, d, concave = ca
            r = point - c
            if np.linalg.norm(np.cross(d, axis)) < 1e-6 and np.linalg.norm(r - (r @ d) * d) <= tol:
                (bores if concave else other).append(_face_entry(
                    gid, body, f.index, "bore coaxial with the joint axis" if concave
                    else "cylindrical face coaxial with the joint axis"))
    return bores or other  # a pin bears in its bore; an outer rounded end only when there is no bore


def _nearest_faces(geo, point, why="face nearest the point of action") -> list:
    cand = []
    for gid, body in geo.items():
        for f in body.faces:
            cand.append((_face_dist(f, point), gid, f.index))
    if not cand:
        return []
    dmin = min(c[0] for c in cand)
    size = max(b.size for b in geo.values())
    tol = 1e-6 * max(size, 1.0)
    return [_face_entry(gid, geo[gid], i, f"{why} (distance {d:.4g})") for d, gid, i in cand if d <= dmin + tol]


def _line_hits_box(o, d, lo, hi, tol) -> bool:
    """Does the line o + s d (s real) pass through the box [lo, hi] grown by tol?"""
    s0, s1 = -np.inf, np.inf
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if o[k] < lo[k] - tol or o[k] > hi[k] + tol:
                return False
            continue
        a, b = (lo[k] - tol - o[k]) / d[k], (hi[k] + tol - o[k]) / d[k]
        s0, s1 = max(s0, min(a, b)), min(s1, max(a, b))
    return s0 <= s1


def _axis_plane_faces(geo, point, axis) -> list:
    """Planar faces whose plane contains the joint axis line and whose extent it crosses (a hinge on a face)."""
    out = []
    for gid, body in geo.items():
        tol = 1e-6 * max(body.size, 1.0)
        for f in body.faces:
            if f.normal is None or abs(float(np.dot(f.normal, axis))) > 1e-6:
                continue
            if abs(float(np.dot(np.asarray(f.centroid) - point, f.normal))) > tol:
                continue
            lo, hi = (np.asarray(v, float) for v in f.bbox)
            if _line_hits_box(point, axis, lo, hi, tol):
                out.append(_face_entry(gid, body, f.index, "planar face containing the joint axis"))
    return out


def _joint_faces(geo, point, axis, kind) -> list:
    """Faces of a body at a joint: coaxial cylinders (revolute), else planar faces containing the joint axis
    (revolute), else the faces nearest the joint origin."""
    if kind in ("revolute",) and axis is not None:
        hits = _coaxial_faces(geo, point, axis) or _axis_plane_faces(geo, point, _unit(axis))
        if hits:
            return hits
    return _nearest_faces(geo, point, "face nearest the joint origin")


def _spread_note(body_name, what, faces) -> str:
    return (f"{what} acts on face " + ", ".join(str(f["index"] + 1) for f in faces) + f" of '{body_name}' "
            f"({faces[0]['why'] if faces else ''}): spread over the whole face, statically exact; local pin / "
            "contact stresses are not resolved")


def _ground_faces(geo, joint_points) -> tuple[list, str]:
    """Mount of a grounded body: the largest planar face(s), the one farthest from the body's joints."""
    planar = [(f.area, gid, f) for gid, b in geo.items() for f in b.faces if f.surface_type == "plane"]
    if not planar:
        planar = [(f.area, gid, f) for gid, b in geo.items() for f in b.faces]
    amax = max(a for a, _, _ in planar)
    big = [(gid, f) for a, gid, f in planar if a >= amax * (1 - 1e-6)]
    if joint_points:
        score = [min(_face_dist(f, q) for q in joint_points) for _, f in big]
        gid, f = big[int(np.argmax(score))]
        why = "largest planar face farthest from the joints (the grounded body's mount)"
    else:
        gid, f = big[0]
        why = "largest planar face (the grounded body's mount)"
    return [_face_entry(gid, geo[gid], f.index, why)], why


def _contact_faces(geo, motor_geo) -> list:
    """Faces of ``geo`` that touch ``motor_geo`` (coplanar opposite planar faces with overlapping extents)."""
    out = []
    for gid, body in geo.items():
        tol = 1e-5 * max(body.size, 1.0)
        for f in body.faces:
            if f.normal is None:
                continue
            lo, hi = (np.asarray(v, float) for v in f.bbox)
            for mb in motor_geo.values():
                hit = False
                for g in mb.faces:
                    if g.normal is None or np.dot(g.normal, f.normal) > -1 + 1e-6:
                        continue
                    if abs(np.dot(np.asarray(g.centroid) - np.asarray(f.centroid), f.normal)) > tol:
                        continue
                    glo, ghi = (np.asarray(v, float) for v in g.bbox)
                    if np.all(np.minimum(hi, ghi) - np.maximum(lo, glo) >= -tol):
                        hit = True
                        break
                if hit:
                    out.append(_face_entry(gid, body, f.index, "face in contact with the motor"))
                    break
    return out


# ------------------------------------------------------------------------------------------------ kinematics
def _body_states(project, res: MBDResult, snap: dict) -> dict:
    """{body id: dict(R, pos_m, com0_m, omega, alpha, o_m, a_o)} at the snapshot (assembly frame, SI).
    Angular velocity / acceleration and the acceleration of a body point are propagated from the joint rates."""
    asm = project.assembly
    us = get_unit_system(project.unit_system)
    L2M = 1.0 / us.length_from_si
    info = {b["id"]: b for b in res.meta.get("bodies", [])}
    states: dict = {}

    def pose(bid):
        R = quat_to_matrix(snap["body_quat"][bid]) if bid in snap["body_quat"] else np.eye(3)
        pos = _v(snap["body_pos"][bid]) * L2M if bid in snap["body_pos"] else _v(info[bid]["com0"]) * L2M
        return R, pos, _v(info[bid]["com0"]) * L2M

    def acc_at(st, x):
        r = x - st["o_m"]
        return st["a_o"] + np.cross(st["alpha"], r) + np.cross(st["omega"], np.cross(st["omega"], r))

    ground = {"R": np.eye(3), "omega": np.zeros(3), "alpha": np.zeros(3), "o_m": np.zeros(3), "a_o": np.zeros(3)}

    def state(bid):
        if bid in states:
            return states[bid]
        R, pos, com0 = pose(bid)
        rb = asm.body(bid)
        j = _parent_joint(asm, bid)
        if rb.grounded or j is None:
            st = dict(ground)
        else:
            P = ground if j.parent == GROUND else state(j.parent)
            xj = R @ (_v(j.origin) * L2M - com0) + pos  # joint origin as a point of B, now
            z = P["R"] @ j.z_axis()
            qd = float(snap["joint_qd"].get(j.id, 0.0))
            qdd = float(snap["joint_qdd"].get(j.id, 0.0))
            a_j = acc_at(P, xj)
            if j.kind == "revolute":
                om = P["omega"] + qd * z
                al = P["alpha"] + qdd * z + np.cross(P["omega"], qd * z)
                a_o = a_j
            elif j.kind == "prismatic":
                om, al = P["omega"], P["alpha"]
                a_o = a_j + qdd * L2M * z + 2.0 * np.cross(P["omega"], qd * L2M * z)
            else:
                om, al, a_o = P["omega"], P["alpha"], a_j
            st = {"omega": om, "alpha": al, "o_m": xj, "a_o": a_o}
        st = {**st, "R": R, "pos_m": pos, "com0_m": com0}
        st["a_G"] = acc_at(st, pos)
        states[bid] = st
        return st

    for b in asm.bodies:
        state(b.id)
    return states


def _peak_index(asm, res: MBDResult, rb) -> tuple[int, float, str]:
    """Sample of the largest joint reaction force on the body (parent joint; grounded: sum over its joints)."""
    pj = _parent_joint(asm, rb.id)
    if pj is not None and pj.id in res.reaction_force_total_assembly:
        n = np.linalg.norm(res.reaction_force_total_assembly[pj.id], axis=1)
        what = f"|transmitted force| at '{pj.name}'"
    else:
        js = [j for j in asm.joints if j.parent == rb.id and j.id in res.reaction_force_total_assembly]
        if not js:
            return len(res.t) - 1, 0.0, "no joint reaction on this body: last instant"
        n = np.sum([np.linalg.norm(res.reaction_force_total_assembly[j.id], axis=1) for j in js], axis=0)
        what = "sum of |transmitted force| at " + ", ".join(f"'{j.name}'" for j in js)
    i = int(np.argmax(n))
    return i, float(n[i]), what


# ------------------------------------------------------------------------------------------------ load cases
def load_cases(project, mbd_study, result=None, time="peak", components="all", *, bodies=None, data_dir=None,
               include_motor: bool = True, ground_support: Optional[dict] = None) -> list[dict]:
    """One structural load case per rigid body at the chosen instant (see the module docstring).

    ``time``: ``"peak"`` (per body: the sample of the largest joint reaction force on it) or seconds.
    ``components``: ``"all"`` or ids / names of bodies or components. ``bodies``: the session's geometry bodies
    (regenerated when omitted). ``include_motor=False`` leaves out the motor system (its reaction torque and mass;
    the motor's hinge keeps only its bearing reaction) - the comparison case of :func:`motor_impact`.
    ``ground_support``: ``{body id: [face index, ...]}`` mount faces of grounded bodies (default: see the module
    docstring). Bodies that are motor components only are skipped."""
    asm = project.assembly
    if asm.is_empty() or not asm.bodies:
        raise MotionLoadsError("the project has no assembly: define bodies and joints first")
    res = _load_result(mbd_study, result, data_dir)
    geo_all = _bodies(project, bodies, data_dir)
    us = get_unit_system(project.unit_system)
    L2M = 1.0 / us.length_from_si
    settings = get_mbd(mbd_study)
    g = _v(settings.gravity)
    motor_cids = _motor_component_ids(asm)
    motors = motors_of(asm)
    out = []
    for rb in _resolve_bodies(asm, components):
        if rb.id not in res.body_quat and not rb.grounded:
            raise MotionLoadsError(f"body '{rb.name}' is not in the motion result of '{mbd_study.name}'")
        comps = [asm.component(c) for c in rb.component_ids if c not in motor_cids]
        comps = [c for c in comps if c is not None]
        if not comps:
            continue  # a motor body only: its loads are the stator's
        P = comps[0].placement_matrix()
        if any(not np.allclose(c.placement_matrix(), P) for c in comps[1:]):
            raise MotionLoadsError(f"body '{rb.name}': its components have different placements; one structural "
                                   "frame per body is needed")
        geo = {c.body_id: geo_all[c.body_id] for c in comps if c.body_id in geo_all}
        if len(geo) != len(comps):
            raise MotionLoadsError(f"body '{rb.name}': the geometry of a component is missing")

        # ---- instant ----
        if isinstance(time, str) and time.strip().lower() == "peak":
            i, val, what = _peak_index(asm, res, rb)
            t, rule, peak = float(res.t[i]), "peak", {"index": i, "value_N": val, "measure": what}
        else:
            t, rule, peak = float(time), "given", None
        try:
            snap = res.at(t)
        except ValueError as exc:
            raise MotionLoadsError(str(exc)) from exc
        states = _body_states(project, res, snap)
        st = states[rb.id]
        Rp, tp = P[:3, :3], P[:3, 3]
        to_cad = Rp.T @ st["R"].T  # assembly vector (now) -> CAD

        def pcad(x_ref):
            return Rp.T @ (_v(x_ref) - tp)

        def acad(x_now_m):  # a point (assembly frame now, m) -> CAD (project length)
            x_ref = st["R"].T @ (x_now_m - st["pos_m"]) + st["com0_m"]
            return pcad(x_ref / L2M)

        loads, assumptions, warnings, idealisations = [], [], [], []

        def add_load(name, source, point, Fa, Ma, faces, **extra):
            Fc, Mc = to_cad @ _v(Fa), to_cad @ _v(Ma)
            loads.append({"name": name, "source": source, "point": [float(x) for x in point],
                          "force_N": Fc.tolist(), "moment_Nm": Mc.tolist(), "faces": faces, **extra})

        # ---- support ----
        pj = None if rb.grounded else _parent_joint(asm, rb.id)
        child_js = [j for j in asm.joints if j.parent == rb.id]
        motor = None
        for m in motors:
            if mget(m, "stator_body") == rb.id and asm.joint(mget(m, "joint")) is not None:
                motor = m
                break
        motor_joint = asm.joint(mget(motor, "joint")) if motor is not None else None
        if pj is not None:
            o = pcad(pj.origin)
            sup_faces = _joint_faces(geo, o, Rp.T @ pj.z_axis() if pj.kind != "fixed" else None, pj.kind)
            support = {"kind": "joint", "joint": pj.name, "joint_id": pj.id, "point": o.tolist(),
                       "faces": sup_faces,
                       "why": f"the joint toward ground ('{pj.name}', {pj.kind}): fixed on "
                              + ("its coaxial cylindrical faces" if sup_faces and "coaxial" in sup_faces[0]["why"]
                                 else "the faces nearest its origin")
                              + "; carries the full transmitted wrench"}
            if sup_faces and "coaxial" in sup_faces[0]["why"]:
                idealisations.append(f"the support at '{pj.name}' fixes its bore all round (a rigid pin bonded in "
                                     "the bore; a real pin bears on the loaded side only, which raises the local "
                                     "bearing stress)")
            else:
                idealisations.append(f"the support at '{pj.name}' clamps the whole of face "
                                     + ", ".join(str(f["index"] + 1) for f in sup_faces)
                                     + " (no hinge pin or bore in the geometry): stresses next to it are those of a "
                                       "clamped root")
            if motor_joint is not None and motor_joint.id == pj.id:
                Fe = _v(snap["reaction_force_assembly"][pj.id])
                Me = _v(snap["reaction_moment_assembly"][pj.id])
                exp_from = f"motion result: bearing reaction at '{pj.name}' (the motor torque acts on the mount)"
            else:
                Fe = _v(snap["reaction_force_total_assembly"][pj.id])
                Me = _v(snap["reaction_moment_total_assembly"][pj.id])
                exp_from = f"motion result: transmitted wrench at '{pj.name}' (parent on this body)"
        else:
            o_pts = [pcad(j.origin) for j in child_js]
            if ground_support and rb.id in ground_support:
                gid0 = next(iter(geo))
                sup_faces = [_face_entry(gid0, geo[gid0], k, "mount face given") for k in ground_support[rb.id]]
                why = "mount faces given"
            else:
                sup_faces, why = _ground_faces(geo, o_pts)
                assumptions.append(f"support of '{rb.name}' (grounded): fixed on face "
                                   + ", ".join(str(f["index"] + 1) for f in sup_faces) + f" - the {why}")
            o = pcad(np.mean([j.origin for j in child_js], axis=0)) if child_js else \
                np.mean([f["centroid"] for f in sup_faces], axis=0)
            support = {"kind": "ground", "joint": "", "joint_id": "", "point": [float(x) for x in o],
                       "faces": sup_faces, "why": why}
            Fe = Me = None
            exp_from = "grounded body: minus the sum of the loads (no joint toward ground in the motion model)"

        # ---- child joints ----
        for j in child_js:
            jp = pcad(j.origin)
            faces = _joint_faces(geo, jp, Rp.T @ j.z_axis() if j.kind != "fixed" else None, j.kind)
            split = motor_joint is not None and motor_joint.id == j.id
            if split:
                Fa, Ma = -_v(snap["reaction_force_assembly"][j.id]), -_v(snap["reaction_moment_assembly"][j.id])
                name = f"Bearing reaction of '{j.name}'"
            else:
                Fa = -_v(snap["reaction_force_total_assembly"][j.id])
                Ma = -_v(snap["reaction_moment_total_assembly"][j.id])
                name = f"Joint '{j.name}' (from '{asm.body(j.child).name}')"
                if abs(float(snap["joint_effort"].get(j.id, 0.0))) > 0:
                    assumptions.append(f"'{j.name}': the actuator torque is reacted at the joint faces of "
                                       f"'{rb.name}' (no motor assigned to this joint)")
            if any(j.id in (c.leader, c.follower) for c in asm.couplings):
                warnings.append(f"'{j.name}' is coupled: the transmission torque along its axis is carried at "
                                "its joint faces")
            add_load(name, "child joint", jp, Fa, Ma, faces, joint=j.name, joint_id=j.id)
            if faces and "coaxial" in faces[0]["why"]:
                idealisations.append(f"the load of joint '{j.name}' is a uniform traction over its bore(s) plus "
                                     "the moment of the offset (statically exact; pin contact pressure not modelled)")
            else:
                idealisations.append(_spread_note(rb.name, f"the load of joint '{j.name}'", faces))

        # ---- applied loads ----
        for ld in settings.loads:
            if ld.body != rb.id:
                continue
            fac = 1.0 if ld.profile is None else float(ld.profile.value_at(t))
            Fv, Mv = fac * _v(ld.force_N), fac * _v(ld.moment_Nm)
            if ld.frame == "body":  # rotates with the body: reference-orientation axes
                Fv, Mv = st["R"] @ Fv, st["R"] @ Mv
            pp = pcad(ld.point)
            add_load(ld.name or "Applied load", "applied load", pp, Fv, Mv,
                     _nearest_faces(geo, pp), profile_factor=fac, frame_in_mbd=ld.frame)

        # ---- motor ----
        motor_rec = None
        m_motor = 0.0
        if motor is not None:
            j = motor_joint
            eff = float(snap["joint_effort"].get(j.id, 0.0))
            Rpar = np.eye(3) if j.parent == GROUND else states[j.parent]["R"]
            z = Rpar @ j.z_axis()
            tau = (-eff if j.parent == rb.id else eff) * z  # on the stator
            mo = pcad(mget(motor, "origin") or j.origin)
            mgeo = {}
            for cid in (mget(motor, "component_ids") or []):
                c = asm.component(cid)
                if c is not None and c.body_id in geo_all:
                    mgeo[c.body_id] = geo_all[c.body_id]
            mount = _contact_faces(geo, mgeo) if mgeo else []
            if not mount:
                ax = Rp.T @ _unit(mget(motor, "axis") or j.z_axis())
                mount = _coaxial_faces(geo, mo, ax) or _nearest_faces(geo, mo, "face nearest the motor axis origin")
            if include_motor:
                add_load(f"Motor '{mget(motor, 'name', 'motor')}' reaction torque", "motor reaction", mo,
                         np.zeros(3), tau, mount, joint=j.name, joint_id=j.id)
            else:
                warnings.append(f"motor system of '{mget(motor, 'name', 'motor')}' excluded (reaction torque "
                                f"{abs(eff):.4g} N m and its mass): a comparison case, not in equilibrium with the "
                                "motion result")
            motor_rec = {"id": mget(motor, "id"), "name": mget(motor, "name"), "joint": j.name,
                         "effort_Nm": eff, "reaction_torque_Nm": abs(eff), "mount_faces": mount,
                         "mass_kg": 0.0, "com": None, "included": bool(include_motor)}
            if mgeo:
                from opencae.assembly.massprops import compute_massprops
                place = {asm.component(c).body_id: asm.component(c).placement
                         for c in mget(motor, "component_ids") or [] if asm.component(c) is not None}
                mp = compute_massprops(project, list(mgeo), bodies=geo_all, placements=place, study=mbd_study)
                if mp is None:
                    raise MotionLoadsError(f"the motor '{mget(motor, 'name')}' has no density (material) - its "
                                           "mass cannot be computed")
                m_motor = float(mp.mass_kg)
                motor_rec["mass_kg"], motor_rec["com"] = m_motor, pcad(mp.com).tolist()

        # ---- gravity and inertia ----
        info = next((b for b in res.meta.get("bodies", []) if b["id"] == rb.id), {})
        m_body = float(info.get("mass_kg") or 0.0)
        g_eff = g - st["a_G"]  # assembly frame, m/s^2
        mp_eff = rb.effective_mass()
        Ma_in = np.zeros(3)
        if mp_eff is not None and not rb.grounded:
            I = st["R"] @ np.asarray(mp_eff.inertia_kgm2, float) @ st["R"].T
            Ma_in = -(I @ st["alpha"] + np.cross(st["omega"], I @ st["omega"]))
        m_struct = m_body - m_motor
        body_load = {"applied": bool(np.linalg.norm(g_eff) > 1e-12 or np.linalg.norm(Ma_in) > 1e-15),
                     "gravity_m_s2": (to_cad @ g).tolist(), "accel_m_s2": (to_cad @ st["a_G"]).tolist(),
                     "g_eff_m_s2": (to_cad @ g_eff).tolist(), "inertia_moment_Nm": (to_cad @ Ma_in).tolist(),
                     "mass_kg": m_body, "structural_mass_kg": m_struct, "motor_mass_kg": m_motor,
                     "com": acad(st["pos_m"]).tolist(),
                     "omega_rad_s": (to_cad @ st["omega"]).tolist(), "alpha_rad_s2": (to_cad @ st["alpha"]).tolist(),
                     "method": "uniform body acceleration g - a_G (consistent nodal loads, as *DLOAD GRAV) + inertia "
                               "moment -(I alpha + omega x I omega) over the surface"}
        if include_motor and motor_rec is not None and m_motor > 0 and np.linalg.norm(g_eff) > 0:
            add_load(f"Motor '{motor_rec['name']}' weight and inertia", "motor mass", motor_rec["com"],
                     m_motor * g_eff, np.zeros(3), motor_rec["mount_faces"])
        # the body load's resultant (for the balance): m_struct g_eff at G, plus the inertia moment
        body_F = to_cad @ (m_struct * g_eff)
        body_M = to_cad @ Ma_in
        # the uniform field acts at the structural part's own centre of mass (the motor's share is the motor load)
        G_all = acad(st["pos_m"])
        G_cad = G_all if m_motor <= 0 or m_struct <= 0 else \
            (m_body * G_all - m_motor * _v(motor_rec["com"])) / m_struct
        body_load["structural_com"] = G_cad.tolist()

        # ---- equilibrium (motion model) ----
        o = _v(support["point"])

        def wrench_about(point):
            mb = body_M + np.cross((G_cad - point) * L2M, body_F)
            Ft, Mt, Ms_ = body_F.copy(), mb.copy(), float(np.linalg.norm(mb))
            for ld in loads:
                mi = _v(ld["moment_Nm"]) + np.cross((_v(ld["point"]) - point) * L2M, _v(ld["force_N"]))
                Ft += _v(ld["force_N"])
                Mt += mi
                Ms_ += float(np.linalg.norm(mi))
            return Ft, Mt, Ms_

        Fl, Ml, sumM = wrench_about(o)
        if Fe is None:
            Fs, Ms = -Fl, -Ml
        else:
            Fs, Ms = to_cad @ Fe, to_cad @ Me
        rF, rM = Fs + Fl, Ms + Ml
        scaleF = max(float(np.linalg.norm(Fs)), sum(np.linalg.norm(ld["force_N"]) for ld in loads)
                     + float(np.linalg.norm(body_F)), 1e-12)
        scaleM = max(float(np.linalg.norm(Ms)), sumM, 1e-15)  # sum of the loads' moment magnitudes
        balance = {"force_residual_N": rF.tolist(), "moment_residual_Nm": rM.tolist(),
                   "residual_pct": 100.0 * max(np.linalg.norm(rF) / scaleF, np.linalg.norm(rM) / scaleM),
                   "scale_force_N": scaleF, "scale_moment_Nm": scaleM,
                   "definition": "|expected support + loads| / max(|expected support|, sum of the load "
                                 "magnitudes); force and moment about the support point, the larger of the two"}
        if Fe is not None and balance["residual_pct"] > RESIDUAL_LIMIT_PCT:
            warnings.append(f"the loads do not balance the motion result's joint reaction "
                            f"({balance['residual_pct']:.3g} %): check the result's sampling around t = {t:g} s")

        mtag = ("" if motor_rec is None else f", motor '{motor_rec['name']}'") + \
            ("" if include_motor else ", motor system excluded")
        out.append({
            "body": {"id": rb.id, "name": rb.name, "grounded": bool(rb.grounded)},
            "geometry_body_ids": list(geo), "component_ids": [c.id for c in comps],
            "mbd_study": {"id": mbd_study.id, "name": mbd_study.name}, "time_s": t, "time_rule": rule, "peak": peak,
            "label": f"{'peak' if rule == 'peak' else 'at'} t = {t:g} s ({mbd_study.name}{mtag})",
            "frame": (f"CAD frame of '{rb.name}' (geometry in its original placement); motion pose at t = {t:g} s; "
                      "v_cad = Rp^T R(t)^T v_assembly"),
            "units": f"N, {us.length}, {us.stress}; moments N m; accelerations m/s^2",
            "support": support, "loads": loads, "body_load": body_load, "motor": motor_rec,
            "include_motor": bool(include_motor),
            "expected_support": {"force_N": Fs.tolist(), "moment_Nm": Ms.tolist(), "about": o.tolist(),
                                 "from": exp_from},
            "mbd_balance": balance,
            "kinematics": {"max_abs_qd": max([abs(float(snap["joint_qd"].get(j.id, 0.0)))
                                              for j in asm.joints] or [0.0]),
                           "max_abs_qdd": max([abs(float(snap["joint_qdd"].get(j.id, 0.0)))
                                               for j in asm.joints] or [0.0])},
            "assumptions": assumptions, "warnings": warnings, "idealisations": idealisations,
            "note": MOTION_LOADS_NOTE,
        })
    return out


# ------------------------------------------------------------------------------------------------ studies
def _ref(geo_all, face: dict) -> EntityRef:
    from opencae.geometry.references import make_ref
    return make_ref(geo_all[face["body"]], "face", face["index"])


def make_studies(project, session, cases, mesh_divisions: int = 2, replace: bool = True) -> list:
    """Linear static studies for the load cases (appended to ``project.studies``, not activated). Each study's
    ``transfer`` holds the provenance (TransferRecord fields + ``kind: "motion_loads"`` and the whole case).
    ``mesh_divisions``: element edges across the smallest bounding-box dimension (coarse by default).
    ``replace``: a previous study of the same name is removed. Raises :class:`MotionLoadsError` when a component
    has no material (the command layer assigns one through ``ctx.assume`` first)."""
    us = get_unit_system(project.unit_system)
    geo_all = session.bodies
    out = []
    for case in cases:
        mstudy = next((s for s in project.studies if s.id == case["mbd_study"]["id"]), None)
        gids = case["geometry_body_ids"]
        assigns = []
        for gid in gids:
            mat = project.material_for_body(gid, mstudy)
            if mat is None:
                raise MotionLoadsError(f"no material is assigned to '{project.geometry.body_names.get(gid, gid)}' "
                                       f"(component of '{case['body']['name']}')")
            assigns.append(MaterialAssignment(body=gid, material=mat.id))
        sloads = []
        for ld in case["loads"]:
            refs = [_ref(geo_all, f) for f in ld["faces"]]
            Fc, Mc = _v(ld["force_N"]), _v(ld["moment_Nm"])
            if np.linalg.norm(Fc) > 0:
                mag = float(np.linalg.norm(Fc))
                single = len(ld["faces"]) == 1 and np.allclose(ld["faces"][0]["centroid"], ld["point"],
                                                               atol=1e-6 * max(1.0, np.linalg.norm(ld["point"])))
                if single:
                    sloads.append(Load("force", refs, {"magnitude": mag, "direction": (Fc / mag).tolist()},
                                       name=ld["name"]))
                else:
                    sloads.append(Load("remote_force", refs, {"magnitude": mag, "direction": (Fc / mag).tolist(),
                                                              "point": list(ld["point"])}, name=ld["name"]))
            if np.linalg.norm(Mc) > 0:
                mm = float(np.linalg.norm(Mc))
                sloads.append(Load("moment", refs, {"magnitude": mm * us.length_from_si,
                                                    "direction": (Mc / mm).tolist()},
                                   name=ld["name"] + (" (moment)" if np.linalg.norm(Fc) > 0 else "")))
        bl = case["body_load"]
        geff = _v(bl["g_eff_m_s2"])
        if np.linalg.norm(geff) > 1e-12:
            gm = float(np.linalg.norm(geff))
            sloads.append(Load("gravity", [EntityRef("body", gid) for gid in gids],
                               {"magnitude": gm * us.accel_from_si, "direction": (geff / gm).tolist()},
                               name="Weight and inertia (g - a_G)"))
        Min = _v(bl["inertia_moment_Nm"])
        if np.linalg.norm(Min) > 1e-15:
            from opencae.geometry.references import make_ref
            refs = [make_ref(geo_all[gid], "face", f.index) for gid in gids for f in geo_all[gid].faces]
            mm = float(np.linalg.norm(Min))
            sloads.append(Load("moment", refs, {"magnitude": mm * us.length_from_si, "direction": (Min / mm).tolist()},
                               name="Inertia moment -(I alpha + omega x I omega)"))
        if not sloads:
            raise MotionLoadsError(f"'{case['body']['name']}' carries no load at t = {case['time_s']:g} s in "
                                   f"'{case['mbd_study']['name']}' (no joint reaction, applied load, gravity or "
                                   "inertia): nothing to analyse")
        sup = [_ref(geo_all, f) for f in case["support"]["faces"]]
        lo = np.min([geo_all[g].bbox[0] for g in gids], axis=0)
        hi = np.max([geo_all[g].bbox[1] for g in gids], axis=0)
        ms = MeshSettings(body=gids[0], element_order=2)
        ms.size_max = float(np.min(np.asarray(hi) - np.asarray(lo))) / max(int(mesh_divisions), 1)
        name = f"Structural - {case['body']['name']} (motion loads, {case['label']})"
        if replace:
            project.studies = [s for s in project.studies if s.name != name]
        st = Study(name=name, body_ids=list(gids), assignments=assigns, mesh_settings=ms,
                   constraints=[Constraint("fixed", sup, name=f"Support: {case['support']['joint'] or 'mount'}")],
                   loads=sloads,
                   analysis=AnalysisSettings(analysis_type="linear_static", title="Structural (motion loads)",
                                             threads=mstudy.analysis.threads if mstudy else 2))
        F_app = np.sum([_v(ld["force_N"]) for ld in case["loads"]] + [np.zeros(3)], axis=0)
        rec = TransferRecord(
            source_study=dict(case["mbd_study"]), time_s=case["time_s"],
            body={"id": case["body"]["id"], "name": case["body"]["name"], "geometry_body_id": gids[0],
                  "component_id": case["component_ids"][0], "root_joint": case["support"]["joint"]},
            frame=case["frame"], region={"support_faces": case["support"]["faces"],
                                         "application_points": [ld["point"] for ld in case["loads"]]},
            force_N=F_app.tolist(), moment_Nm=[0.0, 0.0, 0.0],
            moment_about={"point": case["support"]["point"], "joint": case["support"]["joint"]},
            units=case["units"], equilibrium_check={"expected_support": case["expected_support"],
                                                    "mbd_balance": case["mbd_balance"]},
            note=MOTION_LOADS_NOTE, acceleration=dict(case["kinematics"]),
            loads=[{k: ld[k] for k in ("name", "source", "point", "force_N", "moment_Nm")} for ld in case["loads"]],
            warnings=list(case["warnings"]))
        st.transfer = {**rec.to_dict(), "kind": "motion_loads", "case": copy.deepcopy(case),
                       "assumptions": list(case["assumptions"])}
        st.notes = case_summary(case)
        project.studies.append(st)
        out.append(st)
    return out


def case_summary(case: dict) -> str:
    """Plain-text description of a load case (study notes)."""
    lines = [f"Motion load case of '{case['body']['name']}' from '{case['mbd_study']['name']}', "
             f"t = {case['time_s']:g} s ({case['time_rule']})",
             f"Frame: {case['frame']}", f"Units: {case['units']}",
             f"Support: {case['support']['why']} (faces "
             + ", ".join(str(f["index"] + 1) for f in case["support"]["faces"]) + ")"]
    for ld in case["loads"]:
        f, m = _v(ld["force_N"]), _v(ld["moment_Nm"])
        lines.append(f"Load '{ld['name']}' ({ld['source']}): |F| = {np.linalg.norm(f):.4g} N, "
                     f"|M| = {np.linalg.norm(m):.4g} N m on face(s) "
                     + ", ".join(str(x["index"] + 1) for x in ld["faces"]))
    bl = case["body_load"]
    if bl["applied"]:
        lines.append(f"Body load: g - a_G = {np.linalg.norm(bl['g_eff_m_s2']):.4g} m/s^2, inertia moment "
                     f"{np.linalg.norm(bl['inertia_moment_Nm']):.4g} N m ({bl['method']})")
    e = case["expected_support"]
    lines.append(f"Expected support reaction ({e['from']}): |F| = {np.linalg.norm(e['force_N']):.4g} N, "
                 f"|M| = {np.linalg.norm(e['moment_Nm']):.4g} N m")
    lines += [f"Assumption: {a}" for a in case["assumptions"]]
    lines += [f"Idealisation: {a}" for a in case.get("idealisations", [])]
    lines += [f"Warning: {w}" for w in case["warnings"]]
    lines.append(case["note"])
    return "\n".join(lines)


# ------------------------------------------------------------------------------------------------ solving
def _fea_equilibrium(session, case) -> dict:
    """FEA support reaction (sum of RF minus the external load lumped at the supported nodes) vs the expected."""
    from opencae.physics import physics_for
    mesh, rs = session.mesh, session.results
    rm = physics_for("linear_static").resolve(session, session.analysis_bodies(), mesh)
    nodes = np.array(sorted(rm.spc), int)
    ext = rm.nodal_forces.copy()
    if rm.pressure_nodal is not None:
        ext += rm.pressure_nodal
    if rs.reaction is None or not len(nodes):
        return {"residual_pct": float("nan"), "why": "the solver wrote no reaction forces"}
    R = rs.reaction[nodes] - ext[nodes]
    us = get_unit_system(session.project.unit_system)
    L2M = 1.0 / us.length_from_si
    o = _v(case["support"]["point"])
    Fs = R.sum(axis=0)
    Ms = np.cross((mesh.nodes[nodes] - o) * L2M, R).sum(axis=0)
    e = case["expected_support"]
    Fe, Me = _v(e["force_N"]), _v(e["moment_Nm"])
    scaleF = max(float(np.linalg.norm(Fe)), case["mbd_balance"]["scale_force_N"], 1e-12)
    scaleM = max(float(np.linalg.norm(Me)), case["mbd_balance"]["scale_moment_Nm"], 1e-15)
    dF, dM = Fs - Fe, Ms - Me
    return {"support_force_N": Fs.tolist(), "support_moment_Nm": Ms.tolist(), "expected_force_N": Fe.tolist(),
            "expected_moment_Nm": Me.tolist(), "about": o.tolist(), "expected_from": e["from"],
            "force_residual_pct": 100.0 * float(np.linalg.norm(dF)) / scaleF,
            "moment_residual_pct": 100.0 * float(np.linalg.norm(dM)) / scaleM,
            "residual_pct": 100.0 * max(float(np.linalg.norm(dF)) / scaleF, float(np.linalg.norm(dM)) / scaleM),
            "definition": "|FEA support reaction - expected| / max(|expected|, sum of load magnitudes), force and "
                          "moment about the support point; the larger of the two"}


def solve_study(session, study, progress: Optional[Callable[[str], None]] = None, lock: bool = True) -> dict:
    """Mesh and solve one motion-load study (CalculiX), then evaluate it: max von Mises, safety factor vs yield,
    max displacement, FEA-vs-motion equilibrium. The evaluation is stored in ``study.transfer["fea"]`` and
    returned. A solver failure is reported (``status`` "failed" + the reason), never hidden.
    ``lock``: take ``solver_lock`` around mesh + solve. Pass False when the caller already holds it (the engine's
    runner holds it for the whole job; the lock is not re-entrant, so taking it twice would wait forever)."""
    case = study.transfer.get("case") or {}
    prev = session.project.active_study
    out = {"study": study.name, "study_id": study.id, "status": "failed", "why": ""}
    try:
        session.set_active_study(study.id)
        ctx_lock = None
        if lock:
            from opencae.drone.runlock import solver_lock
            ctx_lock = solver_lock(f"motion-load study '{study.name}'")
            ctx_lock.__enter__()
        try:
            mesh = session.generate_mesh(progress)
            outcome, issues = session.run_solver(on_line=None)
        finally:
            if ctx_lock is not None:
                ctx_lock.__exit__(None, None, None)
        if outcome is None or not outcome.success:
            errs = [str(i) for i in issues if i.severity == "error"]
            out["why"] = "; ".join(errs) or (getattr(outcome, "message", "") or "the solver failed")
            study.transfer["fea"] = out
            return out
        rs = session.results
        summ = rs.summary()
        vm = float(summ.get("max_von_mises_nodal", float("nan")))
        mat = session.project.material_for_body(study.body_ids[0], study)
        ys = None
        if mat is not None and mat.yield_strength:
            ys = mat.yield_strength * session.units.stress_from_si
        sf = (ys / vm) if (ys and vm > 0) else None
        eq = _fea_equilibrium(session, case) if case else {"residual_pct": float("nan")}
        status = ("not evaluated (no yield strength)" if ys is None else
                  "exceeds yield" if sf < 1.0 else "ok")
        if not (eq.get("residual_pct", float("nan")) < RESIDUAL_LIMIT_PCT):
            status = "check equilibrium" if status in ("ok", "exceeds yield") else status
        out.update({"status": status, "max_von_mises_MPa": vm, "yield_MPa": ys, "safety_factor": sf,
                    "max_displacement_mm": float(summ["max_displacement"]), "n_elements": int(len(mesh.elements)),
                    "material": mat.name if mat else "", "equilibrium": eq, "units": "MPa, mm"})
        if mat is not None and mat.is_example:
            out["material_note"] = f"'{mat.name}' uses example property values"
        study.transfer["fea"] = out
        return out
    except Exception as exc:  # noqa: BLE001 - reported, not hidden
        out["why"] = f"{type(exc).__name__}: {exc}"
        study.transfer["fea"] = out
        return out
    finally:
        try:
            session.set_active_study(prev)
        except KeyError:
            pass


def assembly_report(project, session, studies, solve: bool = True, assumption_ids: Optional[dict] = None,
                    lock: bool = True):
    """Per-component table (``opencae.engine.core.Table``): component, load case, max von Mises (MPa), safety
    factor vs yield, max displacement (mm), equilibrium residual (%), status, assumptions. Unsolved studies are
    solved first (``solve=True``). ``assumption_ids``: {study id: "A1, A3"} from the command layer's ledger."""
    from opencae.engine.core import Table
    rows = []
    for st in studies:
        fea = st.transfer.get("fea")
        if fea is None and solve:
            fea = solve_study(session, st, lock=lock)
        fea = fea or {"status": "not solved"}
        case = st.transfer.get("case", {})
        ass = (assumption_ids or {}).get(st.id) or "; ".join(case.get("assumptions", [])) or "none"
        eq = (fea.get("equilibrium") or {}).get("residual_pct")
        rows.append([case.get("body", {}).get("name", st.name), case.get("label", ""),
                     fea.get("max_von_mises_MPa"), fea.get("safety_factor"), fea.get("max_displacement_mm"), eq,
                     fea.get("status", "") + (f": {fea['why']}" if fea.get("why") else ""), ass])
    return Table(list(REPORT_COLUMNS), rows, title="Structural check of each component under the motion loads")


# ------------------------------------------------------------------------------------------------ motor impact
def motor_impact(project, session, mbd_study, result=None, time="peak", motor=None, *, data_dir=None,
                 lock: bool = True) -> dict:
    """The stator body's load case with and without the motor system (its reaction torque and its mass), both
    solved: delta of max von Mises stress and max displacement on the stator body. Without a motor in the assembly
    nothing is solved and the deltas are 0 (``motor_present`` False)."""
    asm = project.assembly
    ms = motors_of(asm)
    if motor is not None:
        key = str(motor).lower()
        ms = [m for m in ms if mget(m, "id") == motor or str(mget(m, "name", "")).lower() == key]
    if not ms:
        return {"motor_present": False, "delta_max_von_mises_MPa": 0.0, "delta_max_displacement_mm": 0.0,
                "delta_pct": {"von_mises": 0.0, "displacement": 0.0}, "studies": [],
                "note": "no motor is assigned in the assembly: there is no motor system to compare (assign one with "
                        "'assign motor <component>')"}
    m = ms[0]
    stator = mget(m, "stator_body")
    if stator == GROUND or asm.body(stator) is None:
        raise MotionLoadsError(f"the motor '{mget(m, 'name')}' is mounted on the ground: there is no stator "
                               "component to analyse")
    res = _load_result(mbd_study, result, data_dir if data_dir is not None else session.data_dir)
    (w,) = load_cases(project, mbd_study, res, time, [stator], bodies=session.bodies, include_motor=True)
    (wo,) = load_cases(project, mbd_study, res, w["time_s"], [stator], bodies=session.bodies, include_motor=False)
    sw, swo = make_studies(project, session, [w, wo])
    a, b = solve_study(session, sw, lock=lock), solve_study(session, swo, lock=lock)
    for r in (a, b):
        if r["status"] == "failed":
            raise MotionLoadsError(f"the structural solve of '{r['study']}' failed: {r['why']}")
    dv = a["max_von_mises_MPa"] - b["max_von_mises_MPa"]
    du = a["max_displacement_mm"] - b["max_displacement_mm"]
    return {"motor_present": True, "motor": w["motor"], "stator_body": dict(w["body"]), "time_s": w["time_s"],
            "with": a, "without": b, "delta_max_von_mises_MPa": dv, "delta_max_displacement_mm": du,
            "delta_pct": {"von_mises": 100.0 * dv / b["max_von_mises_MPa"] if b["max_von_mises_MPa"] else None,
                          "displacement": 100.0 * du / b["max_displacement_mm"] if b["max_displacement_mm"] else None},
            "studies": [sw.id, swo.id],
            "note": ("with = the stator's load case including the motor's reaction torque on its mount faces and the "
                     "motor's mass; without = the same instant with both removed (the joints' bearing forces stay); "
                     "the case without the motor is not in equilibrium with the motion result - its support takes "
                     "the difference. Delta = with - without.")}
