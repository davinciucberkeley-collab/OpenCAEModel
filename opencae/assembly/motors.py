"""Built-in motors: a CAD component that IS the motor (its housing / can) drives a revolute joint.

* :func:`detect_motor_axis` finds the motor axis from the component's cylindrical faces (OpenCASCADE B-rep of the
  session body): the coaxial set of cylinders with the largest area. Parts with planar faces only give
  confidence 0 and say why (the axis must then be given).
* :func:`assign_motor` merges the motor component into its stator body (the body it is mounted on: the body its
  housing touches), finds or creates the revolute joint stator -> driven body on the motor axis, and stores a
  :class:`~opencae.assembly.model.Motor`. Ratings are never guessed here: missing values stay ``None`` with
  status ``missing``; the command layer asks for them or records a labelled estimate (:func:`estimate_ratings`)
  through the assumption ledger.
* :func:`torque_available` is the DC torque-speed line at the output; :func:`motor_check` compares a motion
  result's joint effort with it.

Model (documented, also written into every motion result that has a motor):

    output stall torque   T_out = T_stall * N * eta
    output no-load speed  w_out = w0 / N                    (w0 = no_load_speed_rpm * 2 pi / 60)
    available torque      T_avail(w) = T_out * max(0, 1 - |w| / w_out)   (same in both directions)
    reflected rotor inertia on the driven joint  J * N^2    (MuJoCo joint armature)

Ratings are at the motor shaft (before the gearbox); a gearmotor whose datasheet gives output values is entered
with gear_ratio = 1. The line is symmetric in speed and torque sign (no separate braking / regeneration limit).
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np

from opencae.assembly.model import GROUND, MOTOR_RATING_FIELDS, Assembly, Joint, Motor  # noqa: F401 (re-export)

TWO_PI_60 = 2 * math.pi / 60
VERIFIED_STATUS = ("datasheet", "measured")
ESTIMATE_SOURCE = "knowledge/motor-estimates.md (scout D1, 2026-11-27; 34 published datasheet points)"


class MotorError(ValueError):
    """The motor cannot be assigned / evaluated; the message says what is missing (plain words)."""


# --------------------------------------------------------------------------------------------- helpers
def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < 1e-15:
        raise MotorError("the axis is the zero vector")
    return v / n


def _canonical_sign(a: np.ndarray) -> np.ndarray:
    """Axis direction with its largest-magnitude component positive (first one on ties): deterministic."""
    k = int(np.argmax(np.abs(np.round(a, 12))))
    return -a if a[k] < 0 else a


def _component(asm: Assembly, cid: str):
    """Assembly component by its id, or by its geometry body id."""
    c = asm.component(cid)
    return c if c is not None else next((c for c in asm.components if c.body_id == cid), None)


def _placed_shape(session, comp):
    body = session.bodies.get(comp.body_id)
    if body is None or body.shape is None:
        return None
    P = comp.placement_matrix()
    if np.allclose(P, np.eye(4)):
        return body.shape
    from opencae.assembly.massprops import _transform_shape
    return _transform_shape(body.shape, P)


def _model_size(session) -> float:
    lo = np.full(3, np.inf)
    hi = -lo
    for b in session.bodies.values():
        lo, hi = np.minimum(lo, b.bbox[0]), np.maximum(hi, b.bbox[1])
    return float(np.linalg.norm(hi - lo)) if np.all(np.isfinite(lo)) else 1.0


def _tol(session) -> float:
    return 1e-6 * max(_model_size(session), 1.0)


def _distance(a, b) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(a, b)
    return float(d.Value()) if d.IsDone() else float("inf")


def _body_name(asm: Assembly, bid: str) -> str:
    if bid == GROUND:
        return "ground"
    b = asm.body(bid)
    return b.name if b else bid


# --------------------------------------------------------------------------------------------- axis detection
def detect_motor_axis(session, component_id) -> dict:
    """Motor axis from the cylindrical faces of a component (assembly component id or geometry body id).

    Returns ``{origin, axis, radius_mm, length_mm, confidence, why, n_faces}``: ``origin`` is the point on the
    axis at the axial centre of the cylinder set, ``axis`` a unit vector with its largest component positive, both
    in the assembly frame (component placement applied) and the project length unit (the ``_mm`` keys carry
    project length units; in mm-N-s projects that is mm). ``confidence`` = (area of the chosen coaxial set /
    area of all curved faces) x min(1, its area / a quarter of the part's surface): 1 for a plain can, 0 when the
    part has no cylindrical face (then ``origin``/``axis`` are None and ``why`` says what to give instead)."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
    from OCP.GProp import GProp_GProps

    from opencae.geometry.occ_kernel import faces_of

    asm = session.project.assembly
    comp = _component(asm, component_id)
    body_id = comp.body_id if comp is not None else component_id
    name = comp.name if comp is not None else session.project.geometry.body_names.get(body_id, body_id)
    body = session.bodies.get(body_id)
    out = dict(origin=None, axis=None, radius_mm=None, length_mm=None, confidence=0.0, n_faces=0, why="")
    if body is None or body.shape is None or body.kind != "solid":
        out["why"] = (f"'{name}' has no exact B-rep solid (an STL or missing body), so no axis can be read from "
                      "its faces; give the axis and a point on it (axis=x|y|z|vector at=x,y,z)")
        return out
    cyls, a_total, a_planar = [], 0.0, 0.0
    for f in faces_of(body.shape):
        p = GProp_GProps()
        BRepGProp.SurfaceProperties_s(f, p)
        area = float(p.Mass())
        a_total += area
        ad = BRepAdaptor_Surface(f)
        st = ad.GetType()
        if st == GeomAbs_Plane:
            a_planar += area
        if st != GeomAbs_Cylinder:
            continue
        cy = ad.Cylinder()
        ax = cy.Axis()
        loc = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
        pts = [ad.Value(u, v) for u in np.linspace(ad.FirstUParameter(), ad.LastUParameter(), 5)
               for v in (ad.FirstVParameter(), ad.LastVParameter())]
        pts = np.array([[q.X(), q.Y(), q.Z()] for q in pts])
        cyls.append(dict(loc=loc, d=d, r=float(cy.Radius()), area=area, pts=pts))
    if not cyls:
        planar_only = abs(a_planar - a_total) <= 1e-9 * max(a_total, 1e-30)
        kind = "all planar" if planar_only else "none of them cylinders"
        out["why"] = (f"'{name}' has no cylindrical face ({len(faces_of(body.shape))} faces, {kind}), so its axis "
                      "cannot be read from the geometry; give it: axis=x|y|z|vector at=x,y,z")
        return out
    tol = 1e-6 * max(body.size, 1.0)
    groups: list[list[dict]] = []
    for c in cyls:
        for g in groups:
            g0 = g[0]
            if abs(abs(float(np.dot(c["d"], g0["d"]))) - 1.0) < 1e-9:
                w = c["loc"] - g0["loc"]
                if np.linalg.norm(w - np.dot(w, g0["d"]) * g0["d"]) <= tol:
                    g.append(c)
                    break
        else:
            groups.append([c])
    best = max(groups, key=lambda g: sum(c["area"] for c in g))
    a_set = sum(c["area"] for c in best)
    d = _unit(best[0]["d"])
    loc = best[0]["loc"]
    ts = np.concatenate([(c["pts"] - loc) @ d for c in best])
    t0, t1 = float(ts.min()), float(ts.max())
    origin = loc + d * 0.5 * (t0 + t1)
    if comp is not None:
        P = comp.placement_matrix()
        origin = P[:3, :3] @ origin + P[:3, 3]
        d = _unit(P[:3, :3] @ d)
    d = _canonical_sign(d)
    a_curved = a_total - a_planar
    conf = (a_set / a_curved if a_curved > 0 else 1.0) * min(1.0, a_set / (0.25 * a_total))
    conf = float(min(1.0, max(0.0, conf)))
    others = len(groups) - 1
    out.update(origin=origin.tolist(), axis=d.tolist(), radius_mm=max(c["r"] for c in best), length_mm=t1 - t0,
               confidence=conf, n_faces=len(best),
               why=(f"axis of the {len(best)} coaxial cylindrical face(s) of '{name}' "
                    f"({100 * a_set / a_total:.0f} % of its surface, radius {max(c['r'] for c in best):.4g}, "
                    f"length {t1 - t0:.4g})"
                    + (f"; {others} other cylinder axis(es) with less area were ignored" if others else "")))
    return out


def _on_line(point, origin, axis, tol) -> bool:
    w = np.asarray(point, float) - np.asarray(origin, float)
    return float(np.linalg.norm(w - np.dot(w, axis) * axis)) <= tol


def coaxial(joint: Joint, origin, axis, tol: float) -> bool:
    a = _unit(axis)
    return abs(abs(float(np.dot(_unit(joint.axis), a))) - 1.0) < 1e-6 and _on_line(joint.origin, origin, a, tol)


def bodies_on_axis(project, session, origin, axis, exclude=()) -> list[str]:
    """Rigid bodies whose geometry meets the (infinite) motor axis line, nearest to ``origin`` first."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCP.gp import gp_Pnt
    asm = project.assembly
    a = _unit(axis)
    o = np.asarray(origin, float)
    big = 10.0 * max(_model_size(session), 1.0)
    p0, p1 = o - big * a, o + big * a
    line = BRepBuilderAPI_MakeEdge(gp_Pnt(*p0), gp_Pnt(*p1)).Edge()
    tol = _tol(session)
    hits = []
    for rb in asm.bodies:
        if rb.id in exclude:
            continue
        for cid in rb.component_ids:
            comp = asm.component(cid)
            shp = _placed_shape(session, comp) if comp else None
            if shp is not None and _distance(line, shp) <= tol:
                c = np.asarray(rb.mass.com if rb.mass else session.bodies[comp.body_id].bbox[0], float)
                hits.append((abs(float(np.dot(c - o, a))), rb.id))
                break
    return [bid for _, bid in sorted(hits)]


def touching_bodies(project, session, component_id, exclude=()) -> list[str]:
    """Rigid bodies (other than ``exclude``) whose geometry touches the component (distance <= tolerance)."""
    asm = project.assembly
    comp = _component(asm, component_id)
    shp = _placed_shape(session, comp) if comp else None
    if shp is None:
        return []
    tol = _tol(session)
    out = []
    for rb in asm.bodies:
        if rb.id in exclude:
            continue
        for cid in rb.component_ids:
            if cid == comp.id:
                continue
            oc = asm.component(cid)
            os_ = _placed_shape(session, oc) if oc else None
            if os_ is not None and _distance(shp, os_) <= tol:
                out.append(rb.id)
                break
    return out


# --------------------------------------------------------------------------------------------- estimates
# Brushed DC can family (a cylindrical can without gearbox is most likely this family: knowledge file section 6).
CAN_TORQUE_PER_GRAM = 3.28e-4          # N m per g, fit over B1-B10, data/fit 0.35 .. 3.58 (10x scatter)
CAN_TORQUE_SCATTER = (0.35, 3.58)
CAN_NO_LOAD_RPM_RANGE = (3100.0, 21900.0)  # B1-B12 published no-load speeds (no size rule exists)
CAN_INERTIA_K = 0.0155                 # J [g cm^2] = k * m [g] * D[cm]^2, B1/B4/B6/B7/B8, data/fit 0.78 .. 1.19
CAN_INERTIA_SCATTER = (0.78, 1.19)


def estimate_ratings(mass_g: Optional[float], diameter_mm: Optional[float]) -> dict:
    """Labelled size-based estimates for a cylindrical can motor (brushed DC family), from the published points
    in ``knowledge/motor-estimates.md``. Returns ``{field: {value, unit, reason, choices}}`` for the fields the
    data can support; a field the data cannot support is absent. Values are deliberately conservative for a
    sufficiency check: the LOW end of the torque scatter and the LOWEST published no-load speed. These are
    estimates, never datasheet values: they go through the assumption ledger."""
    out: dict = {}
    if mass_g is not None and mass_g > 0:
        fit = CAN_TORQUE_PER_GRAM * mass_g
        lo, hi = fit * CAN_TORQUE_SCATTER[0], fit * CAN_TORQUE_SCATTER[1]
        out["stall_torque_Nm"] = dict(
            value=lo, unit="N m",
            reason=(f"estimate from size, brushed DC can family assumed: stall torque = {CAN_TORQUE_PER_GRAM:g} N m/g "
                    f"x {mass_g:.4g} g (CAD mass of the motor component) = {fit:.3g} N m, published data scatter "
                    f"{CAN_TORQUE_SCATTER[0]}x..{CAN_TORQUE_SCATTER[1]}x of that (10x), so the conservative low end "
                    f"{lo:.3g} N m is used; source {ESTIMATE_SOURCE}; give the datasheet value with stall=..."),
            choices=[f"{lo:.3g}", f"{fit:.3g}", f"{hi:.3g}"])
    out["no_load_speed_rpm"] = dict(
        value=CAN_NO_LOAD_RPM_RANGE[0], unit="rpm",
        reason=(f"estimate, brushed DC can family assumed: no size rule exists for the no-load speed; published "
                f"cans run {CAN_NO_LOAD_RPM_RANGE[0]:g}..{CAN_NO_LOAD_RPM_RANGE[1]:g} rpm, the lowest is used "
                f"(conservative: less torque at speed); source {ESTIMATE_SOURCE}; give the datasheet value with "
                "noload=..."),
        choices=[f"{CAN_NO_LOAD_RPM_RANGE[0]:g}", "10000", f"{CAN_NO_LOAD_RPM_RANGE[1]:g}"])
    if mass_g is not None and mass_g > 0 and diameter_mm is not None and diameter_mm > 0:
        j_gcm2 = CAN_INERTIA_K * mass_g * (diameter_mm / 10.0) ** 2
        out["rotor_inertia_kgm2"] = dict(
            value=j_gcm2 * 1e-7, unit="kg m^2",
            reason=(f"estimate from size, brushed DC can family assumed: J = {CAN_INERTIA_K:g} x m x D^2 = "
                    f"{CAN_INERTIA_K:g} x {mass_g:.4g} g x ({diameter_mm / 10:.4g} cm)^2 = {j_gcm2:.3g} g cm^2, "
                    f"published data within {CAN_INERTIA_SCATTER[0]}x..{CAN_INERTIA_SCATTER[1]}x; "
                    f"source {ESTIMATE_SOURCE}; give it with inertia=..."),
            choices=[f"{j_gcm2 * 1e-7:.3g}"])
    return out


# --------------------------------------------------------------------------------------------- assignment
def _merge_into(project, comp_id: str, stator_id: str, notes: list) -> None:
    """Move the motor component into the stator body; a body that held only the motor is removed (its fixed
    joint to the stator too; joints hanging from it are re-parented to the stator)."""
    asm = project.assembly
    own = asm.body_of_component(comp_id)
    stator = asm.body(stator_id)
    if own is not None and own.id == stator_id:
        return
    if own is not None:
        if len(own.component_ids) > 1:
            own.component_ids.remove(comp_id)
            notes.append(f"the motor component was taken out of body '{own.name}'")
        else:
            for j in list(asm.joints):
                if j.child == own.id:
                    if j.kind == "fixed" and j.parent == stator_id:
                        asm.joints.remove(j)
                        notes.append(f"fixed joint '{j.name}' (motor to '{stator.name}') was removed: the motor is now "
                                     f"part of '{stator.name}'")
                    else:
                        raise MotorError(f"the motor body '{own.name}' is attached by {j.kind} joint '{j.name}' to "
                                         f"'{_body_name(asm, j.parent)}'; a motor housing is fixed to its stator: "
                                         "remove that joint first (or give stator=...)")
            for j in asm.joints:
                if j.parent == own.id:
                    j.parent = stator_id
                    notes.append(f"joint '{j.name}' now hangs from '{stator.name}' (was the motor body)")
            if own.grounded and not stator.grounded:
                notes.append(f"the motor body was grounded; '{stator.name}' is not: ground it if it should not move")
            asm.bodies.remove(own)
    stator.component_ids.append(comp_id)
    notes.append(f"the motor component was merged into the stator body '{stator.name}' (its CAD mass and inertia "
                 "now belong to that body)")


def assign_motor(project, session, component_id, driven=None, joint=None, *, stator=None, name=None, axis=None,
                 origin=None, status: Optional[dict] = None, **rating) -> tuple[Motor, list[str]]:
    """Make a CAD component the motor. Returns ``(motor, notes)``; raises :class:`MotorError` with the missing
    input named when something cannot be decided from the geometry (no axis, no stator, ambiguous driven body).

    ``driven``: rigid body id the output drives (else: the child of a coaxial revolute joint on the stator, else
    the one body the motor axis passes through); ``joint``: revolute joint id to drive (else a coaxial joint
    stator <-> driven, else one is created, origin = the driven body's COM projected on the axis); ``stator``:
    body id the housing is fixed to (else the body it touches, grounded first); ``axis``/``origin`` override the
    detection; ``rating``: any of ``MOTOR_RATING_FIELDS``; ``status``: per-field evidence (default ``user``)."""
    from opencae.assembly.massprops import update_body_masses
    asm: Assembly = project.assembly
    comp = _component(asm, component_id)
    if comp is None:
        raise MotorError(f"'{component_id}' is not a component of the assembly")
    if any(comp.id in m.component_ids for m in asm.motors):
        m = next(m for m in asm.motors if comp.id in m.component_ids)
        raise MotorError(f"'{comp.name}' is already the motor '{m.name}' (remove motor {m.name} first)")
    unknown = set(rating) - set(MOTOR_RATING_FIELDS)
    if unknown:
        raise MotorError(f"unknown motor value(s): {', '.join(sorted(unknown))}")
    notes: list[str] = []
    tol = _tol(session)

    # ---- axis
    det = detect_motor_axis(session, comp.id)
    if axis is not None:
        ax = _canonical_sign(_unit(axis))
        if origin is None:
            if det["origin"] is None:
                raise MotorError(f"an axis was given for '{comp.name}' but no point on it: add at=x,y,z")
            o = np.asarray(det["origin"], float)
            o_ax = o  # through the detected centre, along the given direction
        else:
            o_ax = np.asarray(origin, float)
        notes.append("motor axis given by the user")
    elif det["axis"] is None:
        raise MotorError(f"no motor axis: {det['why']}")
    else:
        ax = np.asarray(det["axis"], float)
        o_ax = np.asarray(origin, float) if origin is not None else np.asarray(det["origin"], float)
        notes.append(f"motor axis detected: {det['why']} (confidence {det['confidence']:.2f})")

    own = asm.body_of_component(comp.id)
    own_alone = own is not None and len(own.component_ids) == 1

    # ---- joint given -> driven / stator candidates
    jx = None
    if joint is not None:
        jx = asm.joint(joint)
        if jx is None:
            raise MotorError(f"joint '{joint}' does not exist")
        if jx.kind != "revolute":
            raise MotorError(f"joint '{jx.name}' is {jx.kind}; a motor drives a revolute joint")
        if not coaxial(jx, o_ax, ax, tol):
            notes.append(f"warning: joint '{jx.name}' is not on the motor axis; the motor is taken to drive it "
                         "through a transmission (the gear ratio must account for that)")
        if driven is None:
            driven = jx.child

    # ---- stator
    excl = {own.id} if own_alone else set()
    if driven is not None:
        excl.add(driven)
    if stator is None:
        if own is not None and not own_alone:
            stator = own.id
            notes.append(f"the motor is already part of body '{own.name}': that is the stator")
        else:
            touch = touching_bodies(project, session, comp.id, exclude=excl)
            if not touch:
                raise MotorError(f"'{comp.name}' does not touch any other body, so the body it is mounted on is "
                                 "unknown; give it: stator=<body>")
            grounded = [b for b in touch if asm.body(b).grounded]
            if grounded:
                stator = grounded[0]
            elif len(touch) == 1:
                stator = touch[0]
            else:
                raise MotorError(f"'{comp.name}' touches {len(touch)} bodies "
                                 f"({', '.join(_body_name(asm, b) for b in touch)}); say which one it is mounted on: "
                                 "stator=<body>")
            notes.append(f"stator body: '{_body_name(asm, stator)}' (the motor housing touches it"
                         + (", grounded" if asm.body(stator).grounded else "") + ")")
    elif asm.body(stator) is None:
        raise MotorError(f"stator body '{stator}' does not exist")

    # ---- driven body (before merging, so the motor's own body is not a candidate)
    if driven is None:
        cand = [j for j in asm.joints if j.kind == "revolute" and stator in (j.parent, j.child)
                and coaxial(j, o_ax, ax, tol) and asm.motor_of_joint(j.id) is None]
        if len(cand) == 1:
            jx = cand[0]
            driven = jx.child if jx.parent == stator else jx.parent
            notes.append(f"the motor drives the existing coaxial joint '{jx.name}'")
        else:
            on = bodies_on_axis(project, session, o_ax, ax, exclude={stator, *excl})
            if not on:
                raise MotorError(f"no body lies on the motor axis of '{comp.name}', so the driven body is unknown; "
                                 "give it: drives <body>")
            if len(on) > 1:
                raise MotorError(f"{len(on)} bodies lie on the motor axis ({', '.join(_body_name(asm, b) for b in on)})"
                                 "; say which one it drives: drives <body>")
            driven = on[0]
            notes.append(f"driven body: '{_body_name(asm, driven)}' (the only body on the motor axis)")
    if asm.body(driven) is None:
        raise MotorError(f"driven body '{driven}' does not exist")
    if driven == stator:
        raise MotorError("the motor cannot drive the body it is mounted on")
    if own_alone and driven == own.id:
        raise MotorError("the motor cannot drive its own housing")

    # ---- joint
    if jx is None:
        cand = [j for j in asm.joints if j.kind == "revolute" and {j.parent, j.child} == {stator, driven}
                and coaxial(j, o_ax, ax, tol)]
        if cand:
            jx = cand[0]
            notes.append(f"the motor drives the existing coaxial joint '{jx.name}'")
    if jx is not None and asm.motor_of_joint(jx.id) is not None:
        raise MotorError(f"joint '{jx.name}' is already driven by motor '{asm.motor_of_joint(jx.id).name}'")
    _merge_into(project, comp.id, stator, notes)
    if jx is None:
        clash = next((j for j in asm.joints if j.child == driven), None)
        if clash is not None:
            raise MotorError(f"'{_body_name(asm, driven)}' is already attached by joint '{clash.name}' (not on the "
                             f"motor axis); give the joint to drive: about {clash.name}")
        rb = asm.body(driven)
        if rb.mass is None:
            update_body_masses(project, bodies=session.bodies)
        if rb.mass is not None:
            c = np.asarray(rb.mass.com, float)
        else:
            parts = [session.bodies[asm.component(cid).body_id].bbox for cid in rb.component_ids
                     if asm.component(cid) and asm.component(cid).body_id in session.bodies]
            c = np.mean([(np.asarray(lo) + np.asarray(hi)) / 2 for lo, hi in parts], axis=0) if parts else o_ax
        jo = o_ax + np.dot(c - o_ax, ax) * ax
        jx = Joint(name=f"{name or comp.name} axis", kind="revolute", parent=stator, child=driven,
                   origin=jo.tolist(), axis=ax.tolist())
        asm.joints.append(jx)
        notes.append(f"revolute joint '{jx.name}' created: '{_body_name(asm, stator)}' -> "
                     f"'{_body_name(asm, driven)}' on the motor axis, origin = the driven body's centre of mass "
                     "projected on the axis")
    problems = update_body_masses(project, bodies=session.bodies)
    notes += [f"mass not computed: {p}" for p in problems]

    status = dict(status or {})
    vals = {k: (float(v) if v is not None else None) for k, v in rating.items()}
    vs = {}
    for k in MOTOR_RATING_FIELDS:
        if k in vals and vals[k] is not None:
            vs[k] = status.get(k, "user")
        elif k in ("gear_ratio", "efficiency"):
            vs[k] = status.get(k, "assumed")
            vals[k] = 1.0
            if k == "gear_ratio":
                notes.append("no gear ratio given: direct drive (gear ratio 1) assumed")
            elif vals.get("gear_ratio", 1.0) != 1.0:
                notes.append("no efficiency given: lossless transmission (1.0) assumed; real gearboxes are lower")
        else:
            vs[k] = "missing"
    m = Motor(name=name or comp.name, component_ids=[comp.id], stator_body=stator, rotor_body=driven, joint=jx.id,
              origin=o_ax.tolist(), axis=ax.tolist(), values_status=vs,
              note="; ".join(n for n in notes if n.startswith("motor axis")), **vals)
    asm.motors.append(m)
    missing = [k for k in ("stall_torque_Nm", "no_load_speed_rpm") if getattr(m, k) is None]
    if missing:
        notes.append("missing rating(s): " + ", ".join(missing) + " (needed for a torque-driven run and the motor "
                     "check)")
    return m, notes


def remove_motor(project, motor_id) -> Motor:
    """Remove the motor record only: the component stays part of its stator body and the joint stays."""
    asm = project.assembly
    m = asm.motor(motor_id)
    if m is None:
        raise MotorError(f"motor '{motor_id}' does not exist")
    asm.motors.remove(m)
    return m


# --------------------------------------------------------------------------------------------- torque-speed line
def missing_ratings(motor: Motor) -> list[str]:
    return [k for k in ("stall_torque_Nm", "no_load_speed_rpm") if getattr(motor, k) is None]


def output_stall_torque(motor: Motor) -> float:
    _need(motor)
    return float(motor.stall_torque_Nm) * float(motor.gear_ratio) * float(motor.efficiency)


def output_no_load_speed(motor: Motor) -> float:
    """rad/s at the output."""
    _need(motor)
    return float(motor.no_load_speed_rpm) * TWO_PI_60 / float(motor.gear_ratio)


def reflected_inertia(motor: Motor) -> float:
    """Rotor inertia seen at the driven joint, J N^2 (kg m^2); 0 when not given."""
    return 0.0 if motor.rotor_inertia_kgm2 is None else float(motor.rotor_inertia_kgm2) * float(motor.gear_ratio) ** 2


def _need(motor: Motor) -> None:
    miss = missing_ratings(motor)
    if miss:
        words = {"stall_torque_Nm": "stall torque (stall=...)", "no_load_speed_rpm": "no-load speed (noload=...)"}
        raise MotorError(f"motor '{motor.name}' has no {' and no '.join(words[k] for k in miss)}")


def torque_available(motor: Motor, omega_rad_s: float) -> float:
    """Torque the motor can deliver at the output at output speed ``omega`` (rad/s): the DC line
    T_out (1 - |w| / w_out), 0 at and beyond the no-load speed."""
    t_out, w_out = output_stall_torque(motor), output_no_load_speed(motor)
    return t_out * max(0.0, 1.0 - abs(float(omega_rad_s)) / w_out)


# --------------------------------------------------------------------------------------------- check
def motor_check(motor: Motor, result) -> dict:
    """Compare the joint effort of a motion result with the motor's torque-speed line.

    ``required`` = |joint effort| (prescribed: the inverse-dynamics torque the motion needs; torque-driven: the
    torque applied, already clipped to the line). ``ok``: the requirement is within the line at every output
    sample and the speed never exceeds the no-load speed. ``continuous_ok``: RMS required torque <= rated output
    torque (None without a rated torque). A pass is verified only when stall and no-load values are datasheet or
    measured values."""
    jid = motor.joint
    if jid not in getattr(result, "joint_effort", {}):
        raise MotorError(f"the motion result has no data for the motor joint of '{motor.name}' (run the motion "
                         "study again)")
    t = np.asarray(result.t, float)
    req = np.abs(np.asarray(result.joint_effort[jid], float))
    w = np.asarray(result.joint_qd[jid], float)
    t_out, w_out = output_stall_torque(motor), output_no_load_speed(motor)
    avail = np.array([torque_available(motor, x) for x in w])
    tol = 1e-9 * t_out
    bad = req > avail + tol
    speed_ok = bool(np.max(np.abs(w)) <= w_out * (1 + 1e-9)) if len(w) else True
    ok = bool(not bad.any() and speed_ok)
    mm = next((x for x in (result.meta or {}).get("motors", []) if x.get("joint") == jid), {})
    mode = mm.get("mode", "")
    saturated = bool(mode.startswith("torque-limited") and np.any(req >= avail - tol))
    i = int(np.argmax(req)) if len(req) else 0
    rpm = lambda x: abs(float(x)) / TWO_PI_60  # noqa: E731
    exceeds_at = float(t[np.argmax(bad)]) if bad.any() else None
    margin = (float(avail[i] / req[i] - 1.0) if req[i] > 0 else None) if len(req) else None
    rated_out = (motor.rated_torque_Nm * motor.gear_ratio * motor.efficiency
                 if motor.rated_torque_Nm is not None else None)
    rms = float(np.sqrt(np.trapezoid(req ** 2, t) / (t[-1] - t[0]))) if len(t) > 1 and t[-1] > t[0] else float(req.max())
    continuous_ok = None if rated_out is None else bool(rms <= rated_out * (1 + 1e-9))
    stat = motor.values_status or {}
    unverified = sorted({stat.get(k, "missing") for k in ("stall_torque_Nm", "no_load_speed_rpm")}
                        - set(VERIFIED_STATUS))
    step = max(1, len(t) // 400)
    pts = [(float(t[k]), float(req[k]), float(avail[k])) for k in range(0, len(t), step)]
    if ok:
        verdict = (f"The motor is enough: the largest torque needed is {req[i]:.4g} N m at t = {t[i]:.4g} s "
                   f"({rpm(w[i]):.4g} rpm at the output), where it can give {avail[i]:.4g} N m"
                   + (f" (margin {100 * margin:.0f} %)" if margin is not None else "") + ".")
        if saturated:
            verdict += (" The commanded torque was above what the motor can give for part of the run: the motion "
                        "shown is limited by the motor's torque-speed line.")
        if unverified:
            verdict += (f" This is not a verified pass: the stall / no-load values are {' and '.join(unverified)}, "
                        "not datasheet or measured values.")
    else:
        k = int(np.argmax(bad)) if bad.any() else i
        if bad.any():
            verdict = (f"The motor is not enough: at t = {exceeds_at:.3g} s the motion needs {req[k]:.4g} N m but the "
                       f"motor gives only {avail[k]:.4g} N m at {rpm(w[k]):.4g} rpm (output); peak need "
                       f"{req[i]:.4g} N m at t = {t[i]:.4g} s.")
        else:
            verdict = ""
        if not speed_ok:
            verdict += (f" The motion reaches {rpm(np.max(np.abs(w))):.4g} rpm at the output, above the no-load speed "
                        f"{rpm(w_out):.4g} rpm.")
        verdict = verdict.strip()
        if unverified:
            verdict += f" (Ratings are {' and '.join(unverified)} values.)"
    if continuous_ok is False:
        verdict += (f" Continuous duty: the RMS torque {rms:.4g} N m is above the rated output torque "
                    f"{rated_out:.4g} N m: held this long the motor would overheat.")
    return dict(required_peak_Nm=float(req[i]) if len(req) else 0.0, at_time_s=float(t[i]) if len(t) else 0.0,
                speed_at_peak_rpm=rpm(w[i]) if len(w) else 0.0, available_Nm=float(avail[i]) if len(avail) else 0.0,
                margin=margin, ok=ok, speed_ok=speed_ok, exceeds_at_s=exceeds_at, saturated=saturated,
                rms_Nm=rms, rated_output_Nm=rated_out, continuous_ok=continuous_ok,
                stall_output_Nm=t_out, no_load_output_rpm=rpm(w_out), mode=mode,
                unverified_values=unverified, points=pts, verdict=verdict)
