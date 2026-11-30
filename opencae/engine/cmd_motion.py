"""Motion commands: motors, joints, grounding, couplings, drives, motion settings, motor check (M1).

Every handler is ``handler(ctx, args, opts) -> Reply`` (see ``opencae.engine.core``). Missing information goes
through ``ctx.assume`` (recorded, labelled) or stops with a question; nothing is guessed silently.
Quantities come from ``ctx.quantity(text, dimension, default_unit)`` (value in ``default_unit``; a bare number is
taken in it) and are converted to SI here (rad, rad/s, N m, N, s); bare angles are degrees, bare speeds rpm.
Rotor inertia is a plain number in kg m^2. Points (``at=x,y,z``) are in the project length unit.
"""
from __future__ import annotations

import difflib
import math
from pathlib import Path

import numpy as np

from opencae.assembly.model import (GROUND, Component, Coupling, Driver, Joint, Profile, RigidBody, get_mbd,
                                    set_mbd)
from opencae.engine.core import CommandError, Reply, Table, command

GRAVITY = 9.80665
RATING_OPTS = {"stall": "stall_torque_Nm", "noload": "no_load_speed_rpm", "rated": "rated_torque_Nm",
               "gear": "gear_ratio", "eff": "efficiency", "inertia": "rotor_inertia_kgm2"}
AXES = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1], "+x": [1, 0, 0], "+y": [0, 1, 0], "+z": [0, 0, 1],
        "-x": [-1, 0, 0], "-y": [0, -1, 0], "-z": [0, 0, -1]}


# ============================================================================================== helpers
def _asm(ctx):
    return ctx.project.assembly


TO_SI = {"deg": math.pi / 180, "rad": 1.0, "rpm": 2 * math.pi / 60, "rad/s": 1.0, "Nm": 1.0, "N": 1.0, "s": 1.0}


def _q(ctx, text, dimension: str, default_unit: str) -> float:
    """SI value of a quantity (``dimension``: angle | speed | torque | force | time)."""
    try:
        return float(ctx.quantity(str(text), dimension, default_unit)) * TO_SI[default_unit]
    except CommandError:
        raise
    except Exception as exc:  # noqa: BLE001
        raise CommandError(f"'{text}' is not a {dimension.replace('_', ' ')} (example: 1.5{default_unit})") from exc


def _vec(text: str, what: str) -> list:
    t = str(text).strip().lower()
    if t in AXES:
        return [float(v) for v in AXES[t]]
    parts = [p for p in t.replace("(", "").replace(")", "").replace("mm", "").replace(";", ",").split(",") if p]
    try:
        v = [float(p) for p in parts]
    except ValueError as exc:
        raise CommandError(f"{what} must be x|y|z|-x.. or three numbers 'a,b,c', not '{text}'") from exc
    if len(v) != 3:
        raise CommandError(f"{what} needs three numbers 'a,b,c', not '{text}'")
    return v


def _find(items, text: str, what: str, name=lambda x: x.name):
    """One item by id or name (case-insensitive, unique prefix, then close names as suggestions)."""
    key = text.strip().strip('"').lower()
    for it in items:
        if getattr(it, "id", None) == text.strip():
            return it
    exact = [it for it in items if name(it).lower() == key]
    if len(exact) == 1:
        return exact[0]
    pre = [it for it in items if name(it).lower().startswith(key) or key in name(it).lower()]
    if len(pre) == 1:
        return pre[0]
    names = [name(it) for it in items]
    close = difflib.get_close_matches(text, names, n=4, cutoff=0.5) if not pre else [name(it) for it in pre]
    if len(close) == 1 and not pre:
        return next(it for it in items if name(it) == close[0])
    if not items:
        raise CommandError(f"there is no {what} yet")
    raise CommandError(f"{'which' if pre else 'no'} {what} '{text}'"
                       + (f"; did you mean: {', '.join(close)}?" if close else f"; {what}s: {', '.join(names)}"),
                       chips=close)


def _ensure_assembly(ctx) -> list:
    """Every solid part of the model gets an assembly component and (if it has none) its own rigid body; masses
    are computed from CAD. Returns notes."""
    from opencae.assembly.massprops import update_body_masses
    s, asm = ctx.session, _asm(ctx)
    have = {c.body_id for c in asm.components}
    new = []
    for bid, b in s.bodies.items():
        if b.kind != "solid" or bid in have:
            continue
        nm = ctx.project.geometry.body_names.get(bid, b.name)
        comp = Component(name=nm, body_id=bid, source="part")
        asm.components.append(comp)
        asm.bodies.append(RigidBody(name=nm, component_ids=[comp.id]))
        new.append(nm)
    notes = []
    if new:
        ctx.assume("rigid bodies", "assembly", "one rigid body per part", "",
                   f"the parts {', '.join(new)} had no rigid body; each part was made its own rigid body (weld "
                   "parts together with 'add joint fixed between A and B')")
        notes.append(f"made {len(new)} part(s) into rigid bodies: {', '.join(new)}")
    if new or any(rb.mass is None for rb in asm.bodies):
        problems = update_body_masses(ctx.project, bodies=s.bodies)
        notes += [f"no mass for {p} (assign a material)" for p in problems]
    return notes


def _comp_body_id(ctx, text: str) -> str:
    """Geometry body id of a named component/part."""
    asm = _asm(ctx)
    try:
        targets = ctx.resolve(text, kinds=("component",))
    except CommandError:
        hit = None
        for coll in (asm.components, asm.bodies):
            try:
                hit = _find(coll, text, "component")
                break
            except CommandError:
                continue
        if hit is None:
            raise
        if isinstance(hit, RigidBody):
            return asm.component(hit.component_ids[0]).body_id
        return hit.body_id
    targets = [t for t in targets if getattr(t, "kind", "component") == "component"] or targets
    if len(targets) != 1:
        raise CommandError(f"'{text}' names {len(targets)} parts; name one",
                           chips=[t.name for t in targets][:6])
    tid = targets[0].id
    c = asm.component(tid)
    return c.body_id if c is not None else tid


def _component(ctx, text: str):
    bid = _comp_body_id(ctx, text)
    comp = next((c for c in _asm(ctx).components if c.body_id == bid), None)
    if comp is None:
        raise CommandError(f"'{text}' is not part of the assembly")
    return comp


def _rbody(ctx, text: str) -> RigidBody:
    asm = _asm(ctx)
    if text.strip().lower() == "ground":
        raise CommandError("ground is not a body here; use 'ground <component>' to fix a body to the world")
    try:
        return _find(asm.bodies, text, "body")
    except CommandError:
        comp = _component(ctx, text)
        return asm.body_of_component(comp.id)


def _joint(ctx, text: str) -> Joint:
    asm = _asm(ctx)
    try:
        return _find(asm.joints, text, "joint")
    except CommandError as exc:
        m = next((m for m in asm.motors if m.name.lower() == text.strip().lower()), None)
        if m is not None:
            return asm.joint(m.joint)
        raise exc


def _motor(ctx, text: str):
    return _find(_asm(ctx).motors, text, "motor")


def _bname(asm, bid) -> str:
    return "ground" if bid == GROUND else (asm.body(bid).name if asm.body(bid) else bid)


def _fmt_v(v, nd=4) -> str:
    return "(" + ", ".join(f"{float(x):.{nd}g}" for x in v) + ")"


def _num(v) -> str:
    return "not given" if v is None else f"{float(v):.4g}"


def _status(m, k) -> str:
    return (m.values_status or {}).get(k, "missing")


def _motion_study(ctx, opts, create: bool = True):
    s, proj = ctx.session, ctx.project
    mbd = [st for st in proj.studies if st.analysis.analysis_type == "mbd"]
    if opts.get("study"):
        return _find(mbd, opts["study"], "motion study")
    if s.study.analysis.analysis_type == "mbd":
        return s.study
    if mbd:
        return mbd[0]
    if not create:
        raise CommandError("there is no motion study yet; drive a joint first (drive <motor> angle 0 to 30deg in 1s)")
    bodies = [b for b, x in s.bodies.items() if x.kind == "solid"]
    st = s.new_study("Motion", "mbd", body_ids=bodies, activate=True)
    st.notes = "Motion study created by a 'drive' command."
    return st


def _save(ctx, label: str) -> None:
    sp = getattr(ctx, "save_point", None)
    if callable(sp):
        sp(label)


# ============================================================================================== motors
@command("assign motor", "assign motor {component} [drives {driven}] [about {joint}]",
         "Make a part the built-in motor: finds its axis, mounts it on the body it touches and drives a joint",
         ["assign motor Motor", "assign motor Motor drives left finger stall=0.01Nm noload=6000rpm gear=200 eff=0.7",
          "assign motor can about Left hinge inertia=1e-7"], "Motion",
         options={"stall": "stall torque at the motor shaft (N m)", "noload": "no-load speed at the shaft (rpm)",
                  "rated": "rated (continuous) torque at the shaft (N m)", "gear": "gear ratio N (motor turns per "
                  "output turn)", "eff": "gearbox efficiency 0..1", "inertia": "rotor inertia (kg m^2)",
                  "status": "evidence of the given values: datasheet | measured | user", "stator": "body the "
                  "housing is fixed to", "axis": "x|y|z|a,b,c (when the part has no cylinder)", "at": "point on the "
                  "axis x,y,z", "name": "motor name"},
         slots={"component": "component", "driven": "body", "joint": "joint"})
def _assign_motor(ctx, args, opts):
    from opencae.assembly.massprops import compute_massprops
    from opencae.assembly.motors import MotorError, assign_motor, detect_motor_axis, estimate_ratings
    notes = _ensure_assembly(ctx)
    asm, s = _asm(ctx), ctx.session
    comp = _component(ctx, args["component"])
    for m in asm.motors:
        if comp.id in m.component_ids:
            raise CommandError(f"'{comp.name}' is already the motor '{m.name}'", chips=[f"motor info {m.name}",
                                                                                      f"remove motor {m.name}"])
    driven = _rbody(ctx, args["driven"]).id if args.get("driven") else None
    joint = _joint(ctx, args["joint"]).id if args.get("joint") else None
    stator = _rbody(ctx, opts["stator"]).id if opts.get("stator") else None
    axis = _vec(opts["axis"], "axis") if opts.get("axis") and opts["axis"].lower() != "auto" else None
    origin = _vec(opts["at"], "at") if opts.get("at") else None
    name = opts.get("name") or comp.name
    given_status = opts.get("status", "user").lower()
    if given_status not in ("datasheet", "measured", "user"):
        raise CommandError("status must be datasheet, measured or user")
    units = {"stall": ("torque", "Nm"), "noload": ("speed", "rpm"), "rated": ("torque", "Nm")}
    rating, status = {}, {}
    for o, k in RATING_OPTS.items():
        if o in opts:
            if o in ("gear", "eff", "inertia"):
                try:
                    rating[k] = float(opts[o])
                except ValueError as exc:
                    raise CommandError(f"{o} must be a plain number"
                                       + (" in kg m^2" if o == "inertia" else "")) from exc
            else:
                v = _q(ctx, opts[o], *units[o])
                rating[k] = v / (2 * math.pi / 60) if o == "noload" else v  # stored in rpm
            status[k] = given_status
    # labelled estimates for what is missing (before anything changes, so a question leaves the model untouched)
    det = detect_motor_axis(s, comp.id)
    mp = compute_massprops(ctx.project, [comp.body_id], bodies=s.bodies)
    mass_g = mp.mass_kg * 1e3 if mp is not None else None
    dia = 2 * det["radius_mm"] / (1.0 if ctx.project.unit_system.startswith("mm") else 1e-3) \
        if det["radius_mm"] else None
    est = estimate_ratings(mass_g, dia)
    topics = {"stall_torque_Nm": "motor stall torque", "no_load_speed_rpm": "motor no-load speed",
              "rotor_inertia_kgm2": "motor rotor inertia"}
    for k, topic in topics.items():
        if k in rating:
            continue
        if k not in est:
            if k == "stall_torque_Nm":
                raise CommandError(f"'{comp.name}' has no material, so its mass (needed for a size estimate of the "
                                   "stall torque) is unknown; give the stall torque: stall=<N m>, or assign a "
                                   "material first", chips=[f"assign motor {args['component']} stall=0.01Nm"])
            continue
        e = est[k]
        rating[k] = float(ctx.assume(topic, name, e["value"], e["unit"], e["reason"], e.get("choices")))
        status[k] = "assumed"
    if "gear_ratio" not in rating:
        rating["gear_ratio"] = float(ctx.assume("motor gear ratio", name, 1.0, "",
                                                "no gear ratio given: direct drive (no gearbox) assumed; give gear=N"))
        status["gear_ratio"] = "assumed"
    if "efficiency" not in rating:
        reason = ("no gearbox efficiency given: lossless (1.0) assumed, which is optimistic; give eff=..."
                  if rating["gear_ratio"] != 1.0 else "direct drive: no gearbox loss (1.0)")
        rating["efficiency"] = float(ctx.assume("motor gearbox efficiency", name, 1.0, "", reason))
        status["efficiency"] = "assumed"
    _save(ctx, f"assign motor {comp.name}")
    try:
        m, more = assign_motor(ctx.project, s, comp.id, driven=driven, joint=joint, stator=stator, name=name,
                               axis=axis, origin=origin, status=status, **rating)
    except MotorError as exc:
        raise CommandError(str(exc)) from exc
    from opencae.assembly.motors import output_no_load_speed, output_stall_torque, reflected_inertia
    j = asm.joint(m.joint)
    est_used = [topics[k] for k in topics if status.get(k) == "assumed"]
    text = (f"Motor '{m.name}' assigned: mounted on {_bname(asm, m.stator_body)}, drives {_bname(asm, m.rotor_body)} "
            f"about joint '{j.name}' (axis {_fmt_v(j.z_axis())} through {_fmt_v(j.origin)}). At the output: stall "
            f"{output_stall_torque(m):.4g} N m, no-load {output_no_load_speed(m) * 60 / (2 * math.pi):.4g} rpm, "
            f"reflected rotor inertia {reflected_inertia(m):.4g} kg m^2.")
    if est_used:
        text += (" Estimated from the motor's size (not a datasheet): " + ", ".join(est_used)
                 + "; replace them with datasheet values (assign motor ... stall=.. noload=..) before trusting a "
                 "motor check.")
    text += "\n" + "\n".join(f"- {n}" for n in notes + more)
    return Reply(text, kind="ok", chips=[f"motor info {m.name}", f"drive {m.name} angle 0 to 30deg in 1s",
                                         f"drive {m.name} torque 0.5Nm", "joints"],
                 data={"motor": m.to_dict(), "joint": j.to_dict(), "notes": notes + more})


@command("motors", "motors", "List the motors with their ratings and where each value came from", ["motors"],
         "Motion")
def _motors(ctx, args, opts):
    from opencae.assembly.motors import output_no_load_speed, output_stall_torque
    asm = _asm(ctx)
    if not asm.motors:
        return Reply("No motors. Make a part the motor with: assign motor <part>", kind="info",
                     chips=["assign motor "])
    rows = []
    for m in asm.motors:
        try:
            out = f"{output_stall_torque(m):.4g} N m / {output_no_load_speed(m) * 60 / (2 * math.pi):.4g} rpm"
        except ValueError:
            out = "not evaluated (ratings missing)"
        ev = sorted({_status(m, k) for k in ("stall_torque_Nm", "no_load_speed_rpm")})
        rows.append([m.name, ", ".join(asm.component(c).name for c in m.component_ids if asm.component(c)),
                     _bname(asm, m.stator_body), _bname(asm, m.rotor_body),
                     asm.joint(m.joint).name if asm.joint(m.joint) else m.joint, m.stall_torque_Nm,
                     m.no_load_speed_rpm, m.gear_ratio, m.efficiency, m.rotor_inertia_kgm2, out, "/".join(ev)])
    t = Table(["Motor", "Part", "Mounted on", "Drives", "Joint", "Stall (N m)", "No-load (rpm)", "Gear", "Eff",
               "Rotor J (kg m^2)", "Output stall / no-load", "Evidence"], rows, "Motors (ratings at the motor shaft)")
    return Reply(f"{len(rows)} motor(s).", kind="ok", table=t, chips=[f"motor info {asm.motors[0].name}"],
                 data={"motors": [m.to_dict() for m in asm.motors]})


@command("motor info", "motor info {motor}", "Everything about one motor: ratings, evidence, output values, axis",
         ["motor info Motor"], "Motion", slots={"motor": "motor"})
def _motor_info(ctx, args, opts):
    from opencae.assembly.motors import output_no_load_speed, output_stall_torque, reflected_inertia
    asm = _asm(ctx)
    m = _motor(ctx, args["motor"])
    j = asm.joint(m.joint)
    rows = [["stall torque (shaft)", m.stall_torque_Nm, "N m", _status(m, "stall_torque_Nm")],
            ["no-load speed (shaft)", m.no_load_speed_rpm, "rpm", _status(m, "no_load_speed_rpm")],
            ["rated torque (shaft)", m.rated_torque_Nm, "N m", _status(m, "rated_torque_Nm")],
            ["gear ratio", m.gear_ratio, "", _status(m, "gear_ratio")],
            ["efficiency", m.efficiency, "", _status(m, "efficiency")],
            ["rotor inertia", m.rotor_inertia_kgm2, "kg m^2", _status(m, "rotor_inertia_kgm2")]]
    try:
        rows += [["stall torque (output)", output_stall_torque(m), "N m", "computed: T N eta"],
                 ["no-load speed (output)", output_no_load_speed(m) * 60 / (2 * math.pi), "rpm", "computed: w0 / N"]]
    except ValueError as exc:
        rows.append(["output values", None, "", f"not evaluated: {exc}"])
    rows.append(["reflected rotor inertia", reflected_inertia(m), "kg m^2", "computed: J N^2 (joint armature)"])
    text = (f"Motor '{m.name}': part {', '.join(asm.component(c).name for c in m.component_ids if asm.component(c))}"
            f", mounted on {_bname(asm, m.stator_body)}, drives {_bname(asm, m.rotor_body)} about joint "
            f"'{j.name if j else m.joint}'; axis {_fmt_v(m.axis)} through {_fmt_v(m.origin)} "
            f"({ctx.project.unit_system.split('-')[0]}). Stall torque {_num(m.stall_torque_Nm)} N m "
            f"({_status(m, 'stall_torque_Nm')}), no-load speed {_num(m.no_load_speed_rpm)} rpm "
            f"({_status(m, 'no_load_speed_rpm')}). Torque-speed line: T(w) = T_stall N eta (1 - |w| N / w0)."
            + (f"\nNote: {m.note}" if m.note else ""))
    return Reply(text, kind="ok", table=Table(["Value", "Number", "Unit", "Source"], rows, m.name),
                 chips=[f"check motor {m.name}", f"drive {m.name} torque 0.5Nm"], data={"motor": m.to_dict()})


@command("remove motor", "remove motor {motor}",
         "Remove a motor record (the part stays part of its mounting body; the joint stays)",
         ["remove motor Motor"], "Motion", slots={"motor": "motor"})
def _remove_motor(ctx, args, opts):
    from opencae.assembly.motors import remove_motor
    asm = _asm(ctx)
    m = _motor(ctx, args["motor"])
    _save(ctx, f"remove motor {m.name}")
    remove_motor(ctx.project, m.id)
    return Reply(f"Motor '{m.name}' removed. Its part stays fixed to {_bname(asm, m.stator_body)} (with its mass) and "
                 f"joint '{asm.joint(m.joint).name if asm.joint(m.joint) else m.joint}' stays; drives on that joint "
                 "are no longer limited by a motor.", kind="ok", chips=["motors", "joints"])


# ============================================================================================== joints
def _contact_patch_centre(sa, sb, tol):
    """Area-weighted centre of the face patches two shapes share (None when they only touch at an edge/point)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    from opencae.geometry.occ_kernel import faces_of
    acc, area = np.zeros(3), 0.0
    for fa in faces_of(sa):
        for fb in faces_of(sb):
            d = BRepExtrema_DistShapeShape(fa, fb)
            if not d.IsDone() or d.Value() > tol:
                continue
            try:
                com = BRepAlgoAPI_Common(fa, fb)
                if not com.IsDone():
                    continue
                g = GProp_GProps()
                BRepGProp.SurfaceProperties_s(com.Shape(), g)
            except Exception:  # noqa: BLE001
                continue
            if g.Mass() > 0:
                c = g.CentreOfMass()
                acc += g.Mass() * np.array([c.X(), c.Y(), c.Z()])
                area += g.Mass()
    return acc / area if area > 0 else None


def _contact_point(ctx, a: RigidBody, b: RigidBody):
    """Centre of the contact patch between two bodies' parts (project units) and their distance; without a
    shared patch, the midpoint of the closest points."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    from opencae.assembly.motors import _placed_shape, _tol
    asm, s = _asm(ctx), ctx.session
    for ca in a.component_ids:
        for cb in b.component_ids:
            sa, sb = _placed_shape(s, asm.component(ca)), _placed_shape(s, asm.component(cb))
            if sa is not None and sb is not None:
                c = _contact_patch_centre(sa, sb, _tol(s))
                if c is not None:
                    return c, 0.0, "the centre of the patch where the two parts touch"
    best = None
    for ca in a.component_ids:
        for cb in b.component_ids:
            sa, sb = _placed_shape(s, asm.component(ca)), _placed_shape(s, asm.component(cb))
            if sa is None or sb is None:
                continue
            d = BRepExtrema_DistShapeShape(sa, sb)
            if d.IsDone() and (best is None or d.Value() < best[1]):
                p1, p2 = d.PointOnShape1(1), d.PointOnShape2(1)
                best = (0.5 * (np.array([p1.X(), p1.Y(), p1.Z()]) + np.array([p2.X(), p2.Y(), p2.Z()])),
                        float(d.Value()))
    if best is None:
        return None
    return best[0], best[1], (f"midway between the closest points of the two parts ({best[1]:.4g} apart)"
                              if best[1] > _tol(s) else "the point where the two parts touch (edge or corner)")


@command("add joint", "add joint {kind} between {a} and {b}",
         "Connect two parts: revolute (hinge), prismatic (slide) or fixed (weld); the first is the parent",
         ["add joint revolute between palm and left finger axis=z at=-30,0,0",
          "add joint fixed between frame and bracket", "add joint prismatic between base and slider axis=x"],
         "Motion", options={"axis": "x|y|z|-x..|a,b,c|auto (default: from cylindrical faces)",
                            "at": "point on the axis x,y,z (project units)", "name": "joint name",
                            "limits": "lo,hi (deg for revolute, project length for prismatic)"},
         slots={"kind": "joint kind", "a": "component", "b": "component"})
def _add_joint(ctx, args, opts):
    from opencae.assembly.motors import detect_motor_axis
    kind = args["kind"].strip().lower()
    if kind not in ("revolute", "prismatic", "fixed"):
        raise CommandError(f"joint kind must be revolute, prismatic or fixed, not '{args['kind']}'",
                           chips=["revolute", "prismatic", "fixed"])
    notes = _ensure_assembly(ctx)
    asm = _asm(ctx)
    pa, ch = _rbody(ctx, args["a"]), _rbody(ctx, args["b"])
    if pa.id == ch.id:
        raise CommandError(f"'{args['a']}' and '{args['b']}' are the same rigid body")
    if ch.grounded:
        raise CommandError(f"{ch.name} is grounded and cannot be the child of a joint; put it first",
                           chips=[f"add joint {kind} between {args['b']} and {args['a']}"])
    clash = next((j for j in asm.joints if j.child == ch.id), None)
    if clash is not None:
        raise CommandError(f"{ch.name} is already attached by joint '{clash.name}' to {_bname(asm, clash.parent)}; "
                           "a body has one parent joint (closed loops are not supported)")
    name = opts.get("name") or f"{pa.name} - {ch.name}"
    jn = name
    axis = None
    origin = _vec(opts["at"], "at") if opts.get("at") else None
    det = None
    if kind != "fixed":
        ax_opt = (opts.get("axis") or "auto").strip().lower()
        if ax_opt != "auto":
            axis = _vec(ax_opt, "axis")
        else:
            from opencae.assembly.motors import bodies_on_axis
            # the child's own cylinders first; a parent's cylinder only if the child lies on that axis
            dets = [d for d in (detect_motor_axis(ctx.session, cid) for cid in ch.component_ids)
                    if d["confidence"] > 0]
            if not dets:
                dets = [d for d in (detect_motor_axis(ctx.session, cid) for cid in pa.component_ids)
                        if d["confidence"] > 0 and ch.id in bodies_on_axis(ctx.project, ctx.session, d["origin"],
                                                                           d["axis"])]
            if dets:
                det = max(dets, key=lambda d: d["confidence"])
                axis = det["axis"]
                notes.append(f"axis from the geometry: {det['why']}")
            else:
                axis = ctx.assume("joint axis", jn, [0.0, 0.0, 1.0], "",
                                  "no axis given and neither part has a cylindrical face: the project z axis "
                                  "(give axis=x|y|z|a,b,c)")
        if np.linalg.norm(axis) < 1e-12:
            raise CommandError("the axis is the zero vector")
    if origin is None:
        com = np.asarray(ch.mass.com, float) if ch.mass else None
        if det is not None and com is not None:
            a = np.asarray(axis, float) / np.linalg.norm(axis)
            o = np.asarray(det["origin"], float)
            origin = (o + np.dot(com - o, a) * a).tolist()
            notes.append("origin: the child's centre of mass projected on that axis")
        else:
            cp = _contact_point(ctx, pa, ch)
            if cp is None:
                raise CommandError("cannot place the joint (no exact geometry): give at=x,y,z")
            why = cp[2]
            origin = list(ctx.assume("joint origin", jn, [round(float(v), 9) + 0.0 for v in cp[0]],
                                     ctx.project.unit_system.split("-")[0],
                                     f"no point given (at=x,y,z): {why}"))
    limits = None
    if opts.get("limits"):
        lo_hi = [float(x) for x in opts["limits"].replace("deg", "").split(",")]
        if len(lo_hi) != 2:
            raise CommandError("limits=lo,hi")
        limits = [math.radians(v) for v in lo_hi] if kind == "revolute" else lo_hi
    _save(ctx, f"add joint {name}")
    j = Joint(name=name, kind=kind, parent=pa.id, child=ch.id, origin=[float(v) for v in origin],
              axis=[float(v) for v in (axis or [0.0, 0.0, 1.0])], limits=limits)
    asm.joints.append(j)
    probs = [p for p in asm.validate() if j.name in p]
    text = (f"Joint '{j.name}' added: {kind}, {pa.name} -> {ch.name}, origin {_fmt_v(j.origin)}"
            + (f", axis {_fmt_v(j.z_axis())}" if kind != "fixed" else "") + ".")
    if notes:
        text += "\n" + "\n".join(f"- {n}" for n in notes)
    if probs:
        text += "\nProblems: " + "; ".join(probs)
    return Reply(text, kind="warn" if probs else "ok", chips=["joints", f"drive {j.name} angle 0 to 30deg in 1s"],
                 data={"joint": j.to_dict()})


@command("joints", "joints", "List the joints (kind, parent -> child, axis, limits, motor, drive)", ["joints"],
         "Motion")
def _joints(ctx, args, opts):
    asm = _asm(ctx)
    if not asm.joints:
        return Reply("No joints. Connect parts with: add joint revolute between <a> and <b>", kind="info")
    st = None
    try:
        st = _motion_study(ctx, opts, create=False)
    except CommandError:
        pass
    drv = {d.joint: d for d in get_mbd(st).drivers} if st is not None else {}
    cpl = {c.follower: c for c in asm.couplings}
    rows = []
    for j in asm.joints:
        m = asm.motor_of_joint(j.id)
        d = drv.get(j.id)
        lim = (None if j.limits is None else
               f"{math.degrees(j.limits[0]):.4g}..{math.degrees(j.limits[1]):.4g} deg" if j.kind == "revolute"
               else f"{j.limits[0]:.4g}..{j.limits[1]:.4g}")
        drive = (f"{d.mode} ({d.name})" if d else
                 f"follows {asm.joint(cpl[j.id].leader).name} x {cpl[j.id].ratio:g}" if j.id in cpl else "")
        rows.append([j.name, j.kind, f"{_bname(asm, j.parent)} -> {_bname(asm, j.child)}", _fmt_v(j.origin),
                     _fmt_v(j.z_axis()) if j.kind != "fixed" else "", lim, m.name if m else "", drive])
    return Reply(f"{len(rows)} joint(s)" + (f"; drives from study '{st.name}'" if st is not None else "") + ".",
                 table=Table(["Joint", "Kind", "Parent -> child", "Origin", "Axis", "Limits", "Motor", "Drive"],
                             rows, "Joints"), data={"joints": [j.to_dict() for j in asm.joints]})


@command("ground", "ground {component}", "Fix a part's rigid body to the world", ["ground palm"], "Motion",
         slots={"component": "component"})
def _ground(ctx, args, opts):
    notes = _ensure_assembly(ctx)
    asm = _asm(ctx)
    rb = _rbody(ctx, args["component"])
    j = next((j for j in asm.joints if j.child == rb.id), None)
    if j is not None:
        raise CommandError(f"{rb.name} is the child of joint '{j.name}'; a grounded body cannot also hang from a joint")
    _save(ctx, f"ground {rb.name}")
    rb.grounded = True
    return Reply(f"{rb.name} is grounded (fixed to the world)." + "".join(f"\n- {n}" for n in notes),
                 chips=["joints", "add joint revolute between "])


@command("couple", "couple {leader} to {follower}",
         "Ideal transmission between two joints: q_follower = ratio x q_leader", ["couple left hinge to right hinge "
                                                                                  "ratio=-1"], "Motion",
         options={"ratio": "q_follower / q_leader (e.g. -1 for a mirror)"},
         slots={"leader": "joint", "follower": "joint"})
def _couple(ctx, args, opts):
    asm = _asm(ctx)
    lead, fol = _joint(ctx, args["leader"]), _joint(ctx, args["follower"])
    if "ratio" not in opts:
        raise CommandError("give the ratio q_follower / q_leader (a transmission ratio is never assumed)",
                           chips=[f"couple {lead.name} to {fol.name} ratio=-1",
                                  f"couple {lead.name} to {fol.name} ratio=1"])
    try:
        r = float(opts["ratio"])
    except ValueError as exc:
        raise CommandError("ratio must be a number") from exc
    if r == 0 or not math.isfinite(r):
        raise CommandError("ratio must be finite and non-zero")
    if any(c.follower == fol.id for c in asm.couplings):
        raise CommandError(f"joint '{fol.name}' already follows another joint")
    _save(ctx, f"couple {lead.name} to {fol.name}")
    c = Coupling(name=f"{lead.name} -> {fol.name}", leader=lead.id, follower=fol.id, ratio=r,
                 note="Ideal transmission: massless, rigid, lossless, no backlash.")
    asm.couplings.append(c)
    probs = [p for p in asm.validate() if c.name in p or fol.name in p]
    return Reply(f"Coupled: q({fol.name}) = {r:g} x q({lead.name}) (ideal transmission)."
                 + (" Problems: " + "; ".join(probs) if probs else ""), kind="warn" if probs else "ok",
                 chips=["joints"], data={"coupling": c.to_dict()})


# ============================================================================================== drives
def _drive_target(ctx, text):
    asm = _asm(ctx)
    m = next((m for m in asm.motors if m.name.lower() == text.strip().lower()), None)
    if m is not None:
        return asm.joint(m.joint), m
    try:
        j = _joint(ctx, text)
    except CommandError:
        if asm.motors:
            m = _motor(ctx, text)
            return asm.joint(m.joint), m
        raise
    return j, asm.motor_of_joint(j.id)


def _set_driver(ctx, opts, j, mode, profile, label, end_time=None):
    asm = _asm(ctx)
    if j.kind == "fixed":
        raise CommandError(f"joint '{j.name}' is fixed and cannot be driven")
    c = next((c for c in asm.couplings if c.follower == j.id), None)
    if c is not None:
        lead = asm.joint(c.leader)
        raise CommandError(f"joint '{j.name}' follows '{lead.name}' through a coupling; drive the leader",
                           chips=[f"drive {lead.name} "])
    st = _motion_study(ctx, opts)
    _save(ctx, f"drive {j.name}")
    S = get_mbd(st)
    S.drivers = [d for d in S.drivers if d.joint != j.id] + [Driver(name=label, joint=j.id, mode=mode,
                                                                    profile=profile)]
    note = ""
    if end_time is not None and end_time > S.duration_s + 1e-12:
        n = math.ceil(end_time / S.output_dt_s - 1e-9)
        S.duration_s = round(n * S.output_dt_s, 12)
        note = f" The study duration was extended to {S.duration_s:g} s to include the whole motion."
    set_mbd(st, S)
    return st, note


def _motor_warning(m) -> str:
    if m is None:
        return ""
    from opencae.assembly.motors import missing_ratings
    miss = missing_ratings(m)
    return (f" Motor '{m.name}' has no {', '.join(miss)}: a torque drive cannot be limited and the check cannot run."
            if miss else "")


@command("drive angle", ["drive {target} angle {a0} to {a1} in {t}", "drive {target} position {a0} to {a1} in {t}"],
         "Prescribe a joint's motion: a ramp from one angle (or position) to another in a given time",
         ["drive Finger motor angle 0 to 20deg in 1s", "drive slider position 0 to 30 in 2s"], "Motion",
         options={"study": "motion study name"}, slots={"target": "motor or joint"})
def _drive_angle(ctx, args, opts):
    j, m = _drive_target(ctx, args["target"])
    t = _q(ctx, args["t"], "time", "s")
    if not t > 0:
        raise CommandError("the time must be > 0")
    if j.kind == "revolute":
        a0, a1 = _q(ctx, args["a0"], "angle", "deg"), _q(ctx, args["a1"], "angle", "deg")
        shown = f"{math.degrees(a0):.4g} -> {math.degrees(a1):.4g} deg"
    else:
        a0, a1 = float(args["a0"].replace("mm", "")), float(args["a1"].replace("mm", ""))
        shown = f"{a0:.4g} -> {a1:.4g} {ctx.project.unit_system.split('-')[0]}"
    st, note = _set_driver(ctx, opts, j, "position", Profile("ramp", t0=0.0, t1=t, v0=a0, v1=a1),
                           f"{m.name if m else j.name}: {shown} in {t:g} s", end_time=t)
    return Reply(f"Joint '{j.name}' prescribed: {shown} in {t:g} s (study '{st.name}'). The run gives the torque "
                 "this motion needs." + note + _motor_warning(m), chips=["run motion"]
                 + ([f"check motor {m.name}"] if m else []), data={"study": st.id, "joint": j.id})


@command("drive speed", "drive {target} speed {speed}",
         "Prescribe a constant joint speed (optionally reached over ramp=<time>)",
         ["drive Finger motor speed 30rpm", "drive rotor speed 6000rpm ramp=0.5s"], "Motion",
         options={"ramp": "time to reach the speed", "study": "motion study name"},
         slots={"target": "motor or joint"})
def _drive_speed(ctx, args, opts):
    j, m = _drive_target(ctx, args["target"])
    if j.kind == "revolute":
        w = _q(ctx, args["speed"], "speed", "rpm")
        shown = f"{w * 60 / (2 * math.pi):.4g} rpm"
    else:
        w = float(args["speed"].replace("mm/s", ""))
        shown = f"{w:.4g} {ctx.project.unit_system.split('-')[0]}/s"
    ramp = _q(ctx, opts["ramp"], "time", "s") if opts.get("ramp") else 0.0
    prof = Profile("ramp", t0=0.0, t1=ramp, v0=0.0, v1=w) if ramp > 0 else Profile("constant", value=w)
    st, note = _set_driver(ctx, opts, j, "velocity", prof, f"{m.name if m else j.name}: {shown}")
    return Reply(f"Joint '{j.name}' prescribed at {shown}" + (f" after a {ramp:g} s ramp" if ramp else "")
                 + f" (study '{st.name}')." + note + _motor_warning(m), chips=["run motion"],
                 data={"study": st.id, "joint": j.id})


@command("drive torque", "drive {target} torque {torque}",
         "Apply a constant torque (force on a slider) to a joint; with a motor it is limited by the motor's "
         "torque-speed line", ["drive Finger motor torque 0.5Nm"], "Motion",
         options={"study": "motion study name"}, slots={"target": "motor or joint"})
def _drive_torque(ctx, args, opts):
    j, m = _drive_target(ctx, args["target"])
    if j.kind == "revolute":
        T = _q(ctx, args["torque"], "torque", "Nm")
        shown = f"{T:.4g} N m"
    else:
        T = _q(ctx, args["torque"], "force", "N")
        shown = f"{T:.4g} N"
    st, note = _set_driver(ctx, opts, j, "effort", Profile("constant", value=T), f"{m.name if m else j.name}: {shown}")
    extra = ""
    if m is not None and not _motor_warning(m):
        from opencae.assembly.motors import output_stall_torque
        ts = output_stall_torque(m)
        extra = (f" Motor '{m.name}' limits it to its torque-speed line (at most {ts:.4g} N m at standstill"
                 + (", so the command will be clipped" if abs(T) > ts else "") + ").")
    return Reply(f"Joint '{j.name}' driven by {shown} (study '{st.name}')." + extra + note + _motor_warning(m),
                 chips=["run motion"] + ([f"check motor {m.name}"] if m else []), data={"study": st.id, "joint": j.id})


@command("motion settings", "motion settings",
         "Show or change the motion study settings (duration, time step, output interval, gravity, integrator)",
         ["motion settings duration=1 dt=1e-4", "motion settings gravity=off", "motion settings gravity=-z"],
         "Motion", options={"duration": "s", "dt": "time step (s)", "output": "output interval (s)",
                            "gravity": "on|off|-z|+y|a,b,c (m/s^2)", "integrator": "RK4|implicitfast",
                            "study": "motion study name"})
def _motion_settings(ctx, args, opts):
    st = _motion_study(ctx, opts)
    S = get_mbd(st)
    changed = []
    if any(k in opts for k in ("duration", "dt", "output", "gravity", "integrator")):
        _save(ctx, "motion settings")
    if "duration" in opts:
        S.duration_s = _q(ctx, opts["duration"], "time", "s")
        changed.append("duration")
    if "dt" in opts:
        S.dt_s = _q(ctx, opts["dt"], "time", "s")
        changed.append("dt")
        if "output" not in opts and S.output_dt_s < S.dt_s:
            S.output_dt_s = S.dt_s
    if "output" in opts:
        S.output_dt_s = _q(ctx, opts["output"], "time", "s")
        changed.append("output")
    if "gravity" in opts:
        g = opts["gravity"].strip().lower()
        if g in ("off", "0", "none", "no"):
            S.gravity = [0.0, 0.0, 0.0]
        elif g in ("on", "yes"):
            S.gravity = [0.0, 0.0, -GRAVITY]
        elif g in AXES:
            S.gravity = [GRAVITY * float(v) for v in AXES[g]]
        else:
            S.gravity = _vec(g, "gravity")
        changed.append("gravity")
    if "integrator" in opts:
        it = {"rk4": "RK4", "implicitfast": "implicitfast"}.get(opts["integrator"].lower())
        if it is None:
            raise CommandError("integrator must be RK4 or implicitfast")
        S.integrator = it
        changed.append("integrator")
    set_mbd(st, S)
    warn = []
    if S.dt_s > 0 and S.output_dt_s > 0:
        r = S.output_dt_s / S.dt_s
        if abs(r - round(r)) > 1e-6 or r < 1 - 1e-9:
            warn.append("the output interval must be a whole multiple of dt")
        n = S.duration_s / S.output_dt_s
        if abs(n - round(n)) > 1e-6:
            warn.append("the duration must be a whole multiple of the output interval")
    rows = [["duration", S.duration_s, "s"], ["time step dt", S.dt_s, "s"], ["output interval", S.output_dt_s, "s"],
            ["gravity", _fmt_v(S.gravity), "m/s^2"], ["integrator", S.integrator, ""],
            ["drives", len(S.drivers), ""], ["applied loads", len(S.loads), ""]]
    text = (f"Motion study '{st.name}'" + (f": changed {', '.join(changed)}." if changed else ".")
            + ("" if not warn else " Fix: " + "; ".join(warn) + "."))
    return Reply(text, kind="warn" if warn else "ok", table=Table(["Setting", "Value", "Unit"], rows, st.name),
                 chips=["run motion"], data={"study": st.id, "settings": S.to_dict()})


# ============================================================================================== check
def _load_result(ctx, st):
    from opencae.mbd import MBDResult
    res = getattr(st, "results", None)
    d = getattr(res, "directory", "") if res is not None else ""
    if not d or not getattr(res, "completed", False):
        return None
    try:
        return MBDResult.load(Path(ctx.session.data_dir) / d)
    except Exception:  # noqa: BLE001
        return None


@command("check motor", "check motor [{motor}]",
         "Is the motor enough for the last motion run? Required torque vs its torque-speed line",
         ["check motor Finger motor", "check motor Motor study=\"A - motor closing (prescribed)\""], "Motion",
         options={"study": "motion study name"}, slots={"motor": "motor"})
def _check_motor(ctx, args, opts):
    from opencae.assembly.motors import MotorError, missing_ratings, motor_check
    if not args.get("motor"):          # the only motor needs no name
        motors = _asm(ctx).motors
        if len(motors) != 1:
            raise CommandError("which motor? " + (", ".join(m.name for m in motors) or "there is no motor yet"),
                               chips=[f"check motor {m.name}" for m in motors] or ["assign motor <component>"])
        args = {**args, "motor": motors[0].name}
    m = _motor(ctx, args["motor"])
    miss = missing_ratings(m)
    if miss:
        raise CommandError(f"motor '{m.name}' has no {', '.join(miss)}: not evaluated; give them",
                           chips=[f"assign motor ... stall=.. noload=.."])
    proj = ctx.project
    mbd = [st for st in proj.studies if st.analysis.analysis_type == "mbd"]
    if opts.get("study"):
        cands = [_find(mbd, opts["study"], "motion study")]
    else:
        act = ctx.session.study
        cands = ([act] if act in mbd else []) + [st for st in mbd if st is not act]
    for st in cands:
        res = _load_result(ctx, st)
        if res is not None and m.joint in res.joint_effort:
            break
    else:
        raise CommandError("no motion result with this motor's joint: run the motion study first",
                           chips=["run motion"])
    try:
        chk = motor_check(m, res)
    except MotorError as exc:
        raise CommandError(str(exc)) from exc
    rows = [["largest torque needed", chk["required_peak_Nm"], "N m", f"at t = {chk['at_time_s']:.4g} s"],
            ["speed there (output)", chk["speed_at_peak_rpm"], "rpm", ""],
            ["torque available there", chk["available_Nm"], "N m", "torque-speed line"],
            ["margin at the peak", None if chk["margin"] is None else 100 * chk["margin"], "%", ""],
            ["first shortfall", chk["exceeds_at_s"], "s", "" if chk["exceeds_at_s"] is not None else "none"],
            ["RMS torque", chk["rms_Nm"], "N m", ""],
            ["rated output torque", chk["rated_output_Nm"], "N m",
             "" if chk["continuous_ok"] is None else ("ok" if chk["continuous_ok"] else "exceeded")],
            ["stall / no-load (output)", f"{chk['stall_output_Nm']:.4g} / {chk['no_load_output_rpm']:.4g}",
             "N m / rpm", ", ".join(chk["unverified_values"]) or "datasheet/measured"]]
    data = {k: v for k, v in chk.items() if k != "points"}
    data.update(study=st.id, study_name=st.name, n_points=len(chk["points"]))
    return Reply(f"{chk['verdict']} (study '{st.name}'; the required torque is the joint effort of the run)",
                 kind="ok" if chk["ok"] else "warn",
                 table=Table(["Quantity", "Value", "Unit", "Note"], rows, f"Motor check: {m.name}"),
                 chips=[f"motor info {m.name}"], data=data)


# ============================================================================================== applied loads
@command("apply load", "apply load {target} at {point}",
         "Put an external force (a payload, a tool reaction) on a part in the motion study, at a point; it acts "
         "throughout the motion (gravity-like with frame=assembly, or turning with the part with frame=body)",
         ["apply load Left_jaw at -103,20,210 force=1.25N dir=-z",
          "apply load gripper at 0,0,250 force=5N dir=-z moment=0.1Nm mdir=y"], "Motion",
         options={"force": "force, e.g. 2.5N (required)", "dir": "-z (default), +x .. or a,b,c",
                  "moment": "optional moment, e.g. 0.1Nm", "mdir": "moment axis (default z)",
                  "frame": "assembly (fixed directions, default: a hanging payload) or body (turns with the part)",
                  "name": "load name", "study": "motion study name"},
         slots={"target": "component"})
def _apply_load(ctx, args, opts):
    from opencae.assembly.model import AppliedLoad
    if "force" not in opts and "moment" not in opts:
        raise CommandError("Give the force: apply load <part> at x,y,z force=2.5N dir=-z (a load is never assumed)")
    rb = _rbody(ctx, args["target"])
    pt = _vec(args["point"], "the point")
    F = _q(ctx, opts["force"], "force", "N") if "force" in opts else 0.0
    d = np.asarray(_vec(opts.get("dir", "-z"), "dir"), float)
    if np.linalg.norm(d) == 0:
        raise CommandError("dir= must not be zero")
    d = d / np.linalg.norm(d)
    Mv = [0.0, 0.0, 0.0]
    if "moment" in opts:
        M = _q(ctx, opts["moment"], "torque", "Nm")
        md = np.asarray(_vec(opts.get("mdir", "z"), "mdir"), float)
        Mv = (M * md / np.linalg.norm(md)).tolist()
    frame = str(opts.get("frame", "assembly")).lower()
    if frame not in ("assembly", "body"):
        raise CommandError("frame= is assembly or body")
    st = _motion_study(ctx, opts)
    _save(ctx, "apply load")
    S = get_mbd(st)
    name = opts.get("name") or f"Load {len(S.loads) + 1} on {rb.name}"
    S.loads = [x for x in S.loads if x.name != name] + [AppliedLoad(
        name=name, body=rb.id, point=list(pt), force_N=(F * d).tolist(), moment_Nm=Mv, frame=frame,
        note="given with apply load")]
    set_mbd(st, S)
    u = ctx.project.unit_system.split("-")[0]
    return Reply(f"'{name}': {F:g} N towards {', '.join(f'{x:.3g}' for x in d)} on {rb.name} at "
                 f"({', '.join(f'{x:g}' for x in pt)}) {u}, {frame} frame, through the whole motion (study "
                 f"'{st.name}'). It enters the joint torques and, through the motion loads, every part's stress.",
                 chips=["run motion", "applied loads"], data={"study": st.name, "load": name})


@command("applied loads", "applied loads", "List the external loads of the motion study", ["applied loads"],
         "Motion", options={"study": "motion study name"})
def _applied_loads(ctx, args, opts):
    st = _motion_study(ctx, opts, create=False)
    S = get_mbd(st)
    asm = _asm(ctx)
    rows = [[ld.name, _bname(asm, ld.body), ", ".join(f"{x:g}" for x in ld.point),
             ", ".join(f"{x:.4g}" for x in ld.force_N), ", ".join(f"{x:.4g}" for x in ld.moment_Nm), ld.frame]
            for ld in S.loads]
    return Reply(f"{len(rows)} applied load(s) in '{st.name}'.", "info",
                 table=Table(["name", "part", "point", "force N", "moment N m", "frame"], rows),
                 chips=["apply load", "run motion"])


@command("remove applied load", "remove applied load {name}", "Remove an external load of the motion study",
         ["remove applied load Load 1 on Left_jaw"], "Motion", options={"study": "motion study name"})
def _remove_applied_load(ctx, args, opts):
    st = _motion_study(ctx, opts, create=False)
    S = get_mbd(st)
    nm = args["name"].strip().strip("\"'").lower()
    keep = [x for x in S.loads if x.name.lower() != nm]
    if len(keep) == len(S.loads):
        raise CommandError(f"No applied load called '{args['name']}'.", chips=["applied loads"])
    _save(ctx, "remove applied load")
    S.loads = keep
    set_mbd(st, S)
    return Reply(f"Applied load '{args['name']}' removed.", "ok", chips=["applied loads"])
