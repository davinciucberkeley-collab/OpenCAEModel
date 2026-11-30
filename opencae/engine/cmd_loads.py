"""Supports and loads by command: fix, load, pressure, gravity, temperature, heat, convection, remove, loads.

Supports and structural loads of a component live in its structural study ("structural – <component>", created on
first use); thermal conditions live in its thermal study. A load is never assumed.
"""
from __future__ import annotations

import re

from opencae.engine import resolve as R
from opencae.engine.assumptions import setter
from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.services import STRUCTURAL_SUPPORTS
from opencae.utilities.units import STANDARD_GRAVITY_SI

ASSUMED = " (assumed)"


def _refs(body, faces: list) -> list:
    from opencae.geometry.references import make_ref
    return [make_ref(body, "face", int(i)) for i in faces]


def _faces_text(ctx, body, faces: list) -> str:
    return ", ".join(R.face_label(body, i, ctx.units) for i in faces)


def setup_study(ctx, analysis: str, target):
    """The study that holds the set-up of this component for this analysis (the active one when it fits). A part
    glued to others with bond belongs to the bonded study: its supports and loads go there."""
    if analysis == "structural":
        from opencae.engine.cmd_bond import bonded_study
        sb = bonded_study(ctx.project)
        if sb is not None and target.id in sb.analysis_body_ids():
            return sb
    st, _ = ctx.study_for(analysis, [target], prefer_active=True)
    return st


def add_fixed(ctx, study, body, faces: list, assumed: bool = False):
    from opencae.project.model import Constraint
    c = Constraint("fixed", _refs(body, faces), name="Fixed support" + (ASSUMED if assumed else ""))
    study.constraints.append(c)
    return c


def assume_support(ctx, study, targets: list) -> None:
    """Documented default when a structural study has no support: the largest flat face of the grounded (else the
    first) component is held fixed."""
    t = next((x for x in targets if x.data.get("grounded")), targets[0])
    body = ctx.body(t)
    faces, _note = R.resolve_faces(ctx.session, body, "largest", study)
    n = faces[0] + 1
    val = ctx.assume("support", t.name, f"fixed face {n}", "",
                     f"no support was given; the largest flat face of {t.name} is held fixed",
                     [f"fix {t.name} face largest", f"fix {t.name} face base", f"fix {t.name} face bottom"],
                     data={"study": study.id, "bodies": [t.id]},
                     question=f"{t.name} has no support. Where is it held? "
                              f"The usual default is its largest flat face (face {n}).")
    _apply_support_value(ctx, study, body, val)


def _apply_support_value(ctx, study, body, value: str) -> str:
    spec = re.sub(r"^\s*fixed\s+", "", str(value).strip(), flags=re.IGNORECASE)
    faces, _ = R.resolve_faces(ctx.session, body, spec, study)
    study.constraints = [c for c in study.constraints if not (c.name.endswith(ASSUMED) and c.kind == "fixed")]
    add_fixed(ctx, study, body, faces, assumed=True)
    return "fixed face " + ", ".join(str(i + 1) for i in faces)


@setter("support")
def _set_support(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    body = ctx.session.bodies.get((a.data.get("bodies") or [""])[0])
    if st is None or body is None:
        raise CommandError(f"The study or component of {a.id} no longer exists.")
    return _apply_support_value(ctx, st, body, text)


# ------------------------------------------------------------------------------------------------ structural
@command("fix", "fix {target} [face {where}]", "Hold a face of a component fixed (a support).",
         ["fix palm face largest", "fix left finger face base", "fix bracket face 3", "fix palm face -y"], "Loads",
         aliases=["support {target} [face {where}]"], slots={"target": "component"})
def cmd_fix(ctx, args, opts):
    t = ctx.one(args["target"])
    body = ctx.body(t)
    st = setup_study(ctx, "structural", t)
    where = args.get("where") if isinstance(args.get("where"), str) else opts.get("face")
    ctx.save_point("fix")
    note = ""
    if not where:
        faces, _ = R.resolve_faces(ctx.session, body, "largest", st)
        ctx.assume("support", t.name, f"fixed face {faces[0] + 1}", "",
                   f"no face was named; the largest flat face of {t.name} is held fixed",
                   [f"fix {t.name} face largest", f"fix {t.name} face base"],
                   data={"study": st.id, "bodies": [t.id]},
                   question=f"Which face of {t.name} is held? See them with: faces of {t.name}")
        st.constraints = [c for c in st.constraints if not (c.name.endswith(ASSUMED) and c.kind == "fixed")]
        add_fixed(ctx, st, body, faces, assumed=True)
        over = []
    else:
        faces, note = R.resolve_faces(ctx.session, body, where, st)
        over = ctx.ledger.override("support", bodies=[t.id], study=st.id)
        if over:   # the assumed support is replaced by the one the person gives
            st.constraints = [c for c in st.constraints if not (c.name.endswith(ASSUMED) and c.kind == "fixed")]
        add_fixed(ctx, st, body, faces)
    txt = f"{t.name}: fixed on {_faces_text(ctx, body, faces)} (study {st.name})."
    if note:
        txt += f" Note: {note}."
    if over:
        txt += f" This replaces the assumed support ({', '.join(over)})."
    ctx.engine.emit("changed", "loads")
    return Reply(txt, chips=[f"load {t.name} face tip force=<F> dir=-z", "loads"],
                 data={"study": st.name, "faces": [i + 1 for i in faces], "component": t.name})


@command("load", "load {target} [face {where}]", "Apply a force to a face of a component (the total force, "
         "spread over the face). A load is never assumed.",
         ["load left finger face tip force=5N dir=-y", "load beam face +x force=1kN dir=0,0,-1"], "Loads",
         aliases=["force {target} [face {where}]"],
         options={"force": "total force, e.g. 5N or 1kN (required)", "dir": "+x -x +y -y +z -z or a vector 0,0,-1 "
                  "(required)", "face": "the face, if not written after the component"},
         slots={"target": "component"})
def cmd_load(ctx, args, opts):
    from opencae.project.model import Load
    t = ctx.one(args["target"])
    body = ctx.body(t)
    where = args.get("where") if isinstance(args.get("where"), str) else opts.get("face")
    miss = [k for k in ("force", "dir") if k not in opts] + ([] if where else ["face"])
    if miss:
        raise CommandError(f"A load needs {', '.join(miss)}; it is never assumed. "
                           f"Example: load {t.name} face tip force=5N dir=-y", chips=[f"faces of {t.name}"])
    F = ctx.quantity(opts["force"], "force", "n")
    if F == 0:
        raise CommandError("The force is zero. Give its size, for example force=5N.")
    d = R.direction(opts["dir"])
    if F < 0:
        F, d = -F, [-x for x in d]
    st = setup_study(ctx, "structural", t)
    faces, note = R.resolve_faces(ctx.session, body, where, st)
    ctx.save_point("load")
    n = sum(1 for x in st.loads if x.kind == "force") + 1
    ld = Load("force", _refs(body, faces), {"magnitude": float(F), "direction": d, "coordinate_system": "global"},
              name=f"Force {n}")
    st.loads.append(ld)
    txt = (f"{t.name}: force {F:g} N towards {R.direction_label(d)} on {_faces_text(ctx, body, faces)} "
           f"(study {st.name}, load '{ld.name}').")
    if note:
        txt += f" Note: {note}."
    ctx.engine.emit("changed", "loads")
    return Reply(txt, chips=[f"run structural on {t.name}", "loads"],
                 data={"study": st.name, "load": ld.name, "force_N": float(F), "direction": d,
                       "faces": [i + 1 for i in faces]})


@command("displace", "displace {target} [face {where}]",
         "Prescribe the displacement of a face (a displacement boundary condition): ux, uy, uz each a value "
         "(0 holds that direction) or left out (free).",
         ["displace bracket face -x ux=0", "displace beam face +x uz=-0.5mm", "displace plate face 3 ux=0 uy=0"],
         "Loads", options={"ux": "displacement along x, e.g. 0 or 0.1mm", "uy": "along y", "uz": "along z",
                           "face": "the face, if not written after the component"},
         slots={"target": "component"})
def cmd_displace(ctx, args, opts):
    from opencae.project.model import Constraint
    t = ctx.one(args["target"])
    body = ctx.body(t)
    where = args.get("where") if isinstance(args.get("where"), str) else opts.get("face")
    if not where:
        raise CommandError(f"Name the face: displace {t.name} face -x ux=0", chips=[f"faces of {t.name}"])
    vals = {}
    for k in ("ux", "uy", "uz"):
        if opts.get(k) is None:
            vals[k] = None
            continue
        v = str(opts[k]).strip()
        vals[k] = 0.0 if v in ("0", "0.0") else ctx.quantity(v if any(c.isalpha() for c in v) else
                                                             v + ctx.units.length, "length", ctx.units.length)
    if all(v is None for v in vals.values()):
        raise CommandError("Give at least one of ux=, uy=, uz= (0 holds that direction).")
    st = setup_study(ctx, "structural", t)
    faces, note = R.resolve_faces(ctx.session, body, where, st)
    ctx.save_point("displace")
    n = sum(1 for c in st.constraints if c.kind == "displacement") + 1
    c = Constraint("displacement", _refs(body, faces), name=f"Displacement {n}")
    c.params = dict(vals)
    st.constraints.append(c)
    u = ", ".join(f"{k} = {v:g} {ctx.units.length}" if v is not None else f"{k} free" for k, v in vals.items())
    txt = f"{t.name}: {u} on {_faces_text(ctx, body, faces)} (study {st.name}, '{c.name}')."
    if note:
        txt += f" Note: {note}."
    ctx.engine.emit("changed", "loads")
    return Reply(txt, chips=[f"run structural on {t.name}", "loads"],
                 data={"study": st.name, "faces": [i + 1 for i in faces], "params": vals})


@command("pressure", "pressure {target} face {where} {p}", "Apply a pressure to a face (positive pushes into "
         "the face).", ["pressure palm face top 0.2MPa", "pressure tank face 4 150kPa"], "Loads",
         slots={"target": "component"})
def cmd_pressure(ctx, args, opts):
    from opencae.project.model import Load
    t = ctx.one(args["target"])
    body = ctx.body(t)
    us = ctx.units
    p_pa = ctx.quantity(args["p"], "pressure", "pa")
    st = setup_study(ctx, "structural", t)
    faces, note = R.resolve_faces(ctx.session, body, args["where"], st)
    ctx.save_point("pressure")
    n = sum(1 for x in st.loads if x.kind == "pressure") + 1
    ld = Load("pressure", _refs(body, faces), {"magnitude": float(p_pa * us.stress_from_si)}, name=f"Pressure {n}")
    st.loads.append(ld)
    txt = (f"{t.name}: pressure {p_pa * us.stress_from_si:g} {us.stress} on {_faces_text(ctx, body, faces)} "
           f"(study {st.name}).") + (f" Note: {note}." if note else "")
    ctx.engine.emit("changed", "loads")
    return Reply(txt, chips=[f"run structural on {t.name}", "loads"],
                 data={"study": st.name, "load": ld.name, "pressure_Pa": float(p_pa)})


def _gravity_studies(ctx, target_text) -> list:
    p = ctx.project
    if target_text:
        out = []
        for t in ctx.resolve(target_text):
            out.append(setup_study(ctx, "structural", t))
        return out
    if p.study.analysis.analysis_type == "linear_static":
        return [p.study]
    out = [st for st in p.studies if st.analysis.analysis_type == "linear_static"]
    if not out:
        raise CommandError("There is no structural study to put gravity on yet. Name a component: "
                           "gravity on on <component>, or set up a support or load first.",
                           chips=["list components"])
    return out


@command("gravity", "gravity {state} [on {target}]", "Turn the weight of the parts on or off in the "
         "structural studies (needs a material with a density).",
         ["gravity on", "gravity on dir=-y", "gravity off", "gravity on on palm"], "Loads",
         options={"dir": "direction of gravity: -z (default, recorded as an assumption), -y, ...",
                  "g": "acceleration in m/s² (default 9.80665)"}, slots={"target": "component"})
def cmd_gravity(ctx, args, opts):
    from opencae.project.model import Load
    state = args["state"].lower()
    if state not in ("on", "off"):
        raise CommandError("Write: gravity on  or  gravity off")
    studies = _gravity_studies(ctx, args.get("target") if isinstance(args.get("target"), str) else "")
    ctx.save_point("gravity")
    for st in studies:
        st.loads = [x for x in st.loads if x.kind != "gravity"]
    if state == "off":
        ctx.engine.emit("changed", "loads")
        return Reply("Gravity is off in " + ", ".join(st.name for st in studies) + ".",
                     data={"studies": [st.name for st in studies], "gravity": False})
    try:
        g = float(str(opts.get("g", STANDARD_GRAVITY_SI)).replace("m/s2", "").replace("m/s²", ""))
    except ValueError:
        raise CommandError(f"g={opts.get('g')} is not a number (m/s²).")
    us = ctx.units
    for st in studies:
        if "dir" in opts:
            d = R.direction(opts["dir"])
            ctx.ledger.override("gravity direction", study=st.id)
        else:
            val = ctx.assume("gravity direction", st.name, "-z", "",
                             "no direction was given; gravity acts downwards along -z",
                             [f"gravity on dir={x}" for x in ("-z", "-y", "-x")], data={"study": st.id},
                             question="Along which direction does gravity act? The usual default is -z.")
            d = R.direction(val)
        st.loads.append(Load("gravity", [], {"magnitude": g * us.accel_from_si, "direction": d}, name="Gravity"))
    ctx.engine.emit("changed", "loads")
    d_txt = R.direction_label(d)
    return Reply(f"Gravity is on ({g:g} m/s² towards {d_txt}) in " + ", ".join(st.name for st in studies) + ".",
                 data={"studies": [st.name for st in studies], "gravity": True, "direction": d, "g": g})


@setter("gravity direction")
def _set_gravity(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    if st is None:
        raise CommandError(f"The study of {a.id} no longer exists.")
    d = R.direction(text)
    hit = [x for x in st.loads if x.kind == "gravity"]
    if not hit:
        raise CommandError(f"Gravity is off in {st.name}; turn it on with: gravity on dir={text}")
    for x in hit:
        x.params["direction"] = d
    return R.direction_label(d)


# ------------------------------------------------------------------------------------------------ thermal
def _split_tail(ctx, rest: str, what: str) -> tuple:
    """"left finger face tip 80C" -> (target text, face spec or "", value text)."""
    words = rest.split()
    if len(words) < 2:
        raise CommandError(f"Write: {what}")
    value = words[-1]
    head = words[:-1]
    low = [w.lower() for w in head]
    where = ""
    if "face" in low:
        k = len(low) - 1 - low[::-1].index("face")
        where = " ".join(head[k + 1:])
        head = head[:k]
    if not head:
        raise CommandError(f"Write: {what}")
    return " ".join(head), where, value


@command("temperature", "temperature {rest}", "Hold a face of a component at a temperature (thermal study).",
         ["temperature left finger face base 20C", "temperature plate face 2 80C"], "Loads",
         slots={"rest": "component"})
def cmd_temperature(ctx, args, opts):
    from opencae.project.model import Constraint
    syntax = "temperature <component> face <face> <T>, for example: temperature palm face bottom 20C"
    name, where, value = _split_tail(ctx, args["rest"], syntax)
    t = ctx.one(name)
    body = ctx.body(t)
    if not where:
        raise CommandError(f"Which face of {t.name} is held at that temperature? Write: " + syntax,
                           chips=[f"faces of {t.name}"])
    T = ctx.quantity(value, "temperature", "c")
    st = setup_study(ctx, "thermal", t)
    faces, note = R.resolve_faces(ctx.session, body, where, st)
    ctx.save_point("temperature")
    n = sum(1 for c in st.constraints if c.kind == "temperature") + 1
    st.constraints.append(Constraint("temperature", _refs(body, faces), {"value": float(T)},
                                     name=f"Temperature {n}"))
    ctx.engine.emit("changed", "loads")
    return Reply(f"{t.name}: {T:g} °C held on {_faces_text(ctx, body, faces)} (study {st.name})."
                 + (f" Note: {note}." if note else ""), chips=[f"run thermal on {t.name}", "loads"],
                 data={"study": st.name, "temperature_C": float(T), "faces": [i + 1 for i in faces]})


@command("heat", "heat {rest}", "Put heat power into a component: through a face, or spread over its volume "
         "when no face is named.", ["heat left finger face tip 2W", "heat motor housing 5W"], "Loads",
         slots={"rest": "component"})
def cmd_heat(ctx, args, opts):
    from opencae.project.model import EntityRef, Load
    name, where, value = _split_tail(ctx, args["rest"], "heat <component> [face <face>] <power>, for example: "
                                                         "heat palm face top 5W")
    t = ctx.one(name)
    body = ctx.body(t)
    P = ctx.quantity(value, "power", "w")
    st = setup_study(ctx, "thermal", t)
    ctx.save_point("heat")
    n = sum(1 for x in st.loads if x.kind in ("heat_power", "heat_generation")) + 1
    if where:
        faces, note = R.resolve_faces(ctx.session, body, where, st)
        st.loads.append(Load("heat_power", _refs(body, faces), {"magnitude": float(P)}, name=f"Heat {n}"))
        txt = f"{t.name}: {P:g} W enters through {_faces_text(ctx, body, faces)} (study {st.name})."
        if note:
            txt += f" Note: {note}."
    else:
        vol_m3 = body.volume / ctx.units.length_from_si ** 3
        if vol_m3 <= 0:
            raise CommandError(f"{t.name} has no volume, so heat cannot be spread over it. Name a face.")
        st.loads.append(Load("heat_generation", [EntityRef("body", body.id)], {"magnitude": float(P) / vol_m3},
                             name=f"Heat {n}"))
        txt = (f"{t.name}: {P:g} W generated evenly in its volume ({P / vol_m3:.4g} W/m³ x {vol_m3:.4g} m³; "
               f"study {st.name}).")
    ctx.engine.emit("changed", "loads")
    return Reply(txt, chips=[f"run thermal on {t.name}", "loads"],
                 data={"study": st.name, "power_W": float(P)})


def add_convection(ctx, study, bodies: list, h: float, T: float, assumed: bool = False):
    """Convection on every face of the bodies that carries no other thermal condition."""
    from opencae.project.model import Load
    used = {(r.body, r.index) for it in list(study.constraints) + list(study.loads)
            for r in it.targets if r.kind == "face" and getattr(it, "kind", "") != "convection"}
    refs = []
    for b in bodies:
        refs += _refs(b, [f.index for f in b.faces if (b.id, f.index) not in used])
    if not refs:
        raise CommandError("Every face already carries a thermal condition; there is no free face for convection.")
    study.loads = [x for x in study.loads if not (x.kind == "convection" and x.name.endswith(ASSUMED))]
    ld = Load("convection", refs, {"film": float(h), "ambient": float(T)},
              name="Convection" + (ASSUMED if assumed else ""))
    study.loads.append(ld)
    return ld


@command("convection", "convection {target}", "Cool (or heat) the free faces of a component by convection.",
         ["convection palm h=10 T=20C", "convection left finger h=25 T=30C"], "Loads",
         options={"h": "film coefficient in W/(m²·K) (required)", "T": "air temperature (required)"},
         slots={"target": "component"})
def cmd_convection(ctx, args, opts):
    t = ctx.one(args["target"])
    body = ctx.body(t)
    miss = [k for k in ("h", "t") if k not in opts]
    if miss:
        raise CommandError(f"Convection needs {' and '.join('T' if k == 't' else k for k in miss)}. "
                           f"Example: convection {t.name} h=10 T=20C")
    m = re.match(r"^\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)", str(opts["h"]))
    if not m:
        raise CommandError(f"h={opts['h']} is not a number (W/m²K).")
    h = float(m.group(1))
    if h <= 0:
        raise CommandError("The film coefficient h must be greater than zero.")
    T = ctx.quantity(opts["t"], "temperature", "c")
    st = setup_study(ctx, "thermal", t)
    ctx.save_point("convection")
    over = ctx.ledger.override("convection", study=st.id) + ctx.ledger.override("ambient temperature", study=st.id)
    st.loads = [x for x in st.loads if x.kind != "convection"]
    ld = add_convection(ctx, st, [body], h, T)
    ctx.engine.emit("changed", "loads")
    return Reply(f"{t.name}: convection h = {h:g} W/m²K to air at {T:g} °C on {len(ld.targets)} free faces "
                 f"(study {st.name})." + (f" This replaces the assumed cooling ({', '.join(over)})." if over else ""),
                 chips=[f"run thermal on {t.name}", "loads"],
                 data={"study": st.name, "h": h, "ambient_C": float(T), "faces": len(ld.targets)})


def _isnum(text) -> bool:
    try:
        float(text)
        return True
    except (TypeError, ValueError):
        return False


@setter("convection")
def _set_convection(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    if st is None or not _isnum(str(text).split()[0]):
        raise CommandError("Give the film coefficient as a number in W/m²K, for example 25.")
    h = float(str(text).split()[0])
    for x in st.loads:
        if x.kind == "convection":
            x.params["film"] = h
    return h


@setter("ambient temperature")
def _set_ambient(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    if st is None:
        raise CommandError(f"The study of {a.id} no longer exists.")
    T = ctx.quantity(text, "temperature", "c")
    for x in st.loads:
        if x.kind in ("convection", "radiation"):
            x.params["ambient"] = float(T)
    return float(T)


# ------------------------------------------------------------------------------------------------ list / remove
def _value_text(ctx, it) -> str:
    us, p = ctx.units, it.params
    k = it.kind
    if k in ("force", "remote_force"):
        return f"{p.get('magnitude', 0):g} N towards {R.direction_label(p.get('direction', [0, 0, 0]))}"
    if k == "pressure":
        return f"{p.get('magnitude', 0):g} {us.stress}"
    if k == "gravity":
        return f"{p.get('magnitude', 0) / us.accel_from_si:g} m/s² towards " \
               f"{R.direction_label(p.get('direction', [0, 0, -1]))}"
    if k == "temperature":
        return f"{p.get('value', 0):g} °C"
    if k == "heat_power":
        return f"{p.get('magnitude', 0):g} W"
    if k == "heat_generation":
        return f"{p.get('magnitude', 0):.4g} W/m³"
    if k == "convection":
        return f"h = {p.get('film', 0):g} W/m²K, air {p.get('ambient', 0):g} °C"
    if k == "velocity_inlet":
        return f"{p.get('magnitude', 0):g} m/s"
    if k == "moment":
        return f"{p.get('magnitude', 0):g} N·{us.length}"
    return ", ".join(f"{a}={b}" for a, b in p.items() if not isinstance(b, (list, dict)))[:40]


def loads_rows(ctx, studies=None) -> list:
    s = ctx.session
    rows = []
    for st in studies or ctx.project.studies:
        for it, role in [(c, "support" if c.kind in STRUCTURAL_SUPPORTS else "condition")
                         for c in st.constraints] + [(x, "load") for x in st.loads]:
            if it.suppressed:
                continue
            where = []
            for r in it.targets:
                b = s.bodies.get(r.body)
                where.append(f"{b.name if b is not None else r.body} {r.label().lower()}")
            w = ", ".join(where[:3]) + (f" +{len(where) - 3} more" if len(where) > 3 else "")
            rows.append([st.name, role, it.name or it.kind, it.kind.replace("_", " "), w or "whole study",
                         _value_text(ctx, it)])
    return rows


@command("loads", ["loads", "supports", "list loads"], "List every support, load and thermal condition, by study.",
         ["loads"], "Loads")
def cmd_loads(ctx, args, opts):
    rows = loads_rows(ctx)
    if not rows:
        return Reply("No supports or loads yet.", "info",
                     chips=["fix <component> face largest", "load <component> face tip force=<F> dir=-z"])
    return Reply(f"{len(rows)} support{'s' if len(rows) != 1 else ''} and load{'s' if len(rows) != 1 else ''}.",
                 "info", table=Table(["study", "role", "name", "kind", "where", "value"], rows, "Supports and loads"),
                 data={"rows": rows})


@command("remove", ["remove load {name}", "remove support {name}"], "Remove a load or a support by its name "
         "(see: loads).", ["remove load Force 1", "remove support Fixed support"], "Loads",
         aliases=["delete load {name}", "delete support {name}"])
def cmd_remove(ctx, args, opts):
    kind = ctx.line.split()[1].lower()
    name = args["name"].strip().strip("\"'").lower()
    p = ctx.project
    order = [p.study] + [st for st in p.studies if st.id != p.active_study]
    hits = []
    for st in order:
        pool = st.loads if kind == "load" else st.constraints
        for it in pool:
            if (it.name or it.kind).lower() == name or it.id.lower() == name:
                hits.append((st, it))
    if not hits:
        rows = loads_rows(ctx)
        have = sorted({r[2] for r in rows if (r[1] == "load") == (kind == "load")})
        raise CommandError(f"There is no {kind} called '{args['name']}'. "
                           + (f"There are: {', '.join(have)}." if have else f"There are no {kind}s."),
                           chips=["loads"])
    studies = {st.id for st, _ in hits}
    if len(studies) > 1:      # the same name in several studies: the active study first, else all are named
        act = [(st, it) for st, it in hits if st.id == p.active_study]
        hits = act or hits
    ctx.save_point(f"remove {kind}")
    for st, it in hits:
        if kind == "load":
            st.loads = [x for x in st.loads if x is not it]
        else:
            st.constraints = [x for x in st.constraints if x is not it]
    ctx.engine.emit("changed", "loads")
    return Reply(f"Removed {kind} '{hits[0][1].name}' from " + ", ".join(sorted({st.name for st, _ in hits})) + ".",
                 chips=["loads"], data={"removed": len(hits), "studies": sorted({st.name for st, _ in hits})})

