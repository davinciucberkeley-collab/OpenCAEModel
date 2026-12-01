"""GUI-free helpers shared by the 2.0 command engine and the 1.0 console (``opencae.ui.commands.actions``).

Moved here from ``actions.py`` so the headless engine and the Qt console use one implementation: geometry
parameters people name ("finger thickness"), readable face choices, the key numbers of a result, finding the study of
a component, and what a study still lacks before it can run. No Qt imports.
"""
from __future__ import annotations

import copy
import logging
import re
from typing import Optional

import numpy as np

from opencae.ui.commands.grammar import Entity   # Qt-free grammar module (names, quantities)

log = logging.getLogger("opencae.engine")

SIDE_WORDS = {"left", "right", "front", "back", "rear", "upper", "lower", "top", "bottom", "inner", "outer", "fl",
              "fr", "rl", "rr", "first", "second", "third", "fourth"}
STRUCTURAL_SUPPORTS = ("fixed", "displacement", "symmetry")
HEAT_INPUTS = ("heat_flux", "heat_power", "heat_generation")
HEAT_SINKS = ("convection", "radiation", "convection_field")


def strip_side(name: str) -> str:
    toks = [t for t in re.split(r"[\s_\-]+", name.lower()) if t and t not in SIDE_WORDS and not t.isdigit()]
    return " ".join(toks)


# ------------------------------------------------------------------------------------------------ parameters
def discover_parameters(session) -> list:
    """The geometry parameters a user would vary, named like people say them ("finger thickness").

    Boxes get thickness (smallest side), width and length (largest); cylinders radius and height. Parts that differ
    only by a side or a number (Left / Right finger, Rotor 1..4) also appear as one group parameter that changes all
    of them together ("finger thickness"). Changing a thickness or width keeps the part centred; a length grows from
    its start edge.
    """
    p = session.project
    us = session.units
    ents: list = []
    rows: list = []                        # (feature, key, label, centred)
    names = p.geometry.body_names
    for f in p.geometry.features:
        if f.suppressed or not f.name:
            continue
        pr = f.params
        if f.kind == "primitive":
            shape = pr.get("shape")
            if shape == "box" and all(k in pr for k in ("dx", "dy", "dz")):
                dims = sorted((("dx", float(pr["dx"])), ("dy", float(pr["dy"])), ("dz", float(pr["dz"]))),
                              key=lambda kv: (kv[1], kv[0]))
                labels = {dims[0][0]: "thickness", dims[1][0]: "width", dims[2][0]: "length"}
                for k, lab in labels.items():
                    rows.append((f, k, lab, lab in ("thickness", "width")))
            elif shape in ("cylinder", "cone", "sphere"):
                if "radius" in pr:
                    rows.append((f, "radius", "radius", False))
                if "height" in pr:
                    thin = float(pr["height"]) < 0.3 * float(pr.get("radius", 1e9))
                    rows.append((f, "height", "thickness" if thin else "height", False))
            elif shape == "cantilever_beam":
                for k, lab in (("length", "length"), ("width", "width"), ("height", "height")):
                    if k in pr:
                        rows.append((f, k, lab, False))
            elif shape in ("plate", "beam"):
                for k, v in pr.items():
                    if isinstance(v, (int, float)) and k not in ("position",):
                        rows.append((f, k, k.replace("_", " "), False))
        elif f.kind in ("fillet", "chamfer") and ("radius" in pr or "distance" in pr):
            k = "radius" if "radius" in pr else "distance"
            rows.append((f, k, k, False))
        elif f.kind == "extrude" and "distance" in pr:
            rows.append((f, "distance", "distance", False))
    by_group: dict = {}
    fname_of = {f.id: (names.get(f.id) or f.name) for f in p.geometry.features}
    for f, key, lab, centred in rows:
        member = {"feature": f.id, "key": key, "centred": centred, "shape": f.params.get("shape", f.kind)}
        ents.append(Entity(f"{fname_of[f.id]} {lab}", "parameter", f"{f.id}:{key}",
                           {"unit": us.length, "value": float(f.params[key]), "members": [member],
                            "feature": f.id, "label": lab, "group": False}))
        base = strip_side(fname_of[f.id])
        if base:
            by_group.setdefault((base, lab, member["shape"]), []).append((f, key, member))
    for (base, lab, _shape), items in by_group.items():
        if len(items) < 2:
            continue
        vals = [float(f.params[k]) for f, k, _ in items]
        ents.append(Entity(f"{base} {lab}", "parameter", f"group:{base}:{lab}",
                           {"unit": us.length, "value": vals[0], "members": [m for _, _, m in items],
                            "feature": items[0][0].id, "label": lab, "group": True,
                            "same": max(vals) - min(vals) < 1e-9}))
    return ents


def set_parameter(session, ent: Entity, value: float) -> None:
    """Apply ``value`` to the parameter (every member of a group) and regenerate the geometry."""
    feats = {f.id: f for f in session.project.geometry.features}
    for m in ent.data["members"]:
        f = feats[m["feature"]]
        old = float(f.params[m["key"]])
        f.params[m["key"]] = float(value)
        if m.get("centred") and m.get("shape") == "box" and isinstance(f.params.get("position"), list):
            ax = {"dx": 0, "dy": 1, "dz": 2}[m["key"]]
            pos = list(f.params["position"])
            pos[ax] = float(pos[ax]) - (float(value) - old) / 2.0
            f.params["position"] = pos
    session.regenerate()


def snapshot_parameter(session, ent: Entity) -> list:
    feats = {f.id: f for f in session.project.geometry.features}
    return [(m["feature"], copy.deepcopy(feats[m["feature"]].params)) for m in ent.data["members"]]


def restore_parameter(session, snap: list) -> None:
    feats = {f.id: f for f in session.project.geometry.features}
    for fid, params in snap:
        if fid in feats:
            feats[fid].params = copy.deepcopy(params)
    session.regenerate()


def rebind_references(session, study) -> int:
    """After a parameter changed the geometry, point the study's face references at the same faces again.

    A reference stores a signature (area, centroid, normal) that no longer matches once a dimension changed. A face
    keeps its index when only a dimension changes, so the reference is renewed when the face at that index still has
    the same type and orientation. Anything else stays broken (and is reported by the validation, never guessed).
    """
    from opencae.geometry.references import make_ref
    n = 0
    for it in list(study.constraints) + list(study.loads):
        for r in it.targets:
            b = session.bodies.get(r.body)
            if b is None or r.kind != "face" or not (0 <= r.index < len(b.faces)):
                continue
            f, sig = b.faces[r.index], r.signature or {}
            if f.surface_type != sig.get("type") or (f.normal is None) != (sig.get("normal") is None):
                continue
            if f.normal is not None and float(np.dot(f.normal, sig["normal"])) < 1 - 1e-6:
                continue
            r.signature = make_ref(b, "face", r.index).signature
            n += 1
    return n


# ------------------------------------------------------------------------------------------------ results
def metrics_of(session) -> dict:
    """Key results of the active study's current results: {name: (value, unit)}; empty when there are none."""
    rs = session.results
    if rs is None:
        return {}
    us = session.units
    kind = getattr(rs, "kind", "structural")
    out: dict = {}
    try:
        if kind == "modal":
            fr = rs.summary().get("frequencies_hz") or []
            if len(fr):
                out["First natural frequency"] = (float(fr[0]), "Hz")
        elif kind == "thermal":
            t = rs.quantity("T")
            out["Max temperature"] = (float(t.max()), "°C")
            out["Min temperature"] = (float(t.min()), "°C")
        elif kind == "structural":
            sm = rs.summary()
            out["Max displacement"] = (float(sm["max_displacement"]), us.length)
            if "max_von_mises_nodal" in sm:
                out["Max von Mises stress"] = (float(sm["max_von_mises_nodal"]), us.stress)
    except Exception:  # noqa: BLE001 - a missing number is reported as missing, never invented
        log.exception("could not read the key results")
    return out


# ------------------------------------------------------------------------------------------------ faces
def face_options(body, units) -> list:
    """Axis-aligned planar faces as readable choices: (index, '-Y side, face 3 (area 40 mm²)', axis, sign, area)."""
    opts = []
    for f in body.faces:
        if f.normal is None:
            continue
        n = np.asarray(f.normal)
        ax = int(np.argmax(np.abs(n)))
        if abs(n[ax]) < 0.99:
            continue
        sign = "+" if n[ax] > 0 else "-"
        opts.append((f.index, f"{sign}{'XYZ'[ax]} side, face {f.index + 1} (area {f.area:.4g} {units.length}²)",
                     ax, sign, float(f.area)))
    return opts


def beam_axis(body) -> int:
    """Index (0, 1, 2) of the longest bounding-box direction of a body."""
    ext = np.asarray(body.bbox[1]) - np.asarray(body.bbox[0])
    return int(np.argmax(ext))


# ------------------------------------------------------------------------------------------------ studies
def find_study(project, atype: str, ids: list):
    """The study of analysis type ``atype`` on exactly these bodies (the active one first), or None."""
    cands = [st for st in project.studies if st.analysis.analysis_type == atype and
             sorted(st.analysis_body_ids()) == sorted(ids)]
    cur = next((st for st in cands if st.id == project.active_study), None)
    return cur or (cands[0] if cands else None)


def carry_material(project, st, ids: list) -> None:
    """A new study keeps the material the part already has in another study."""
    for bid in ids:
        if any(a.body == bid for a in st.assignments):
            continue
        for other in project.studies:
            a = next((x for x in other.assignments if x.body == bid), None)
            if a is not None:
                project.assign_material(bid, a.material, st)
                break


def missing_inputs(project, study, analysis: str, ids: list) -> list:
    """What a study still lacks before it can run: any of "material", "support", "load", "thermal"."""
    out: list = []
    if analysis != "fluid" and any(project.material_for_body(b, study) is None for b in ids):
        out.append("material")
    cons = [x for x in study.constraints if not x.suppressed]
    loads = [x for x in study.loads if not x.suppressed]
    if analysis == "structural":
        if not any(x.kind in STRUCTURAL_SUPPORTS for x in cons):
            out.append("support")
        if not loads:
            out.append("load")
    elif analysis == "thermal":
        temps = [x for x in cons if x.kind == "temperature"]
        heat = [x for x in loads if x.kind in HEAT_INPUTS]
        sink = [x for x in loads if x.kind in HEAT_SINKS]
        if (not temps and not sink) or (not heat and len(temps) < 2):
            out.append("thermal")
    return out
