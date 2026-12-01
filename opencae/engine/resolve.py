"""Turning the words of a command into things of the project: components, studies, materials, faces, quantities.

Names are matched case-insensitively and fuzzily with the 1.0 console matcher (``opencae.ui.commands.grammar``:
exact, whole words, then ``difflib``), so "left fingr" finds "Left finger". Several equally good matches are never
guessed: the command stops with a question (``NeedInput``) whose choices are the complete commands. An unknown name
is an error that offers the closest names.
"""
from __future__ import annotations

import re
from typing import Optional

import numpy as np

from opencae.engine.core import CommandError, NeedInput, Target
from opencae.engine.services import STRUCTURAL_SUPPORTS, beam_axis
from opencae.ui.commands import grammar as G

ASSEMBLY_WORDS = set(G.ASSEMBLY_WORDS) | {"assembly", "all", "everything", "whole assembly", "all components",
                                          "all bodies", "the assembly"}
SELECTION_WORDS = {"selection", "selected", "the selection", "it", "them"}
ANALYSES = ("structural", "thermal", "modal", "fluid", "coupled", "motion", "kinematics", "all")
MATERIAL_ALIASES = {"aluminum": "aluminium", "alu": "aluminium", "al": "aluminium", "al6061": "aluminium 6061",
                    "6061": "aluminium 6061", "ti": "titanium", "ti64": "titanium", "ti6al4v": "titanium",
                    "carbon": "cfrp", "carbon fibre": "cfrp", "carbon fiber": "cfrp"}
VELOCITY_UNITS = {"m/s": 1.0, "mm/s": 1e-3, "cm/s": 1e-2, "km/h": 1 / 3.6, "kph": 1 / 3.6, "mph": 0.44704,
                  "m/min": 1 / 60.0, "mm/min": 1e-3 / 60.0, "ft/min": 0.00508, "sfm": 0.00508}
_NUM = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"


# ------------------------------------------------------------------------------------------------ pools
def component_targets(session) -> list:
    """Every analysis body of the project as a component target (flow-domain boxes are not components)."""
    p = session.project
    skip = {f.id for f in p.geometry.features if f.kind == "enclosure"}
    comp_of = {c.body_id: c for c in p.assembly.components}
    out = []
    for bid in session.regen.order:
        if bid in skip or bid.split("#")[0] in skip:
            continue
        b = session.bodies.get(bid)
        if b is None:
            continue
        c = comp_of.get(bid)
        rb = p.assembly.body_of_component(c.id) if c is not None else None
        out.append(Target("component", bid, (c.name if c is not None and c.name else b.name) or bid,
                          {"component": c.id if c is not None else "", "rigid_body": rb.id if rb is not None else "",
                           "grounded": bool(rb is not None and rb.grounded)}))
    return out


def study_targets(session) -> list:
    return [Target("study", s.id, s.name, {"analysis": s.analysis.analysis_type}) for s in session.project.studies]


def material_pool(session) -> list:
    """Project materials first, then the built-in libraries (deduplicated by id)."""
    from opencae.materials.database import database_materials
    from opencae.materials.library import drone_materials
    seen, out = set(), []
    for m in list(session.project.materials) + database_materials() + drone_materials():
        if m.id not in seen:
            seen.add(m.id)
            out.append(m)
    return out


def joint_targets(session) -> list:
    return [Target("joint", j.id, j.name or j.id, {"kind": j.kind}) for j in session.project.assembly.joints]


def motor_targets(session) -> list:
    return [Target("motor", m.id, m.name or m.id) for m in getattr(session.project.assembly, "motors", []) or []]


# ------------------------------------------------------------------------------------------------ names
def _ents(targets: list) -> list:
    return [G.Entity(t.name, t.kind, t.id, {"target": t}) for t in targets]


def _swap(line: str, old: str, new: str) -> str:
    """The command line with the unclear name replaced by a candidate (a complete command to click)."""
    if line and old:
        m = re.search(re.escape(old), line, flags=re.IGNORECASE)
        if m:
            return line[:m.start()] + new + line[m.end():]
    return new


def split_names(text: str) -> list:
    """"palm, left finger and right finger" -> ["palm", "left finger", "right finger"]"""
    parts = re.split(r"\s*,\s*|\s+and\s+|\s*&\s*|\s*\+\s*", text.strip())
    return [p for p in (x.strip() for x in parts) if p]


def resolve_one(text: str, targets: list, what: str = "component", line: str = "") -> Target:
    """One target by name; a question when several fit equally well, an error with the closest names when none does."""
    ents = _ents(targets)
    q = text.strip().strip("\"'")
    exact = [t for t in targets if t.name.lower() == q.lower() or t.id.lower() == q.lower()]
    if len(exact) == 1:
        return exact[0]
    res = G.resolve(q, ents)
    if res.entity is not None:
        return res.entity.data["target"]
    if res.ambiguous:
        names = [e.name for e in res.candidates]
        raise NeedInput(f"Which {what} did you mean by '{q}'? " + ", ".join(names) + ".",
                        [_swap(line, q, n) for n in names], missing=what)
    near = [e.name for e in G.nearest(q, ents, 4)]
    have = ", ".join(t.name for t in targets[:12]) or "none"
    raise CommandError(f"I cannot find '{q}': there is no {what} by that name. Available: {have}.",
                       chips=[_swap(line, q, n) for n in near])


def resolve_targets(session, text: str, kinds=("component", "assembly", "all"), line: str = "",
                    selection: Optional[list] = None) -> list:
    """See ``Ctx.resolve``."""
    q = " ".join(text.strip().strip("\"'").split())
    low = q.lower()
    comps = component_targets(session)
    wants_group = "assembly" in kinds or "all" in kinds
    if low in SELECTION_WORDS and "component" in kinds:
        chosen = [t for t in comps if t.id in (selection or [])]
        if not chosen:
            raise CommandError("Nothing is selected. Name a component, or select one first.",
                               chips=[f"select {t.name}" for t in comps[:4]])
        return chosen
    stem = ""
    try:
        from pathlib import Path as _P
        stem = _P(str(getattr(session, "path", "") or "")).stem
    except Exception:  # noqa: BLE001
        pass
    if wants_group and (low in ASSEMBLY_WORDS or (G.norm(low) and G.norm(low) in
                                                  (G.norm(session.project.name), G.norm(stem)))):
        if not comps:
            raise CommandError("The project has no components yet. Import geometry or open an example.",
                               chips=["examples"])
        return comps
    out: list = []
    for name in split_names(q) or [q]:
        pool: list = []
        if "component" in kinds:
            pool += comps
        if "study" in kinds:
            pool += study_targets(session)
        if "joint" in kinds:
            pool += joint_targets(session)
        if "motor" in kinds:
            pool += motor_targets(session)
        if not pool:
            what = " or ".join(k for k in kinds if k not in ("assembly", "all")) or "component"
            raise CommandError(f"The project has no {what} to name yet.", chips=["examples"])
        what = " or ".join(k for k in kinds if k not in ("assembly", "all")) or "component"
        t = resolve_one(name, pool, what, line)
        if t not in out:
            out.append(t)
    return out


def resolve_material(session, text: str, line: str = ""):
    """A material by name: the project's materials first, then the built-in libraries (added to the project when
    used). Returns the ``Material``."""
    q = text.strip().strip("\"'")
    low = " ".join(MATERIAL_ALIASES.get(w, w) for w in q.lower().split())
    low = MATERIAL_ALIASES.get(low, low)
    own = list(session.project.materials)
    pool = material_pool(session)
    by_id = next((m for m in pool if m.id.lower() == q.lower()), None)
    if by_id is not None:
        return by_id
    for mats in (own, pool):
        ents = [G.Entity(m.name, "material", m.id, {"m": m}) for m in mats]
        res = G.resolve(low, ents)
        if res.entity is not None:
            return res.entity.data["m"]
        if res.ambiguous:
            names = [e.name for e in res.candidates]
            raise NeedInput(f"Which material did you mean by '{q}'? " + "; ".join(names) + ".",
                            [_swap(line, q, f'"{n}"') for n in names], missing="material")
    ents = [G.Entity(m.name, "material", m.id) for m in pool]
    near = [e.name for e in G.nearest(low, ents, 4)]
    raise CommandError(f"There is no material called '{q}'. See them with: materials",
                       chips=[_swap(line, q, f'"{n}"') for n in near] + ["materials"])


def use_material(session, mat):
    """The material inside the project (library materials are copied in on first use)."""
    own = session.project.material_by_id(mat.id)
    if own is None:
        session.project.materials.append(mat)
        own = mat
    return own


# ------------------------------------------------------------------------------------------------ quantities
def quantity(text, dimension: str, default_unit: str) -> float:
    """"2mm", "0.6Nm", "30deg", "300rpm", "5 N", "80C", "1m/s" -> the number in ``default_unit``. A bare number is
    taken in ``default_unit``. A unit of another kind is an error."""
    t = str(text).strip()
    if dimension == "velocity":
        m = re.match(r"^(" + _NUM + r")\s*([A-Za-z/]*)$", t)
        if not m or (m.group(2) and m.group(2).lower() not in VELOCITY_UNITS):
            raise CommandError(f"'{t}' is not a speed. Write it like 1m/s, 250mm/s, 180m/min or 30km/h.")
        v = float(m.group(1)) * VELOCITY_UNITS[(m.group(2) or default_unit).lower()]
        return v / VELOCITY_UNITS[default_unit.lower()]
    q = G.parse_quantity(t)
    if q is None:
        raise CommandError(f"'{t}' is not a number with a unit. Write it like 2{default_unit}.")
    if not q.unit:
        return float(q.value)
    if q.dim != dimension:
        raise CommandError(f"'{t}' is a {q.dim}, but a {dimension} is needed here (for example 2{default_unit}).")
    if dimension == "temperature":
        du = G.norm_unit(default_unit)
        if q.unit == du:
            return float(q.value)
        return float(q.value - 273.15) if q.unit == "k" else float(q.value + 273.15)
    try:
        return float(q.to(G.norm_unit(default_unit)))
    except ValueError as exc:
        raise CommandError(str(exc))


def direction(text: str) -> list:
    """"-y", "+x", "z", "down", "0,0,-1" or "1 0 0" -> a unit vector [x, y, z]."""
    t = str(text).strip().lower()
    words = {"down": "-z", "up": "+z"}
    t = words.get(t, t)
    m = re.match(r"^([+-]?)([xyz])$", t)
    if m:
        v = [0.0, 0.0, 0.0]
        v["xyz".index(m.group(2))] = -1.0 if m.group(1) == "-" else 1.0
        return v
    parts = [x for x in re.split(r"[,\s;]+", t.strip("()[]")) if x]
    try:
        v = np.array([float(x) for x in parts], float)
    except ValueError:
        v = np.zeros(0)
    if len(v) != 3 or np.linalg.norm(v) < 1e-12:
        raise CommandError(f"'{text}' is not a direction. Use +x, -x, +y, -y, +z, -z or a vector like 0,0,-1.")
    return (v / np.linalg.norm(v)).tolist()


def direction_label(v) -> str:
    v = np.asarray(v, float)
    k = int(np.argmax(np.abs(v)))
    if abs(abs(v[k]) - 1.0) < 1e-9:
        return ("+" if v[k] > 0 else "-") + "xyz"[k]
    return "(" + ", ".join(f"{x:.3g}" for x in v) + ")"


# ------------------------------------------------------------------------------------------------ faces
FACE_HELP = ("a face number (see: faces of <component>), largest, smallest, top, bottom, +x, -x, +y, -y, +z, -z, "
             "tip, base, or near(x,y,z,r): every face whose centre is within r of the point (model units)")
_SIDES = {"top": "+z", "bottom": "-z", "up": "+z", "down": "-z", "left": "-x", "right": "+x", "front": "-y",
          "back": "+y"}


def _planar(body) -> list:
    return [f for f in body.faces if f.normal is not None]


def _outer_face(body, axis: int, sign: float):
    """The flat face looking along ``sign`` x axis that lies farthest out (largest area among equals)."""
    cands = [f for f in _planar(body) if sign * float(np.asarray(f.normal)[axis]) > 0.99]
    if not cands:
        return None
    far = max(sign * float(f.centroid[axis]) for f in cands)
    tol = 1e-6 * max(body.size, 1e-9)
    best = [f for f in cands if sign * float(f.centroid[axis]) >= far - tol]
    return max(best, key=lambda f: (f.area, -f.index))


def tip_face(session, body, study=None, base: bool = False):
    """The end face along the longest direction of the part that is farthest from where the part is held: from its
    supports in ``study`` when it has some, else from the other components (the rest of the assembly), else the
    + end. ``base`` gives the opposite end. Returns (face, why)."""
    ax = beam_axis(body)
    ends = [f for f in (_outer_face(body, ax, -1.0), _outer_face(body, ax, 1.0)) if f is not None]
    if len(ends) < 2:
        raise CommandError(f"{body.name} has no flat end faces along its length, so 'tip' is not defined. "
                           f"Give a face number instead.", chips=[f"faces of {body.name}"])
    ref, why = None, ""
    if study is not None:
        pts = []
        for c in study.constraints:
            if c.suppressed or c.kind not in STRUCTURAL_SUPPORTS:
                continue
            for r in c.targets:
                if r.body == body.id and r.kind == "face" and 0 <= r.index < len(body.faces):
                    pts.append(np.asarray(body.faces[r.index].centroid, float))
        if pts:
            ref, why = np.mean(pts, axis=0), "the end farthest from its support"
    if ref is None:
        skip = {f.id for f in session.project.geometry.features if f.kind == "enclosure"}
        others = [b for b in session.bodies.values() if b.id != body.id and b.id not in skip]
        if others:
            ref = np.mean([(np.asarray(b.bbox[0]) + np.asarray(b.bbox[1])) / 2.0 for b in others], axis=0)
            why = "the end farthest from the other components"
    if ref is None:
        far, near = ends[1], ends[0]
        why = "the + end of its longest direction"
    else:
        d = [abs(float(f.centroid[ax]) - float(ref[ax])) for f in ends]
        far, near = (ends[0], ends[1]) if d[0] > d[1] else (ends[1], ends[0])
    return (near, why.replace("farthest from", "nearest to").replace("+ end", "- end")) if base else (far, why)


def resolve_faces(session, body, spec: str, study=None) -> tuple:
    """Faces of ``body`` named by ``spec`` -> ([face indices], note). ``spec``: see ``FACE_HELP``; several numbers
    may be given as "1,3"."""
    s = str(spec).strip().lower().replace("face", "").strip()
    s = _SIDES.get(s, s)
    n_faces = len(body.faces)
    if not n_faces:
        raise CommandError(f"{body.name} has no faces to pick (it is not an exact solid).")
    if re.match(r"^\d+(\s*[,\s]\s*\d+)*$", s):
        idx = [int(x) - 1 for x in re.split(r"[,\s]+", s) if x]
        bad = [i + 1 for i in idx if not 0 <= i < n_faces]
        if bad:
            raise CommandError(f"{body.name} has faces 1 to {n_faces}; there is no face {bad[0]}.",
                               chips=[f"faces of {body.name}"])
        return idx, ""
    if s in ("largest", "biggest", "smallest"):
        flat = _planar(body)
        if not flat:
            raise CommandError(f"{body.name} has no flat faces. Give a face number instead.",
                               chips=[f"faces of {body.name}"])
        big = s != "smallest"
        key = max(f.area for f in flat) if big else min(f.area for f in flat)
        ties = [f for f in flat if abs(f.area - key) <= 1e-6 * max(key, 1e-12)]
        note = ""
        if len(ties) > 1:
            note = (f"{len(ties)} flat faces of {body.name} share the {'largest' if big else 'smallest'} area "
                    f"(faces {', '.join(str(f.index + 1) for f in ties)}); face {ties[0].index + 1} was used")
        return [ties[0].index], note
    m = re.match(r"^([+-]?)([xyz])$", s)
    if m:
        sign = -1.0 if m.group(1) == "-" else 1.0
        f = _outer_face(body, "xyz".index(m.group(2)), sign)
        if f is None:
            raise CommandError(f"{body.name} has no flat face looking towards {s}.",
                               chips=[f"faces of {body.name}"])
        return [f.index], ""
    m = re.match(r"^near\s*\(?\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*(?:,\s*([0-9.eE]+))?\s*\)?$", s)
    if m:
        pt = np.array([float(m.group(i)) for i in (1, 2, 3)])
        r = float(m.group(4)) if m.group(4) else 0.1 * max(body.size, 1e-9)
        idx = [f.index for f in body.faces
               if f.centroid is not None and np.linalg.norm(np.asarray(f.centroid, float) - pt) <= r]
        if not idx:
            raise CommandError(f"No face of {body.name} has its centre within {r:g} of ({', '.join(m.group(i) for i in (1, 2, 3))}). "
                               "Give a larger radius: near(x,y,z,r).", chips=[f"faces of {body.name}"])
        area = sum(float(body.faces[i].area) for i in idx)
        return idx, f"{len(idx)} faces of {body.name} within {r:g} of the point ({area:.4g} area in total)"
    if s in ("tip", "end", "free end", "base", "root"):
        f, why = tip_face(session, body, study, base=s in ("base", "root"))
        return [f.index], f"'{s}' of {body.name} = face {f.index + 1} ({why})"
    raise CommandError(f"'{spec}' does not name a face. Use {FACE_HELP}.", chips=[f"faces of {body.name}"])


def face_label(body, index: int, units) -> str:
    f = body.faces[index]
    if f.normal is not None:
        n = np.asarray(f.normal)
        ax = int(np.argmax(np.abs(n)))
        side = f"{'+' if n[ax] > 0 else '-'}{'xyz'[ax]} side" if abs(n[ax]) > 0.99 else "flat, inclined"
    else:
        side = f.surface_type
    return f"face {index + 1} ({side}, {f.area:.4g} {units.length}²)"
