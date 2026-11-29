"""The gripper as a planar linkage, built from the session's CAD parts and the user's grasp settings.

Settings (``grasp.json`` in the project data folder) hold what the user told us; everything else is found in the
CAD and returned with the reason, or assumed and labelled:

    pins: [{name, a, b, at}]      added by hand (at: [x, y, z] project units)
    removed_pins: [name]          detected pins to ignore
    welds: [[a, b]]               part a is rigidly fixed to part b
    ground: [part]                parts fixed to the world (default: grounded in the assembly, else assumed)
    input: pin name               driven pin (default: assumed, the shortest link on the ground)
    finger, thumb: [part]         the two jaws (default: the roller's carrier / a part named thumb)
    points: {name: {body, at}}    extra points to follow
    object, scoop, finger_drive, roller_drive: see statics / drive
"""
from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Optional

import numpy as np

from . import linkage as L
from . import pins as PN

JAW_WORDS = ("thumb", "jaw", "palm", "fixed finger", "anvil")
ROLLER_WORDS = ("roller", "wheel", "belt", "drum")


# ------------------------------------------------------------------------------------------------ settings
def settings_path(data_dir) -> Path:
    return Path(data_dir) / "grasp.json"


def load_settings(data_dir) -> dict:
    p = settings_path(data_dir)
    if p.exists():
        try:
            return json.loads(p.read_text())
        except (OSError, ValueError):
            return {}
    return {}


def save_settings(data_dir, cfg: dict) -> None:
    p = settings_path(data_dir)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(cfg, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))


# ------------------------------------------------------------------------------------------------ geometry access
def part_shapes(session, project) -> tuple:
    """Placed OCP shapes and names of the solid parts: {body_id: shape}, {body_id: name}."""
    shapes, names = {}, {}
    asm = getattr(project, "assembly", None)
    for bid, b in session.bodies.items():
        if getattr(b, "kind", "solid") != "solid" or b.shape is None:
            continue
        shp = b.shape
        if asm is not None:
            comp = next((c for c in asm.components if c.body_id == bid), None)
            if comp is not None:
                from opencae.assembly.motors import _placed_shape
                shp = _placed_shape(session, comp) or shp
        shapes[bid] = shp
        names[bid] = project.geometry.body_names.get(bid, b.name) if hasattr(project, "geometry") else b.name
    return shapes, names


def model_size(shapes: dict) -> float:
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    bb = Bnd_Box()
    for s in shapes.values():
        BRepBndLib.Add_s(s, bb)
    a, b = bb.CornerMin(), bb.CornerMax()
    x0, y0, z0, x1, y1, z1 = a.X(), a.Y(), a.Z(), b.X(), b.Y(), b.Z()
    return float(math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2 + (z1 - z0) ** 2))


def _volume(shape) -> float:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return abs(g.Mass())


def _centre(shape) -> np.ndarray:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    c = g.CentreOfMass()
    return np.array([c.X(), c.Y(), c.Z()])


def find_by_name(names: dict, text: str) -> list:
    t = text.strip().lower()
    exact = [b for b, n in names.items() if n.lower() == t]
    if exact:
        return exact
    return [b for b, n in names.items() if t in n.lower()]


class _UF:
    def __init__(self, items):
        self.p = {i: i for i in items}

    def find(self, x):
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


# ------------------------------------------------------------------------------------------------ build
def build(session, project, cfg: dict, grounded_parts: Optional[list] = None) -> dict:
    """Find the linkage. Returns a dict with the Mechanism (bodies = groups of welded parts), the plane, the input
    pin, rollers, jaws and the notes/assumptions that explain every choice."""
    shapes, names = part_shapes(session, project)
    if len(shapes) < 2:
        raise ValueError("a gripper needs at least two parts; import the gripper's STEP file first")
    size = model_size(shapes)
    tol = max(1e-3 * size, 1e-6)
    notes, assumed = [], []
    removed = set(cfg.get("removed_pins", []))
    det = PN.find_pins(shapes, names, tol)
    pins = []
    for k, p in enumerate(det):
        nm = f"{names[p['a']]}-{names[p['b']]}"
        if any(q["name"] == nm for q in pins):
            nm += f" {k + 1}"
        if nm in removed:
            continue
        pins.append(dict(p, name=nm, source="found"))
    for p in cfg.get("pins", []):
        a = find_by_name(names, p["a"])
        b = find_by_name(names, p["b"])
        if not a or not b:
            notes.append(f"pin {p['name']}: part not found ({p['a']} / {p['b']})")
            continue
        pins.append({"a": a[0], "b": b[0], "point": np.asarray(p["at"], float), "axis": None,
                     "radius": None, "name": p["name"], "why": "added by hand", "source": "user"})
    if not pins:
        raise ValueError("no pins found: the parts have no coaxial holes or bosses. Add them by hand: "
                         "add pin between <part> and <part> at x,y,z")
    axes = [p["axis"] for p in pins if p["axis"] is not None]
    n = np.mean([a if a @ axes[0] >= 0 else -a for a in axes], axis=0) if axes else np.array([0.0, 0.0, 1.0])
    n = n / np.linalg.norm(n)
    off_plane = [p["name"] for p in pins if p["axis"] is not None and abs(float(p["axis"] @ n)) < 0.999]
    if off_plane:
        notes.append("pins not parallel to the others are ignored by the planar analysis: " + ", ".join(off_plane))
        pins = [p for p in pins if p["name"] not in off_plane]
    e1, e2 = PN.plane_basis(n)
    to2 = lambda P: np.array([float(np.dot(P, e1)), float(np.dot(P, e2))])   # noqa: E731

    # welds: by hand, then parts that have no pin and touch another part
    uf = _UF(shapes)
    for a_t, b_t in cfg.get("welds", []):
        a, b = find_by_name(names, a_t), find_by_name(names, b_t)
        if a and b:
            uf.union(b[0], a[0])
            notes.append(f"{names[a[0]]} is fixed to {names[b[0]]} (set by hand)")
    pinned = {p["a"] for p in pins} | {p["b"] for p in pins}
    for bid in shapes:
        if bid in pinned or any(uf.find(bid) == uf.find(o) for o in shapes if o != bid and o in pinned):
            continue
        best = None
        for o in shapes:
            if o == bid:
                continue
            d = PN.touching(shapes, bid, o, tol)
            if d is not None and (best is None or (o in pinned, -d) > (best[0] in pinned, -best[1])):
                best = (o, d)
        if best is not None:
            uf.union(best[0], bid)
            assumed.append(f"{names[bid]} has no pin and touches {names[best[0]]}: fixed to it")
        else:
            notes.append(f"{names[bid]} has no pin and touches nothing: left out")

    # spinners: a part held by exactly one pin and nothing else (roller, wheel)
    count = {}
    for p in pins:
        for b in (p["a"], p["b"]):
            count[b] = count.get(b, 0) + 1
    groups = {}
    for bid in shapes:
        groups.setdefault(uf.find(bid), []).append(bid)
    spinners = []
    for g, members in groups.items():
        npins = sum(count.get(m, 0) for m in members)
        if npins == 1 and len(members) == 1:
            p = next(q for q in pins if g in (q["a"], q["b"]))
            other = p["b"] if p["a"] == g else p["a"]
            radius = max((c["radius"] for c in PN.cylinders(shapes[g])), default=None)
            spinners.append({"part": g, "carrier": uf.find(other), "pin": p["name"], "centre": to2(p["point"]),
                             "radius": radius, "name": names[g]})
    spin_ids = {s["part"] for s in spinners}
    if spinners:
        notes.append("free to spin on one pin (rollers or wheels, followed but not part of the loop): "
                     + ", ".join(f"{s['name']} (radius {s['radius']:.4g})" if s["radius"] else s["name"]
                                 for s in spinners))

    gname = {g: " + ".join(names[m] for m in sorted(mem, key=lambda m: -_volume(shapes[m])))
             for g, mem in groups.items()}
    live = {g: mem for g, mem in groups.items() if g not in spin_ids and any(m in pinned for m in mem)}

    # ground
    ground = set()
    for t in cfg.get("ground", []) or []:
        for b in find_by_name(names, t):
            ground.add(uf.find(b))
    if not ground and grounded_parts:
        for b in grounded_parts:
            if b in shapes:
                ground.add(uf.find(b))
        if ground:
            notes.append("ground: " + ", ".join(gname[g] for g in ground) + " (grounded in the assembly)")
    if not ground:
        g = max(live, key=lambda g: sum(_volume(shapes[m]) for m in live[g]))
        ground.add(g)
        assumed.append(f"ground (fixed to the world): {gname[g]}, the largest pinned part (set it: grasp ground "
                       "<part>)")

    lpins = []
    for p in pins:
        a, b = uf.find(p["a"]), uf.find(p["b"])
        if a in spin_ids or b in spin_ids:
            continue
        if a == b:
            notes.append(f"pin {p['name']} joins parts that are fixed together: ignored")
            continue
        lpins.append(L.Pin(p["name"], a, b, to2(p["point"])))
    if not lpins:
        raise ValueError("no pins between moving parts were found")
    centres = {g: to2(np.mean([_centre(shapes[m]) for m in mem], axis=0)) for g, mem in live.items()}
    mech = L.Mechanism({g: gname[g] for g in live}, ground, lpins, centres)

    # input pin
    inp = cfg.get("input")
    if inp and not any(p.name == inp for p in lpins):
        cand = [p.name for p in lpins if inp.lower() in p.name.lower()]
        inp = cand[0] if cand else None
        if inp is None:
            notes.append(f"input pin '{cfg.get('input')}' not found")
    if not inp:
        gp = [p for p in lpins if (p.a in ground) != (p.b in ground)]
        if not gp:
            raise ValueError("no pin connects a moving part to the ground; set the ground: grasp ground <part>")

        def span(p):
            mov = p.b if p.a in ground else p.a
            others = [q.p for q in lpins if mov in (q.a, q.b) and q is not p]
            return min((float(np.linalg.norm(o - p.p)) for o in others), default=math.inf)
        pick = min(gp, key=span)
        inp = pick.name
        assumed.append(f"input (driven) pin: {inp}, the shortest link on the ground (a crank); set it: grasp input "
                       "<pin>")
    # jaws
    finger = None
    if cfg.get("finger"):
        f = find_by_name(names, cfg["finger"])
        finger = uf.find(f[0]) if f else None
    if finger is None and spinners:
        finger = spinners[0]["carrier"]
        notes.append(f"finger: {gname[finger]} (it carries {spinners[0]['name']})")
    thumb_parts = []
    if cfg.get("thumb"):
        thumb_parts = find_by_name(names, cfg["thumb"])
    if not thumb_parts:
        thumb_parts = [b for b, nm in names.items() if any(w in nm.lower() for w in JAW_WORDS)]
        if thumb_parts:
            notes.append("thumb (opposing jaw): " + ", ".join(names[b] for b in thumb_parts) + " (by name)")
    return {"mech": mech, "input": inp, "plane": {"normal": n, "e1": e1, "e2": e2}, "pins": pins,
            "spinners": spinners, "groups": groups, "group_names": gname, "finger": finger,
            "thumb_parts": thumb_parts, "uf": uf, "shapes": shapes, "names": names, "size": size, "tol": tol,
            "notes": notes, "assumed": assumed, "to2": to2}


# ------------------------------------------------------------------------------------------------ transforms
def pose_trsf(model: dict, group: str, z: np.ndarray, solver: L.Solver):
    """gp_Trsf that moves a group's parts from the CAD pose to the pose in state z."""
    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
    e1, e2, n = model["plane"]["e1"], model["plane"]["e2"], model["plane"]["normal"]
    tr = gp_Trsf()
    if group not in solver.idx:
        return tr
    i = 3 * solver.idx[group]
    dx, dy, th = z[i:i + 3]
    c2 = model["mech"].centres[group]
    c3 = c2[0] * e1 + c2[1] * e2
    rot = gp_Trsf()
    rot.SetRotation(gp_Ax1(gp_Pnt(*c3), gp_Dir(*n)), float(th))
    d3 = dx * e1 + dy * e2
    mv = gp_Trsf()
    mv.SetTranslation(gp_Vec(*d3))
    return mv.Multiplied(rot)


def moved(shape, trsf):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    return BRepBuilderAPI_Transform(shape, trsf, True).Shape()


def jaw_gap(model: dict, solver: L.Solver, z: np.ndarray) -> Optional[dict]:
    """Closest distance between the finger side (finger group + its rollers) and the thumb parts in state z, with
    the closing direction (unit, in the plane, from finger to thumb) and the finger-side point."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    f = model["finger"]
    if f is None or not model["thumb_parts"]:
        return None
    uf = model["uf"]
    tr = pose_trsf(model, f, z, solver)
    fparts = [m for m in model["groups"][f]] + [s["part"] for s in model["spinners"] if s["carrier"] == f]
    best = None
    for tp in model["thumb_parts"]:
        ttr = pose_trsf(model, uf.find(tp), z, solver)
        ts = moved(model["shapes"][tp], ttr)
        for fp in fparts:
            d = BRepExtrema_DistShapeShape(moved(model["shapes"][fp], tr), ts)
            if not d.IsDone():
                continue
            if best is None or d.Value() < best[0]:
                p1, p2 = d.PointOnShape1(1), d.PointOnShape2(1)
                best = (float(d.Value()), np.array([p1.X(), p1.Y(), p1.Z()]), np.array([p2.X(), p2.Y(), p2.Z()]))
    if best is None:
        return None
    to2 = model["to2"]
    a, b = to2(best[1]), to2(best[2])
    v = b - a
    nv = float(np.linalg.norm(v))
    return {"gap": best[0], "finger_point": a, "thumb_point": b, "direction": v / nv if nv > 0 else None}


def outlines(model: dict, deflection: float) -> dict:
    """2-D triangles of every part (projected tessellation) for drawings: part id -> (n, 3, 2)."""
    from opencae.geometry.occ_kernel import tessellate
    to2 = model["to2"]
    out = {}
    for bid, shp in model["shapes"].items():
        t = tessellate(shp, deflection)
        P = np.array([to2(p) for p in t.points]) if len(t.points) else np.zeros((0, 2))
        out[bid] = P[t.triangles] if len(t.triangles) else np.zeros((0, 3, 2))
    return out
