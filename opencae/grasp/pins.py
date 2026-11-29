"""Find a planar linkage in the CAD: pins (coaxial holes/bosses in two parts), welds (parts with no pin that touch
another part) and free spinners (rollers or wheels held by a single pin).

Pin rule: two cylindrical faces of different parts are one pin when their axes are parallel (within 0.5 deg), the
axis lines are within ``tol`` of each other, the radii agree within 25 % (a pin in a hole with clearance) and their
extents along the axis overlap or touch (stacked links). Every pin and weld is listed with the evidence, so a wrong
guess is visible and can be overridden (``add pin``, ``remove pin``, ``weld``).
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np


def cylinders(shape) -> list:
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box
    from opencae.geometry.occ_kernel import faces_of
    out = []
    for f in faces_of(shape):
        s = BRepAdaptor_Surface(f)
        if s.GetType() != GeomAbs_Cylinder:
            continue
        cyl = s.Cylinder()
        ax = cyl.Axis()
        o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
        d = d / np.linalg.norm(d)
        # canonical sign
        k = int(np.argmax(np.abs(d)))
        if d[k] < 0:
            d = -d
        bb = Bnd_Box()
        BRepBndLib.Add_s(f, bb)
        c0, c1 = bb.CornerMin(), bb.CornerMax()
        x0, y0, z0, x1, y1, z1 = c0.X(), c0.Y(), c0.Z(), c1.X(), c1.Y(), c1.Z()
        corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
        t = (corners - o) @ d
        # the face's extent along the axis: the bbox of a cylinder face is tight along its axis when the axis is
        # aligned with a coordinate axis; otherwise this is a slight overestimate (fine for the overlap test)
        lo, hi = float(t.min()), float(t.max())
        o_line = o + d * 0.0
        out.append({"origin": o_line, "axis": d, "radius": float(cyl.Radius()), "lo": lo, "hi": hi,
                    "face": f})
    return out


def _line_distance(o1, d1, o2) -> float:
    w = o2 - o1
    return float(np.linalg.norm(w - np.dot(w, d1) * d1))


def find_pins(shapes: dict, names: dict, tol: float) -> list:
    """shapes: body id -> OCP shape (placed). Returns [{a, b, point(3), axis(3), radius, why}] with one entry per
    distinct pin axis per pair of bodies."""
    cyl = {bid: cylinders(s) for bid, s in shapes.items()}
    ids = list(shapes)
    pins = []
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            found = []
            for ca in cyl[a]:
                for cb in cyl[b]:
                    if abs(abs(float(np.dot(ca["axis"], cb["axis"]))) - 1.0) > 1 - math.cos(math.radians(0.5)):
                        continue
                    if _line_distance(ca["origin"], ca["axis"], cb["origin"]) > tol:
                        continue
                    r1, r2 = ca["radius"], cb["radius"]
                    if abs(r1 - r2) > 0.25 * max(r1, r2) + tol:
                        continue
                    d = ca["axis"]
                    # axial extents in a common parameter along d from ca's origin
                    sb = float(np.dot(cb["origin"] - ca["origin"], d)) * (1 if np.dot(cb["axis"], d) > 0 else 1)
                    lo_b, hi_b = cb["lo"] + sb, cb["hi"] + sb
                    if min(ca["hi"], hi_b) - max(ca["lo"], lo_b) < -tol:
                        continue
                    found.append((ca, cb))
            # one pin per distinct axis line
            axes = []
            for ca, cb in sorted(found, key=lambda f: min(f[0]["radius"], f[1]["radius"])):
                if any(_line_distance(o, d, ca["origin"]) <= tol for o, d, _ in axes):
                    continue
                zmid = 0.5 * (max(ca["lo"], cb["lo"]) + min(ca["hi"], cb["hi"]))
                axes.append((ca["origin"], ca["axis"], (ca, cb)))
            for o, d, (ca, cb) in axes:
                pins.append({"a": a, "b": b, "point": o, "axis": d, "radius": min(ca["radius"], cb["radius"]),
                             "why": f"coaxial cylindrical faces of {names.get(a, a)} (r {ca['radius']:.4g}) and "
                                    f"{names.get(b, b)} (r {cb['radius']:.4g})"})
    return pins


def touching(shapes: dict, a: str, b: str, tol: float) -> Optional[float]:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(shapes[a], shapes[b])
    if not d.IsDone():
        return None
    v = float(d.Value())
    return v if v <= tol else None


def plane_basis(axis: np.ndarray) -> tuple:
    """Two in-plane unit vectors (e1, e2) with e1 x e2 = axis; for a z axis this is (x, y)."""
    n = np.asarray(axis, float) / np.linalg.norm(axis)
    ref = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = ref - np.dot(ref, n) * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2
