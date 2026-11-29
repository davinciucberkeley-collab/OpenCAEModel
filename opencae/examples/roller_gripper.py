"""A gripper with the architecture of Begey, Yigit & Gosselin (IFAC PapersOnLine 59-18, 2025): a finger driven by a
Hoekens (Chebyshev lambda) straight-line linkage, made parallel by a second identical linkage (the finger is pinned
to both coupler points, which form a parallelogram with the ground), an idle roller on the finger and a thumb fixed to
the base. The dimensions are ours (crank 20 mm), not the paper's, which gives no drawings; the stroke is close to
the paper's 90 mm opening.

    python -m opencae.examples.roller_gripper out.step

writes a STEP file with named parts (Base, Crank, Rocker, Coupler, Crank 2, Rocker 2, Coupler 2, Finger, Roller,
Thumb). Pins are coaxial holes (radius 2 mm) in stacked plates, so ``find pins`` finds them.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

A_CRANK = 20.0                      # mm; Hoekens proportions: ground 2a, coupler 2.5a (point at 5a), rocker 2.5a
HOLE = 2.0
WIDTH = 8.0
T = 4.0
OFFSET = (-14.0, -14.0)             # second linkage; not perpendicular to the straight path (that would be singular:
                                    # the finger could turn while the second coupler point slides along the line)
ROLLER_R = 9.0


def points(a: float = A_CRANK) -> dict:
    """Pin positions in the reference (mid-stroke) pose: crank at 180 deg."""
    A, D = (0.0, 0.0), (2 * a, 0.0)
    B = (-a, 0.0)
    C = (0.5 * a, 2 * a)
    P = (2 * a, 4 * a)
    ox, oy = OFFSET
    sh = lambda p: (p[0] + ox, p[1] + oy)                      # noqa: E731
    R = (2 * a, 2 * a)
    return {"A": A, "D": D, "B": B, "C": C, "P": P, "A2": sh(A), "D2": sh(D), "B2": sh(B), "C2": sh(C),
            "P2": sh(P), "R": R}


def build(path: Path, a: float = A_CRANK) -> Path:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    pt = points(a)

    def cyl(c, r, z0, h):
        return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(c[0], c[1], z0), gp_Dir(0, 0, 1)), r, h).Shape()

    def link(p0, p1, z0, holes, w=WIDTH, t=T, extra=()):
        body = _bar(p0, p1, z0, w, t)
        for q0, q1 in extra:
            body = BRepAlgoAPI_Fuse(body, _bar(q0, q1, z0, w, t)).Shape()
        for h in holes:
            body = BRepAlgoAPI_Cut(body, cyl(h, HOLE, z0 - 1, t + 2)).Shape()
        return body

    def _bar(p0, p1, z0, w, t):
        L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        body = BRepPrimAPI_MakeBox(gp_Pnt(0, -w / 2, z0), L, w, t).Shape()
        body = BRepAlgoAPI_Fuse(body, cyl((0, 0), w / 2, z0, t)).Shape()
        body = BRepAlgoAPI_Fuse(body, cyl((L, 0), w / 2, z0, t)).Shape()
        tr = gp_Trsf()
        tr.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
        t2 = gp_Trsf()
        t2.SetTranslation(gp_Vec(p0[0], p0[1], 0))
        return BRepBuilderAPI_Transform(body, t2.Multiplied(tr), True).Shape()

    def box(x0, y0, z0, x1, y1, z1, holes=()):
        b = BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), x1 - x0, y1 - y0, z1 - z0).Shape()
        for h in holes:
            b = BRepAlgoAPI_Cut(b, cyl(h, HOLE, z0 - 1, z1 - z0 + 2)).Shape()
        return b

    x_thumb = pt["P"][0] + 2.25 * a + 2 * ROLLER_R / 2 + 6.0
    parts = {
        "Base": box(pt["B2"][0] + 6, pt["A2"][1] - 8, 0, x_thumb + 12, 6, T, holes=[pt["A"], pt["D"], pt["A2"], pt["D2"]]),
        "Crank": link(pt["A"], pt["B"], T, [pt["A"], pt["B"]]),
        "Rocker": link(pt["D"], pt["C"], T, [pt["D"], pt["C"]]),
        "Coupler": link(pt["B"], pt["P"], 2 * T, [pt["B"], pt["C"], pt["P"]]),
        "Crank 2": link(pt["A2"], pt["B2"], T, [pt["A2"], pt["B2"]]),
        "Rocker 2": link(pt["D2"], pt["C2"], T, [pt["D2"], pt["C2"]]),
        "Coupler 2": link(pt["B2"], pt["P2"], 2 * T, [pt["B2"], pt["C2"], pt["P2"]]),
        "Finger": link(pt["P"], pt["R"], 3 * T, [pt["P"], pt["P2"], pt["R"]], extra=[(pt["P"], pt["P2"])]),
        "Roller": BRepAlgoAPI_Cut(cyl(pt["R"], ROLLER_R, 4 * T, 3.5 * T), cyl(pt["R"], HOLE, 4 * T - 1, 3.5 * T + 2)).Shape(),
        "Thumb": box(x_thumb, 6, 0, x_thumb + 12, pt["R"][1] + ROLLER_R + 6, 5 * T),
    }
    doc = TDocStd_Document(TCollection_ExtendedString("gripper"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    for name, shp in parts.items():
        lab = st.AddShape(shp, False)
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(name))
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.Transfer(doc, STEPControl_AsIs)
    path = Path(path)
    if w.Write(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"could not write {path}")
    return path


if __name__ == "__main__":
    print(build(Path(sys.argv[1] if len(sys.argv) > 1 else "roller_gripper.step")))
