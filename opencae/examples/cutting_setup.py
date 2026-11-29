"""Orthogonal-cutting setup for a static (linear-elastic) check of the tool and the workpiece at the moment of
contact. Same geometry as the cutting example (workpiece 3 x 1 x 1 mm; tool with 5 deg rake, 4 deg clearance,
0.02 mm edge radius, tip 0.1 mm below the workpiece top), with two extra faces so the cutting force can be put where
it acts:

* the workpiece's +x end face is split at y = 0.9 mm: its top strip (0.1 x 1 mm) is the uncut-chip layer the tool
  pushes on;
* the tool's rake face is split 0.25 mm from the cutting edge: that patch is the chip-tool contact (about two chip
  thicknesses; set ``CONTACT`` for your case).

    python -m opencae.examples.cutting_setup out.step
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

W, H, B = 3.0, 1.0, 1.0           # mm
DEPTH = 0.1
RAKE, CLEAR, RADIUS = 5.0, 4.0, 0.02
CONTACT = 0.25                    # chip-tool contact length along the rake face, mm


def _split(shape, face_pick, p0, p1):
    """Split the face chosen by ``face_pick(face)`` along the straight edge p0-p1 (which lies on it)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    from OCP.BRepFeat import BRepFeat_SplitShape
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    target = None
    while ex.More():
        f = TopoDS.Face(ex.Current())
        if face_pick(f):
            target = f
            break
        ex.Next()
    if target is None:
        raise RuntimeError("face to split not found")
    e = BRepBuilderAPI_MakeEdge(gp_Pnt(*p0), gp_Pnt(*p1)).Edge()
    sp = BRepFeat_SplitShape(shape)
    sp.Add(e, target)
    sp.Build()
    return sp.Shape()


def _centre(f):
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(f, g)
    c = g.CentreOfMass()
    return c.X(), c.Y(), c.Z(), g.Mass()


def build(path: Path) -> Path:
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
    from OCP.gp import gp_Pnt, gp_Vec
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    work = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), W, H, B).Shape()
    work = _split(work, lambda f: abs(_centre(f)[0] - W) < 1e-6, (W, H - DEPTH, 0), (W, H - DEPTH, B))

    tip = (W, H - DEPTH)
    a, c = math.radians(RAKE), math.radians(CLEAR)
    pts = [tip, (tip[0] + 0.7, tip[1] + 0.7 * math.tan(c)), (tip[0] + 0.7, tip[1] + 0.9),
           (tip[0] + 0.9 * math.tan(a), tip[1] + 0.9)]
    poly = BRepBuilderAPI_MakePolygon()
    for x, y in pts:
        poly.Add(gp_Pnt(x, y, 0))
    poly.Close()
    tool = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, 0, B)).Shape()
    fil = BRepFilletAPI_MakeFillet(tool)
    ex = TopExp_Explorer(tool, TopAbs_EDGE)
    while ex.More():
        e = TopoDS.Edge(ex.Current())
        ad = BRepAdaptor_Curve(e)
        p0, p1 = ad.Value(ad.FirstParameter()), ad.Value(ad.LastParameter())
        if abs(p0.X() - tip[0]) < 1e-6 and abs(p0.Y() - tip[1]) < 1e-6 and abs(p1.X() - tip[0]) < 1e-6:
            fil.Add(RADIUS, e)
        ex.Next()
    tool = fil.Shape()
    # rake face: the planar face whose centre lies on the line from the tip at the rake angle
    d = (math.sin(a), math.cos(a))
    q = (tip[0] + CONTACT * d[0], tip[1] + CONTACT * d[1])

    def is_rake(f):
        x, y, z, area = _centre(f)
        vx, vy = x - tip[0], y - tip[1]
        return abs(vx * d[1] - vy * d[0]) < 1e-3 and vy > 0.2 and abs(z - B / 2) < 1e-6
    tool = _split(tool, is_rake, (q[0], q[1], 0), (q[0], q[1], B))

    doc = TDocStd_Document(TCollection_ExtendedString("cutting"))
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    for name, shp in (("Workpiece", work), ("Tool", tool)):
        TDataStd_Name.Set_s(st.AddShape(shp, False), TCollection_ExtendedString(name))
    w = STEPCAFControl_Writer()
    w.SetNameMode(True)
    w.Transfer(doc, STEPControl_AsIs)
    path = Path(path)
    w.Write(str(path))
    return path


if __name__ == "__main__":
    print(build(Path(sys.argv[1] if len(sys.argv) > 1 else "cutting_setup.step")))
