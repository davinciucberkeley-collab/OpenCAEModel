"""Write an orthogonal-cutting assembly like the user's sketch: workpiece 3 x 1 x 1 mm, tool 0.7 x 0.9 mm with a
5 deg rake face, ~4 deg clearance, 0.02 mm edge radius at the tip, tip 0.1 mm below the workpiece top."""
import math, sys
from OCP.gp import gp_Pnt, gp_Vec
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
out = sys.argv[1]
W, H, B = 3.0, 1.0, 1.0
work = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), W, H, B).Shape()
tip = (3.0, 0.9)
a = math.radians(5.0); c = math.radians(4.0)
p_top_rake = (tip[0] + 0.9 * math.tan(a), tip[1] + 0.9)
p_flank = (tip[0] + 0.7, tip[1] + 0.7 * math.tan(c))
p_back_top = (tip[0] + 0.7, tip[1] + 0.9)
pts = [tip, p_flank, p_back_top, p_top_rake]
poly = BRepBuilderAPI_MakePolygon()
for x, y in pts: poly.Add(gp_Pnt(x, y, 0))
poly.Close()
face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
tool = BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, B)).Shape()
fil = BRepFilletAPI_MakeFillet(tool)
ex = TopExp_Explorer(tool, TopAbs_EDGE)
while ex.More():
    e = TopoDS.Edge(ex.Current()) if hasattr(TopoDS, "Edge") else ex.Current()
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    ad = BRepAdaptor_Curve(e)
    p0, p1 = ad.Value(ad.FirstParameter()), ad.Value(ad.LastParameter())
    if abs(p0.X() - tip[0]) < 1e-6 and abs(p0.Y() - tip[1]) < 1e-6 and abs(p1.X() - tip[0]) < 1e-6:
        fil.Add(0.02, e)
    ex.Next()
tool = fil.Shape()
# named parts (Workpiece, Tool) so the import keeps the names
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool
doc = TDocStd_Document(TCollection_ExtendedString("cutting"))
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
for name, shp in (("Workpiece", work), ("Tool", tool)):
    TDataStd_Name.Set_s(st.AddShape(shp, False), TCollection_ExtendedString(name))
w = STEPCAFControl_Writer(); w.SetNameMode(True); w.Transfer(doc, STEPControl_AsIs); w.Write(out)
print("written", out)
