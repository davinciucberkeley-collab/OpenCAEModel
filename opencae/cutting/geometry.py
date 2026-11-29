"""Orthogonal-cutting setup read from the CAD: workpiece and tool bodies, cutting plane XY, width along z.

Read: workpiece length (x) and height (y), cutting width b (z extent of the workpiece and tool overlap), uncut chip
thickness d (workpiece top minus the lowest point of the tool), cutting direction (from the tool towards the
workpiece along x), rake angle (the tool's planar face facing the cut), clearance angle (its planar face facing the
machined surface), edge radius (from the area of the tool's cylindrical edge face). Every value read is listed with
how it was found; anything not found is returned as missing so the command can ask or assume it, labelled.
"""
from __future__ import annotations

import math

import numpy as np


def read_setup(work, tool, to_m: float) -> dict:
    """``work`` and ``tool`` are geometry bodies (bbox, faces with surface_type, area, centroid, normal);
    ``to_m`` converts the project length unit to metres. Returns values in metres and degrees."""
    wl, wh = np.asarray(work.bbox[0], float), np.asarray(work.bbox[1], float)
    tl, th = np.asarray(tool.bbox[0], float), np.asarray(tool.bbox[1], float)
    found, missing, notes = {}, [], []
    faces = {}
    found["length"] = (wh[0] - wl[0]) * to_m
    found["height"] = (wh[1] - wl[1]) * to_m
    zlo, zhi = max(wl[2], tl[2]), min(wh[2], th[2])
    width = (zhi - zlo) * to_m if zhi > zlo else (wh[2] - wl[2]) * to_m
    if width <= 0:
        missing.append("width")
    else:
        found["width"] = width
    top = wh[1]
    d = (top - tl[1]) * to_m
    if d <= 0:
        missing.append("depth")
        notes.append("the tool's lowest point is not below the workpiece top, so the depth of cut is not in the CAD")
    else:
        found["depth"] = d
    sense = -1.0 if (tl[0] + th[0]) > (wl[0] + wh[0]) else 1.0      # tool to the right of the work -> it moves -x
    found["direction"] = "-x" if sense < 0 else "+x"
    if sense > 0:
        notes.append("the tool is on the -x side, so it cuts towards +x; the model mirrors it to cut towards -x")
    planar = [f for f in tool.faces if f.normal is not None and abs(float(np.asarray(f.normal)[2])) < 0.5]
    rake_face = None
    best = 0.0
    for f in planar:                                                # facing the cut: normal against the motion
        n = np.asarray(f.normal, float)
        k = -n[0] if sense < 0 else n[0]                             # facing the uncut material
        if k > best and f.centroid[1] > tl[1]:
            best, rake_face = k, f
    if rake_face is not None:
        n = np.asarray(rake_face.normal, float)
        nx = -n[0] if sense < 0 else n[0]
        found["rake_deg"] = math.degrees(math.atan2(n[1], nx))
        faces["rake"] = rake_face.index
        notes.append(f"rake angle from tool face {rake_face.index + 1} (its normal)")
    else:
        missing.append("rake_deg")
    flank = None
    best = 0.0
    for f in planar:
        n = np.asarray(f.normal, float)
        if -n[1] > best and f.centroid[1] < tl[1] + 0.5 * (th[1] - tl[1]):
            best, flank = -n[1], f
    if flank is not None:
        n = np.asarray(flank.normal, float)
        nx = n[0] if sense < 0 else -n[0]
        found["clearance_deg"] = math.degrees(math.atan2(nx, -n[1]))
        faces["flank"] = flank.index
        notes.append(f"clearance angle from tool face {flank.index + 1}")
    else:
        missing.append("clearance_deg")
    cyl = [f for f in tool.faces if f.surface_type.lower().startswith("cyl")]
    if cyl and "rake_deg" in found and "clearance_deg" in found and width > 0:
        f = min(cyl, key=lambda c: c.area)
        span = math.radians(90.0 + found["rake_deg"] + found["clearance_deg"])   # arc between the two faces
        found["edge_radius"] = f.area * to_m * to_m / (span * width) if span > 0 else 0.0
        faces["edge"] = f.index
        notes.append(f"edge radius from the area of tool face {f.index + 1} (cylindrical)")
    else:
        missing.append("edge_radius")
        notes.append("no cylindrical edge face on the tool: the edge radius is not in the CAD")
    # shank faces (to hold the tool): planar faces looking away from the cut (+x for a tool moving -x) or up
    back = [f.index for f in planar if (np.asarray(f.normal)[0] * (-sense)) > 0.9]
    top = [f.index for f in planar if np.asarray(f.normal)[1] > 0.9]
    faces["shank"] = back + [i for i in top if i not in back]
    return {"found": found, "missing": missing, "notes": notes, "faces": faces, "sense": sense}
