"""Bond parts across small gaps so they are analysed together (one structural study, tied meshes).

    bond assembly [gap=1.5mm]          every pair of parts closer than the gap
    bond A to B [gap=0.5mm]            one pair
    bonds                              list them
    unbond A from B | unbond all

CAD assemblies often leave clearances (a pin in a hole, 0.2 mm between links). A conformal mesh only joins parts
that touch, so such parts would float. A bond is a CalculiX *TIE between the facing surfaces of the two parts,
with a position tolerance that covers the measured gap: the parts are glued as if the gap were closed (the same as
the bonded contacts an FE program creates automatically). Faces are found geometrically: the faces of each part
lying within the gap of the other part. The bonded parts get their own structural study ("structural – bonded:
..."), meshed part by part (assembly mesh = separate); supports and loads already given on those parts move into it,
and it becomes the active study, so later fix / load / displace commands land there. run structural on assembly
solves each group of bonded parts as one model.

A bond is stiff glue: it carries tension, compression and shear across the gap and lets no joint rotate. That is the
paper-style linear static model of an assembly, not a model of clearance, contact or a pinned hinge.
"""
from __future__ import annotations

import math

import numpy as np

from opencae.engine.core import CommandError, Reply, Table, command

GROUP = "Loads"
TAG = "bond"


# ------------------------------------------------------------------------------------------------ geometry
def _face_shapes(body) -> list:
    from opencae.geometry.occ_kernel import faces_of
    fs = faces_of(body.shape)
    if len(fs) != len(body.faces):
        raise CommandError(f"{body.name}: its faces could not be matched to the CAD (re-import the file)")
    return fs


def _dist(a, b) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(a, b)
    return float(d.Value()) if d.IsDone() else math.inf


def _volume(shape) -> float:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return abs(g.Mass())


def _boxes(shapes) -> np.ndarray:
    """(n, 6) axis-aligned boxes [xmin, ymin, zmin, xmax, ymax, zmax] of shapes."""
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    out = np.empty((len(shapes), 6))
    for k, sh in enumerate(shapes):
        b = Bnd_Box()
        BRepBndLib.Add_s(sh, b)
        if b.IsVoid():
            out[k] = (np.inf, np.inf, np.inf, -np.inf, -np.inf, -np.inf)
            continue
        lo, hi = b.CornerMin(), b.CornerMax()
        out[k] = (lo.X(), lo.Y(), lo.Z(), hi.X(), hi.Y(), hi.Z())
    return out


_FACE_CACHE: dict = {}


def _faces_and_boxes(body):
    key = (id(body.shape), len(body.faces))
    hit = _FACE_CACHE.get(key)
    if hit is None or hit[0] is not body.shape:
        fs = _face_shapes(body)
        hit = (body.shape, fs, _boxes(fs))
        if len(_FACE_CACHE) > 256:
            _FACE_CACHE.clear()
        _FACE_CACHE[key] = hit
    return hit[1], hit[2]


def _near(fa, boxa, fb, boxb, gap: float, tol: float) -> list:
    """[(i, distance)] for the faces of A within gap of B. Boxes first (a face whose box, grown by the gap, meets no
    box of B is far); the exact distance is taken only to the faces of B whose boxes are near."""
    out = []
    g = gap + tol
    for i, f in enumerate(fa):
        a = boxa[i]
        m = np.all(boxb[:, :3] <= a[3:] + g, axis=1) & np.all(boxb[:, 3:] >= a[:3] - g, axis=1)
        idx = np.nonzero(m)[0]
        if not len(idx):
            continue
        best = math.inf
        for j in idx:
            best = min(best, _dist(f, fb[j]))
            if best <= tol:
                break
        if best <= g:
            out.append((i, best))
    return out


def facing_faces(ba, bb, gap: float) -> tuple:
    """(gap between the parts, faces of a within gap of b, faces of b within gap of a, {face: distance})."""
    tol = 1e-6 * max(1.0, gap)
    A, B = _boxes([ba.shape])[0], _boxes([bb.shape])[0]
    if np.any(A[:3] > B[3:] + gap + tol) or np.any(B[:3] > A[3:] + gap + tol):
        return float(max(np.max(A[:3] - B[3:]), np.max(B[:3] - A[3:]))), [], [], {}   # boxes apart: a lower bound
    fa_s, boxa = _faces_and_boxes(ba)
    fb_s, boxb = _faces_and_boxes(bb)
    near_a = _near(fa_s, boxa, fb_s, boxb, gap, tol)
    if not near_a:
        return _dist(ba.shape, bb.shape), [], [], {}
    near_b = _near(fb_s, boxb, fa_s, boxa, gap, tol)
    if not near_b:
        return _dist(ba.shape, bb.shape), [], [], {}
    d = min(x for _, x in near_a + near_b)
    dist = {("a", i): x for i, x in near_a}
    dist.update({("b", i): x for i, x in near_b})
    return d, [i for i, _ in near_a], [i for i, _ in near_b], dist


# ------------------------------------------------------------------------------------------------ helpers
def bond_items(study) -> list:
    return [it for it in getattr(study, "interactions", []) if (it.params or {}).get(TAG) and not it.suppressed]


def bond_groups(project, ids: list) -> list:
    """Groups (lists of body ids, in the order of ``ids``) of parts joined by bonds; unbonded parts alone."""
    parent = {i: i for i in ids}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    for st in project.studies:
        for it in bond_items(st):
            a = it.master[0].body if it.master else None
            b = it.slave[0].body if it.slave else None
            if a in parent and b in parent:
                ra, rb = find(a), find(b)
                if ra != rb:
                    parent[rb] = ra
    groups = {}
    for i in ids:
        groups.setdefault(find(i), []).append(i)
    return list(groups.values())


def bonded_study(project):
    """The study holding the bonds (one per project)."""
    for st in project.studies:
        if bond_items(st) and st.analysis.analysis_type == "linear_static":
            return st
    return None


def _move_conditions(ctx, st, ids: list) -> list:
    """Supports and loads given on these parts in their own studies move into the bonded study."""
    moved = []
    have = {(it.name or "").lower() for it in st.loads + st.constraints}
    for other in ctx.project.studies:
        if other is st or other.analysis.analysis_type != st.analysis.analysis_type:
            continue
        if not set(other.analysis_body_ids()) <= set(ids):
            continue
        for pool in ("constraints", "loads"):
            keep = []
            for it in getattr(other, pool):
                if any(getattr(r, "body", None) in ids for r in it.targets) or it.kind == "gravity":
                    nm = it.name or it.kind
                    if nm.lower() in have:
                        part = ctx.session.bodies.get(it.targets[0].body).name if it.targets else other.name
                        nm = f"{nm} ({part})"
                    it.name = nm
                    have.add(nm.lower())
                    getattr(st, pool).append(it)
                    moved.append(f"{nm} (from {other.name})")
                else:
                    keep.append(it)
            setattr(other, pool, keep)
    return moved


# ------------------------------------------------------------------------------------------------ commands
@command("bond", ["bond {a} to {b}", "bond {a}"],
         "Glue parts across small gaps (a pin in a hole, links with clearance) so they are analysed together as "
         "one structure: bond assembly, or bond <part> to <part>",
         ["bond assembly gap=1.5mm", "bond Shoulder_pin to Upper_arm gap=0.3mm"], GROUP,
         options={"gap": "largest gap to bridge (default 0.5 mm; the measured gaps are listed)"},
         slots={"a": "component", "b": "component"})
def cmd_bond(ctx, args, opts):
    from opencae.geometry.references import make_ref
    from opencae.project.model import Interaction
    unit = str(ctx.units.length)
    gap = ctx.quantity(opts.get("gap", "0.5mm"), "length", unit)
    if gap < 0:
        raise CommandError("gap= must not be negative.")
    if "b" in args and args.get("b"):
        ta, tb = ctx.one(args["a"]), ctx.one(args["b"])
        if ta.id == tb.id:
            raise CommandError("A part cannot be bonded to itself.")
        pairs_t = [(ta, tb)]
        targets = [ta, tb]
    else:
        targets = ctx.resolve(args["a"])
        if len(targets) < 2:
            raise CommandError(f"Bond two parts (bond A to B) or the assembly (bond assembly).",
                               chips=["bond assembly gap=1mm", "list components"])
        pairs_t = [(targets[i], targets[j]) for i in range(len(targets)) for j in range(i + 1, len(targets))]
    bodies = {t.id: ctx.body(t) for t in targets}
    for t, b in bodies.items():
        if b.kind != "solid":
            raise CommandError(f"{b.name} is not an exact solid and cannot be bonded.")
    vol = {t: _volume(b.shape) for t, b in bodies.items()}
    found = []
    far = []
    for ta, tb in pairs_t:
        d, fa, fb, dist = facing_faces(bodies[ta.id], bodies[tb.id], gap)
        if not fa or not fb:
            if len(pairs_t) == 1:
                far.append((ta.name, tb.name, _dist(bodies[ta.id].shape, bodies[tb.id].shape)))
            continue
        # master = the smaller part (a pin): its faces may serve several bonds, a slave face only one
        if vol[ta.id] <= vol[tb.id]:
            found.append({"m": ta, "s": tb, "mf": fa, "sf": fb, "gap": d,
                          "sd": {i: dist[("b", i)] for i in fb}})
        else:
            found.append({"m": tb, "s": ta, "mf": fb, "sf": fa, "gap": d,
                          "sd": {i: dist[("a", i)] for i in fa}})
    if far:
        a, b, d = far[0]
        raise CommandError(f"{a} and {b} are {d:.4g} {unit} apart, more than gap={gap:g} {unit}. Give a larger gap "
                           "if they are meant to be joined.", chips=[f"bond {a} to {b} gap={d * 1.2:.3g}{unit}"])
    if not found:
        raise CommandError(f"No parts are within {gap:g} {unit} of each other.",
                           chips=[f"bond {args['a']} gap={2 * max(gap, 0.5):g}{unit}"])
    # a slave face belongs to one bond only (the closest)
    owner = {}
    for k, f in enumerate(found):
        for i in f["sf"]:
            key = (f["s"].id, i)
            if key not in owner or f["sd"][i] < found[owner[key]]["sd"][i]:
                owner[key] = k
    for k, f in enumerate(found):
        f["sf"] = [i for i in f["sf"] if owner[(f["s"].id, i)] == k]
    # a pair whose slave faces all belong to other bonds swaps sides: the smaller part's faces become the slave
    # (when they are free), so no pair that touches is lost
    used = {(f["s"].id, i) for f in found for i in f["sf"]}
    for f in found:
        if f["sf"]:
            continue
        free = [i for i in f["mf"] if (f["m"].id, i) not in used]
        if free:
            orig_s = [i for i in f["sd"]]
            f["m"], f["s"] = f["s"], f["m"]
            f["mf"], f["sf"] = orig_s, free
            used |= {(f["s"].id, i) for i in free}
    lost = [f"{f['m'].name}/{f['s'].name}" for f in found if not f["sf"] or not f["mf"]]
    found = [f for f in found if f["sf"] and f["mf"]]
    ids = sorted({t.id for f in found for t in (f["m"], f["s"])}, key=lambda x: [t.id for t in targets].index(x))
    tg = [t for t in targets if t.id in ids]
    st = bonded_study(ctx.project)
    ctx.save_point("bond")
    if st is not None and not set(ids) <= set(st.analysis_body_ids()):
        st.body_ids = list(st.analysis_body_ids()) + [i for i in ids if i not in st.analysis_body_ids()]
        st.results = type(st.results)()                # the old result is for other bodies
    if st is None:
        st, _ = ctx.study_for("structural", tg)
        st.name = "structural – bonded parts"
    st.mesh_settings.assembly_mesh = "separate"
    pairs_now = {(it.master[0].body, it.slave[0].body) for it in bond_items(st)}
    rows = []
    for f in found:
        bm, bs = bodies[f["m"].id], bodies[f["s"].id]
        if (bm.id, bs.id) in pairs_now or (bs.id, bm.id) in pairs_now:
            st.interactions = [it for it in st.interactions
                               if not ((it.params or {}).get(TAG) and {it.master[0].body, it.slave[0].body}
                                       == {bm.id, bs.id})]
        tol = max(1.25 * f["gap"], 0.02 * gap, 1e-6)
        st.interactions.append(Interaction(
            "bonded", [make_ref(bm, "face", i) for i in f["mf"]], [make_ref(bs, "face", i) for i in f["sf"]],
            {TAG: True, "tolerance": tol, "gap": f["gap"]}, name=f"Bond {bm.name}/{bs.name}"))
        rows.append([bm.name, bs.name, round(f["gap"], 4), len(f["mf"]), len(f["sf"])])
    moved = _move_conditions(ctx, st, st.analysis_body_ids())
    for t in tg:                                       # the parts keep their materials
        from opencae.engine.services import carry_material
        carry_material(ctx.project, st, [t.id])
    ctx.session.set_active_study(st.id)
    groups = bond_groups(ctx.project, [t.id for t in R_targets(ctx)])
    big = max((len(g) for g in groups), default=0)
    loose = [ctx.session.bodies[g[0]].name for g in groups if len(g) == 1 and g[0] in ids]
    text = (f"{len(rows)} bond(s) in study '{st.name}' (now active). The largest group of bonded parts has {big} "
            f"part(s).")
    alone = [ctx.session.bodies[g[0]].name for g in groups if len(g) == 1]
    if alone and len(pairs_t) > 1:
        text += " Not bonded to anything: " + ", ".join(alone) + " (a larger gap= joins them if they are meant to be)."
    if moved:
        text += " Moved into this study: " + "; ".join(moved) + "."
    if lost:
        text += (" NOT bonded (their facing faces are all used by other bonds): " + ", ".join(lost) +
                 ". Bond such a pair on its own: bond A to B.")
    text += (" A bond glues the faces as if the gap were closed: tension, compression and shear pass through it and "
             "no joint can rotate (a linear static model of the assembly, like bonded contacts in other FE codes).")
    ctx.engine.emit("changed", "loads")
    return Reply(text, "ok", table=Table(["master (smaller part)", "slave", f"gap {unit}", "master faces",
                                          "slave faces"], rows),
                 chips=["bonds", "run structural on assembly"], data={"study": st.name, "bonds": len(rows)})


def R_targets(ctx):
    from opencae.engine import resolve as R
    return R.component_targets(ctx.session)


@command("bonds", "bonds", "List the bonds between parts and the groups they form", ["bonds"], GROUP)
def cmd_bonds(ctx, args, opts):
    st = bonded_study(ctx.project)
    if st is None:
        return Reply("No parts are bonded. Bond them with: bond assembly gap=1mm", "info", chips=["bond assembly"])
    s = ctx.session
    unit = str(ctx.units.length)
    rows = [[it.name, s.bodies[it.master[0].body].name, s.bodies[it.slave[0].body].name,
             round(float(it.params.get("gap", 0.0)), 4), len(it.master), len(it.slave)] for it in bond_items(st)]
    groups = bond_groups(ctx.project, [t.id for t in R_targets(ctx)])
    txt = f"{len(rows)} bond(s) in study '{st.name}'. Groups solved together: " + "; ".join(
        "[" + ", ".join(s.bodies[i].name for i in g) + "]" for g in groups if len(g) > 1) + "."
    return Reply(txt, "info", table=Table(["bond", "master", "slave", f"gap {unit}", "master faces", "slave faces"],
                                          rows), chips=["run structural on assembly"])


@command("unbond", ["unbond {a} from {b}", "unbond all"], "Remove bonds", ["unbond all", "unbond Wrist from Forearm"],
         GROUP, slots={"a": "component", "b": "component"})
def cmd_unbond(ctx, args, opts):
    st = bonded_study(ctx.project)
    if st is None:
        raise CommandError("No parts are bonded.")
    ctx.save_point("unbond")
    if ctx.line.strip().lower().endswith("all"):
        n = len(bond_items(st))
        st.interactions = [it for it in st.interactions if not (it.params or {}).get(TAG)]
    else:
        a, b = ctx.one(args["a"]).id, ctx.one(args["b"]).id
        before = len(st.interactions)
        st.interactions = [it for it in st.interactions if not ((it.params or {}).get(TAG) and
                                                                {it.master[0].body, it.slave[0].body} == {a, b})]
        n = before - len(st.interactions)
        if not n:
            raise CommandError("Those two parts are not bonded.", chips=["bonds"])
    ctx.engine.emit("changed", "loads")
    return Reply(f"{n} bond(s) removed.", "ok", chips=["bonds"])
