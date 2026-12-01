"""Mesh commands: assign mesh, mesh, mesh info."""
from __future__ import annotations

from opencae.engine.assumptions import setter
from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.engine import ANALYSIS_OF_TYPE, MESH_DIVISIONS

MESH_REASON = ("no mesh was assigned; medium = element size of the bounding-box diagonal / 25, "
               "quadratic tetrahedra")


def mesh_size_for(ctx, study, level: str) -> float:
    """Element size of a density word for the bodies of a study, in project length units."""
    bodies = [ctx.session.bodies[b] for b in study.analysis_body_ids() if b in ctx.session.bodies]
    if not bodies:
        raise CommandError(f"Study {study.name} has no component to mesh.")
    return round(max(b.size for b in bodies) / MESH_DIVISIONS[level], 6)


def apply_mesh(ctx, study, value, order=None, curvature=None) -> tuple:
    """Set the mesh density of a study from "coarse" | "medium" | "fine" | a size ("2mm"). Returns (size, level)."""
    text = str(value).strip().lower()
    if text in MESH_DIVISIONS:
        size, level = mesh_size_for(ctx, study, text), text
    else:
        size = ctx.quantity(text, "length", ctx.units.length)
        if size <= 0:
            raise CommandError("The element size must be greater than zero.")
        level = "custom"
    ms = study.mesh_settings
    ms.size_max = float(size)
    if order is not None:
        if str(order) not in ("1", "2"):
            raise CommandError("order must be 1 (linear elements) or 2 (quadratic elements).")
        ms.element_order = int(order)
    if curvature is not None:
        c = str(curvature).strip().lower()
        c = "0" if c in ("off", "no", "none") else c
        try:
            ms.curvature_points = int(float(c))
        except ValueError:
            raise CommandError("curvature= is the number of elements around a full circle (e.g. 12), or 0 / off.")
        if ms.curvature_points < 0:
            raise CommandError("curvature= cannot be negative.")
    return float(size), level


def mesh_is_current(session) -> bool:
    """The active study has a mesh made for its current geometry, settings and body selection."""
    if session.mesh is None or not session.project.mesh_is_current():
        return False
    bodies = session.analysis_bodies()
    return list(session.mesh.body_ids) == [b.id for b in bodies]


def ensure_mesh(ctx, study, label: str, opts: dict) -> None:
    """Before a run: honour ``mesh=`` on the command, else keep what the study has, else assume medium."""
    if "mesh" in opts:
        apply_mesh(ctx, study, opts["mesh"], opts.get("order"), opts.get("curvature"))
        ctx.ledger.override("mesh", study=study.id)
        return
    if study.mesh_settings.size_max > 0 or ctx.project.mesh_is_current(study):
        return
    val = ctx.assume("mesh", label, "medium", "", MESH_REASON,
                     [f"assign mesh {lv} to {label}" for lv in MESH_DIVISIONS],
                     data={"study": study.id, "bodies": study.analysis_body_ids()},
                     question=f"{label} has no mesh density. Which one: coarse, medium or fine?")
    apply_mesh(ctx, study, val, 2 if val == "medium" else None)


def holder_studies(ctx, target) -> list:
    """The structural-solver studies on exactly this component (created as "structural – X" when there is none)."""
    out = [st for st in ctx.project.studies if st.analysis_body_ids() == [target.id]
           and st.analysis.analysis_type not in ("mbd",) and not st.analysis.analysis_type.startswith("cfd")]
    if not out:
        st, _ = ctx.study_for("structural", [target])
        out = [st]
    return out


@command("assign mesh", "assign mesh {level} to {targets}",
         "Set the mesh density of components: coarse, medium, fine or an element size.",
         ["assign mesh fine to left finger", "assign mesh 2mm to palm", "assign mesh coarse order=1 to assembly"],
         "Mesh", aliases=["set mesh {level} on {targets}", "mesh {level} to {targets}"],
         options={"order": "1 = linear elements, 2 = quadratic elements (default)",
                  "curvature": "elements around a full circle on curved faces (default 12); 0 or off = same size "
                               "everywhere (use it when Gmsh cannot mesh a curved or periodic surface)"},
         slots={"level": "level", "targets": "component"})
def cmd_assign_mesh(ctx, args, opts):
    targets = ctx.resolve(args["targets"])
    ctx.save_point("assign mesh")
    rows, over = [], []
    for t in targets:
        for st in holder_studies(ctx, t):
            size, level = apply_mesh(ctx, st, args["level"], opts.get("order"), opts.get("curvature"))
            over += ctx.ledger.override("mesh", study=st.id)
            rows.append([t.name, st.name, level, size, st.mesh_settings.element_order])
    from opencae.engine.cmd_bond import bonded_study
    sb = bonded_study(ctx.project)          # parts glued by bond: their shared study gets the density too
    if sb is not None and {t.id for t in targets} & set(sb.analysis_body_ids()):
        size, level = apply_mesh(ctx, sb, args["level"], opts.get("order"), opts.get("curvature"))
        over += ctx.ledger.override("mesh", study=sb.id)
        rows.append(["(bonded parts)", sb.name, level, size, sb.mesh_settings.element_order])
    us = ctx.units
    names = ", ".join(t.name for t in targets)
    first = rows[0]
    txt = (f"{names}: mesh {first[2]}, element size {first[3]:g} {us.length}, "
           f"{'quadratic' if first[4] == 2 else 'linear'} elements.") if len(targets) == 1 else \
        f"Mesh density set on {len(targets)} components."
    if over:
        txt += f" This replaces the assumed mesh ({', '.join(sorted(set(over)))})."
    ctx.engine.emit("changed", "mesh")
    return Reply(txt, table=Table(["component", "study", "density", f"size {us.length}", "order"], rows)
                 if len(rows) > 1 else None, chips=[f"mesh {targets[0].name}", f"run structural on {targets[0].name}"],
                 data={"rows": rows, "size": first[3], "level": first[2], "order": first[4], "overridden": over})


@command("refine mesh", "refine mesh {target} face {where}",
         "Make the mesh finer near faces of a component (local element size); the rest keeps its size and grows "
         "smoothly towards it. Use it where a load acts on a small area or stresses concentrate.",
         ["refine mesh Workpiece face 3 size=0.02mm", "refine mesh bracket face hole size=0.5mm"], "Mesh",
         options={"size": "element size at the faces (required), e.g. 0.02mm"},
         slots={"target": "component"})
def cmd_refine_mesh(ctx, args, opts):
    from opencae.engine import resolve as R
    from opencae.geometry.references import make_ref
    from opencae.project.model import MeshRefinement
    if not opts.get("size"):
        raise CommandError("Give the element size at the faces: refine mesh <component> face <n> size=0.02mm")
    t = ctx.one(args["target"])
    body = ctx.body(t)
    us = ctx.units
    size = ctx.quantity(opts["size"], "length", us.length)
    if size <= 0:
        raise CommandError("The element size must be positive.")
    ctx.save_point("refine mesh")
    rows = []
    for st in holder_studies(ctx, t):
        faces, note = R.resolve_faces(ctx.session, body, args["where"], st)
        if st.mesh_settings.size_max and size >= st.mesh_settings.size_max:
            raise CommandError(f"{size:g} {us.length} is not finer than the mesh of {t.name} "
                               f"({st.mesh_settings.size_max:g} {us.length}).")
        n = len(st.mesh_settings.refinements) + 1
        st.mesh_settings.refinements.append(MeshRefinement([make_ref(body, "face", int(i)) for i in faces], float(size),
                                                           name=f"Refinement {n}"))
        rows.append(", ".join(R.face_label(body, i, us) for i in faces))
    ctx.engine.emit("changed", "mesh")
    return Reply(f"{t.name}: element size {size:g} {us.length} near {rows[0]}.", "ok",
                 chips=[f"mesh {t.name}", f"run structural on {t.name}"], data={"size": size})


@setter("mesh")
def _set_mesh(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    if st is None:
        raise CommandError(f"The study of {a.id} no longer exists.")
    size, level = apply_mesh(ctx, st, text)
    return level if level != "custom" else f"{size:g} {ctx.units.length}"


@command("mesh", "mesh {targets}", "Generate the mesh of components now (a run does this by itself).",
         ["mesh left finger", "mesh assembly"], "Mesh", heavy=True, slots={"targets": "component"})
def cmd_mesh(ctx, args, opts):
    targets = ctx.resolve(args["targets"])
    plans = []
    for t in targets:
        b = ctx.body(t)
        if b.kind != "solid":
            raise CommandError(f"{t.name} is a triangle surface, not an exact solid; it cannot be meshed.")
        st = holder_studies(ctx, t)[0]
        ensure_mesh(ctx, st, t.name, opts)
        plans.append((t, st))
    s = ctx.session

    def work(job):
        out = []
        for t, st in plans:
            if job.cancelled:
                break
            s.set_active_study(st.id)
            try:
                if not mesh_is_current(s):
                    job.say(f"Meshing {t.name}…")
                    s.generate_mesh()
                m = s.mesh
                out.append([t.name, st.name, m.n_elements, m.n_nodes, m.element_type, "meshed"])
            except Exception as exc:  # noqa: BLE001 - reported per component
                out.append([t.name, st.name, None, None, "", f"failed: {exc}"])
        return out

    def finish(job):
        if job.status != "done":
            return Reply(f"Meshing {job.status}: {job.error or 'stopped'}.", "err")
        rows = job.result
        bad = [r for r in rows if not str(r[5]).startswith("meshed")]
        tab = Table(["component", "study", "elements", "nodes", "element type", "status"], rows, "Mesh")
        if len(rows) == 1 and not bad:
            r = rows[0]
            txt = f"{r[0]} meshed: {r[2]} {r[4]} elements, {r[3]} nodes (study {r[1]})."
        else:
            txt = f"Meshed {len(rows) - len(bad)} of {len(rows)} components." + \
                  (f" {bad[0][0]}: {bad[0][5]}." if bad else "")
        ctx.engine.emit("changed", "mesh")
        return Reply(txt, "err" if len(bad) == len(rows) else ("warn" if bad else "ok"), table=tab,
                     chips=["mesh info", f"run structural on {rows[0][0]}"],
                     data={"rows": rows, "elements": rows[0][2], "nodes": rows[0][3]})

    return ctx.run("Mesh " + ", ".join(t.name for t in targets), work, finish, kind="mesh",
                   study=", ".join(st.name for _, st in plans))


@command("mesh info", "mesh info", "The mesh settings and mesh size of every study.", ["mesh info"], "Mesh")
def cmd_mesh_info(ctx, args, opts):
    p, s, us = ctx.project, ctx.session, ctx.units
    rows = []
    for st in p.studies:
        if st.analysis.analysis_type == "mbd":
            continue
        ms, st_stats = st.mesh_settings, st.mesh.stats or {}
        state = "not meshed" if not st.mesh.file else ("current" if p.mesh_is_current(st) else "out of date")
        rows.append([st.name, ANALYSIS_OF_TYPE.get(st.analysis.analysis_type, st.analysis.analysis_type),
                     f"{ms.size_max:g}" if ms.size_max > 0 else "automatic", ms.element_order,
                     st_stats.get("n_elements", st_stats.get("elements")),
                     st_stats.get("n_nodes", st_stats.get("nodes")), state])
    if not rows:
        return Reply("No study has mesh settings yet.", "info", chips=["assign mesh medium to assembly"])
    return Reply(f"Mesh of {len(rows)} stud{'ies' if len(rows) != 1 else 'y'}.", "info",
                 table=Table(["study", "analysis", f"size {us.length}", "order", "elements", "nodes", "state"], rows,
                             "Mesh"), data={"rows": rows})
