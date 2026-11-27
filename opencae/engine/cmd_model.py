"""Model commands: list, info, rename, select, hide (``show <component>`` is handled by the ``show`` command)."""
from __future__ import annotations

import numpy as np

from opencae.engine import resolve as R
from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.engine import ANALYSIS_OF_TYPE


def _material_name(ctx, body_id: str) -> str:
    p = ctx.project
    m = p.material_for_body(body_id)
    if m is None:
        for st in p.studies:
            m = p.material_for_body(body_id, st)
            if m is not None:
                break
    return m.name if m is not None else ""


def _material_of(ctx, body_id: str):
    p = ctx.project
    for st in [p.study] + list(p.studies):
        m = p.material_for_body(body_id, st)
        if m is not None:
            return m
    return None


def components_table(ctx) -> Table:
    s, us = ctx.session, ctx.units
    hidden = set(ctx.project.geometry.hidden_bodies)
    rows = []
    for t in R.component_targets(s):
        b = s.bodies[t.id]
        ext = np.asarray(b.bbox[1]) - np.asarray(b.bbox[0])
        rows.append([t.name, " x ".join(f"{v:.4g}" for v in ext), float(b.volume), len(b.faces),
                     _material_name(ctx, t.id) or "none",
                     ("grounded" if t.data.get("grounded") else "") + (" hidden" if t.id in hidden else "")])
    return Table(["component", f"size {us.length}", f"volume {us.length}³", "faces", "material", "notes"], rows,
                 "Components")


def studies_table(ctx) -> Table:
    p, s = ctx.project, ctx.session
    names = {t.id: t.name for t in R.component_targets(s)}
    rows = []
    for st in p.studies:
        bodies = [names.get(b, s.bodies[b].name if b in s.bodies else b) for b in st.analysis_body_ids()]
        r = st.results
        state = "no results" if not r.completed else ("solved" if p.results_are_current(st) else "out of date")
        if st.analysis.analysis_type == "mbd" and r.completed:
            state = "solved"
        rows.append([st.name + (" *" if st.id == p.active_study else ""),
                     ANALYSIS_OF_TYPE.get(st.analysis.analysis_type, st.analysis.analysis_type),
                     ", ".join(bodies), len([c for c in st.constraints if not c.suppressed]),
                     len([x for x in st.loads if not x.suppressed]), state])
    return Table(["study (* = active)", "analysis", "components", "supports", "loads", "state"], rows, "Studies")


def faces_table(ctx, target) -> Table:
    b = ctx.body(target)
    us = ctx.units
    rows = []
    for f in b.faces:
        n = "" if f.normal is None else R.direction_label(np.round(np.asarray(f.normal, float), 6))
        rows.append([f.index + 1, f.surface_type, float(f.area), n,
                     ", ".join(f"{0.0 if abs(float(v)) < 1e-9 * max(b.size, 1e-30) else float(v):.4g}"
                               for v in f.centroid)])
    return Table(["face", "type", f"area {us.length}²", "looks towards", f"centre {us.length}"], rows,
                 f"Faces of {target.name}")


@command("list", ["list faces of {target}", "list {what}", "faces of {target}", "components", "bodies", "studies",
                  "jobs"],
         "List components, bodies, materials, studies, the faces of a component, assumptions, jobs or loads.",
         ["list components", "list faces of left finger", "list studies", "list materials", "list jobs"], "Model",
         slots={"what": "list", "target": "component"})
def cmd_list(ctx, args, opts):
    first = ctx.line.split()[0].lower()
    what = "faces" if args.get("target") else (args.get("what") or first).lower()
    if what == "faces":
        t = ctx.one(args["target"])
        tab = faces_table(ctx, t)
        return Reply(f"{t.name} has {len(tab.rows)} faces. Name one by its number, or by largest, top, bottom, "
                     f"+x … -z, tip, base.", "info", table=tab, chips=[f"fix {t.name} face largest"],
                     data={"faces": len(tab.rows)})
    if what in ("components", "bodies", "parts"):
        tab = components_table(ctx)
        return Reply(f"{len(tab.rows)} component{'s' if len(tab.rows) != 1 else ''}.", "info", table=tab,
                     chips=[f"info {r[0]}" for r in tab.rows[:4]], data={"components": [r[0] for r in tab.rows]})
    if what == "studies":
        tab = studies_table(ctx)
        return Reply(f"{len(tab.rows)} stud{'ies' if len(tab.rows) != 1 else 'y'}.", "info", table=tab,
                     chips=["results"], data={"studies": [st.name for st in ctx.project.studies]})
    if what == "jobs":
        from opencae.engine.cmd_run import jobs_table
        tab = jobs_table(ctx)
        return Reply(f"{len(tab.rows)} job{'s' if len(tab.rows) != 1 else ''} in this session.", "info", table=tab)
    if what == "joints":
        from opencae.engine.core import REGISTRY
        if "joints" in REGISTRY:            # the motion commands (M1) own the detailed joint table
            return ctx.engine.execute("joints")
        names = {b.id: b.name for b in ctx.project.assembly.bodies}
        rows = [[j.name, j.kind, names.get(getattr(j, "parent", ""), getattr(j, "parent", "")),
                 names.get(getattr(j, "child", ""), getattr(j, "child", ""))] for j in ctx.project.assembly.joints]
        return Reply(f"{len(rows)} joint{'s' if len(rows) != 1 else ''}.", "info",
                     table=Table(["joint", "kind", "from", "to"], rows, "Joints"))
    for name in ("materials", "assumptions", "loads", "examples", "motors"):
        if what == name:
            rep = ctx.engine.execute(name)
            return rep
    raise CommandError(f"I cannot list '{what}'. Try: list components, list studies, list materials, "
                       f"list faces of <component>, list assumptions, list jobs, list loads.",
                       chips=["list components", "list studies"])


@command("info", "info {target}", "Everything known about a component, a study or the whole assembly.",
         ["info palm", "info left finger", "info assembly"], "Model", slots={"target": "component"})
def cmd_info(ctx, args, opts):
    s, p, us = ctx.session, ctx.project, ctx.units
    ts = ctx.resolve(args["target"], ("component", "study", "assembly", "all"))
    if len(ts) > 1:
        tab = components_table(ctx)
        keep = {t.name for t in ts}
        tab.rows = [r for r in tab.rows if r[0] in keep]
        return Reply(f"{len(tab.rows)} components.", "info", table=tab)
    t = ts[0]
    if t.kind == "study":
        st = p.study_by_id(t.id)
        rows = [["analysis", ANALYSIS_OF_TYPE.get(st.analysis.analysis_type, st.analysis.analysis_type)],
                ["components", ", ".join(s.bodies[b].name for b in st.analysis_body_ids() if b in s.bodies)],
                ["supports", ", ".join(c.name or c.kind for c in st.constraints if not c.suppressed) or "none"],
                ["loads", ", ".join(x.name or x.kind for x in st.loads if not x.suppressed) or "none"],
                ["mesh", f"{st.mesh.stats.get('elements', st.mesh.stats.get('n_elements', '?'))} elements"
                 if st.mesh.file else "not meshed"],
                ["results", "solved" if st.results.completed else "none"],
                ["notes", st.notes or ""]]
        return Reply(f"Study {st.name}.", "info", table=Table(["item", "value"], rows))
    b = ctx.body(t)
    ext = np.asarray(b.bbox[1]) - np.asarray(b.bbox[0])
    mat = _material_of(ctx, t.id)
    rows = [["size", " x ".join(f"{v:.4g}" for v in ext) + f" {us.length}"],
            ["volume", f"{b.volume:.6g} {us.length}³"], ["surface area", f"{b.area:.6g} {us.length}²"],
            ["faces", str(len(b.faces))],
            ["exact solid", "yes" if b.kind == "solid" and b.check and b.check.is_solid else "no"],
            ["material", mat.name if mat is not None else "none (assign material <m> to " + t.name + ")"]]
    if mat is not None and mat.density:
        vol_m3 = b.volume / us.length_from_si ** 3
        rows.append(["mass", f"{mat.density * vol_m3:.6g} kg (density {mat.density:g} kg/m³ x volume)"])
    if t.data.get("rigid_body"):
        rows.append(["in the mechanism", "grounded (fixed to the world)" if t.data.get("grounded") else "moving body"])
    used = [st.name for st in p.studies if t.id in st.analysis_body_ids()]
    rows.append(["studies", ", ".join(used) or "none"])
    return Reply(f"{t.name}.", "info", table=Table(["item", "value"], rows, t.name),
                 chips=[f"faces of {t.name}", f"run structural on {t.name}"],
                 data={"name": t.name, "id": t.id, "volume": float(b.volume), "faces": len(b.faces),
                       "material": mat.name if mat is not None else None})


@command("rename", "rename {a} to {b}", "Rename a component or a study.",
         ["rename left finger to finger A", "rename structural – Palm to palm check"], "Model",
         slots={"a": "component"})
def cmd_rename(ctx, args, opts):
    new = args["b"].strip().strip("\"'")
    if not new:
        raise CommandError("Rename it to what?")
    t = ctx.one(args["a"], ("component", "study"))
    p = ctx.project
    if t.kind != "study" and any(x.name.lower() == new.lower() and x.id != t.id
                                 for x in R.component_targets(ctx.session)):
        raise CommandError(f"Another component is already called '{new}'.")
    ctx.save_point(f"rename {t.name}")
    if t.kind == "study":
        ctx.session.rename_study(t.id, new)
    else:
        p.geometry.body_names[t.id] = new
        if t.id in ctx.session.bodies:
            ctx.session.bodies[t.id].name = new
        for c in p.assembly.components:
            if c.body_id == t.id:
                rb = p.assembly.body_of_component(c.id)
                if rb is not None and rb.name == c.name:
                    rb.name = new
                c.name = new
    ctx.engine.emit("changed", "names")
    return Reply(f"{t.name} is now called {new}.", data={"old": t.name, "new": new})


@command("select", "select {target}", "Choose the components the next commands and the view work on.",
         ["select left finger", "select palm and left finger", "select assembly"], "Model",
         slots={"target": "component"})
def cmd_select(ctx, args, opts):
    ts = ctx.resolve(args["target"])
    ctx.engine.selection = [t.id for t in ts]
    ctx.engine.emit("selection", list(ctx.engine.selection))
    names = ", ".join(t.name for t in ts)
    return Reply(f"Selected {names}.", chips=[f"info {ts[0].name}", f"run structural on {ts[0].name}"],
                 data={"selection": [t.name for t in ts], "ids": [t.id for t in ts]})


def set_hidden(ctx, targets: list, hidden: bool) -> Reply:
    g = ctx.project.geometry
    ids = [t.id for t in targets]
    g.hidden_bodies = [b for b in g.hidden_bodies if b not in ids] + (ids if hidden else [])
    ctx.engine.emit("changed", "visibility")
    names = ", ".join(t.name for t in targets)
    return Reply(f"{names} {'hidden' if hidden else 'shown'}.",
                 chips=[f"{'show' if hidden else 'hide'} {targets[0].name}"],
                 data={"hidden": list(g.hidden_bodies)})


@command("hide", "hide {target}", "Hide components in the view (show <component> brings them back).",
         ["hide palm", "hide left finger and right finger"], "Model", slots={"target": "component"})
def cmd_hide(ctx, args, opts):
    return set_hidden(ctx, ctx.resolve(args["target"]), True)
