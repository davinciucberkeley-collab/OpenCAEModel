"""Result commands: results, show, report, export csv. Every number comes from the stored solver results."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from opencae.engine.assumptions import conditional_label
from opencae.engine.cmd_run import numbers_text, study_numbers
from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.engine import ANALYSIS_OF_TYPE, FIELDS, resolve_path, safe_name
from opencae.ui.commands import grammar as G

# what "show <field>" means: field word -> (analysis kinds that have it, result key, label, unit kind)
FIELD_KEYS = {"stress": (("structural",), "S_vm", "von Mises stress", "stress"),
              "displacement": (("structural",), "U_mag", "displacement", "displacement"),
              "strain": (("structural",), "E_eqv", "equivalent strain", "strain"),
              "principal": (("structural",), "S_p1", "max principal stress", "stress"),
              "temperature": (("thermal", "fluid"), "T", "temperature", "temperature"),
              "mach": (("fluid",), "Mach", "Mach number", "mach"),
              "density": (("fluid",), "rho", "density", "density"),
              "velocity": (("fluid",), "V_mag", "velocity", "velocity"),
              "pressure": (("fluid",), "P", "pressure", "pressure_si")}


def _field_word(text: str) -> str:
    w = text.strip().lower()
    if w in FIELDS or w in FIELD_KEYS:
        return w
    for key, syn in G.SHOW_WORDS.items():
        if w == key or w in syn:
            return key
    return ""


def _solved(ctx, st) -> bool:
    return bool(st.results.completed)


def _studies_of(ctx, text: str) -> list:
    """Studies named by ``text``: a study name, or a component (every study that analyses it)."""
    p = ctx.project
    ts = ctx.resolve(text, ("study", "component", "assembly", "all"))
    out = []
    for t in ts:
        if t.kind == "study":
            out.append(p.study_by_id(t.id))
        else:
            out += [st for st in p.studies if t.id in st.analysis_body_ids()]
    seen, uniq = set(), []
    for st in out:
        if st is not None and st.id not in seen:
            seen.add(st.id)
            uniq.append(st)
    return uniq


def results_row(ctx, st) -> list:
    p = ctx.project
    a = ANALYSIS_OF_TYPE.get(st.analysis.analysis_type, st.analysis.analysis_type)
    if not st.results.completed:
        return [st.name, a, "", "no results", ""]
    current = True if a == "motion" else p.results_are_current(st)
    key = "see: explain motion / run kinematics" if a == "motion" else numbers_text(study_numbers(ctx, st))
    live = ctx.conditional(st)
    state = ("solved" if current else "out of date (the set-up changed since it was solved)")
    if live and current:
        state = "solved (conditional)"
    return [st.name, a, key, state, ", ".join(x.id for x in live) or "none"]


@command("results", "results [{study}]", "The key numbers of the solved studies (all, one study, or the studies "
         "of a component).", ["results", "results left finger", "results structural – Palm"], "Results",
         slots={"study": "study"})
def cmd_results(ctx, args, opts):
    p = ctx.project
    studies = _studies_of(ctx, args["study"]) if isinstance(args.get("study"), str) else list(p.studies)
    rows = [results_row(ctx, st) for st in studies]
    solved = [st for st in studies if st.results.completed]
    if not solved:
        return Reply("Nothing has been solved yet" + (" for that" if args.get("study") else "") + ".", "info",
                     table=Table(["study", "analysis", "key results", "state", "assumptions"], rows) if rows else None,
                     chips=["run structural on assembly"], data={"rows": rows, "solved": []})
    txt = f"{len(solved)} of {len(studies)} stud{'ies' if len(studies) != 1 else 'y'} solved."
    if len(studies) == 1:
        st = studies[0]
        live = ctx.conditional(st)
        txt = f"{st.name}: {rows[0][2]}. State: {rows[0][3]}."
        if live:
            txt += f" Conditional result, {conditional_label(live)}."
    data = {"rows": rows, "solved": [st.name for st in solved]}
    if len(studies) == 1 and ANALYSIS_OF_TYPE.get(studies[0].analysis.analysis_type) != "motion":
        data.update(study_numbers(ctx, studies[0]))
    return Reply(txt, "info", table=Table(["study", "analysis", "key results", "state", "assumptions"], rows,
                                         "Results"), chips=["report", "export csv", "assumptions"], data=data)


def _pick_study(ctx, field: str, target_text: str):
    """The solved study to show a field of: on the named component (or study), else the active study, else the
    latest solved study that has the field."""
    p = ctx.project
    kinds = FIELD_KEYS.get(field, ((), "", "", ""))[0]
    pool = _studies_of(ctx, target_text) if target_text else [p.study] + list(reversed(p.studies))
    fit = [st for st in pool if st.results.completed and
           (not kinds or ANALYSIS_OF_TYPE.get(st.analysis.analysis_type) in kinds)]
    if not fit:
        where = f" on {target_text}" if target_text else ""
        need = " or ".join(kinds) or "solved"
        first = kinds[0] if kinds else "structural"
        raise CommandError(f"No results to show: there is no {field} result{where} yet (it comes from a {need} "
                           f"run). Run it first.",
                           chips=[f"run {first} on {target_text or 'assembly'}"])
    return fit[0]


@command("show", "show {what} [on {target}]", "Show a result field (stress, displacement, temperature, "
         "frequency, …) with its extreme values, or bring a hidden component back.",
         ["show stress on left finger", "show displacement", "show temperature on palm", "show frequency on palm",
          "show left finger"], "Results", slots={"what": "field", "target": "component"})
def cmd_show(ctx, args, opts):
    s, us = ctx.session, ctx.units
    what = args["what"]
    target_text = args.get("target") if isinstance(args.get("target"), str) else ""
    field = _field_word(what)
    if not field:
        try:
            ts = ctx.resolve(what if not target_text else f"{what} on {target_text}")
        except CommandError:
            raise CommandError(f"'{what}' is neither a result field nor a component. Fields: "
                               f"{', '.join(FIELD_KEYS)}, frequency, mesh, results.",
                               chips=["show stress", "show displacement", "list components"])
        from opencae.engine.cmd_model import set_hidden
        return set_hidden(ctx, ts, False)
    if field == "results":
        return cmd_results(ctx, {"study": target_text} if target_text else {}, opts)
    if field == "mesh":
        from opencae.engine.cmd_mesh import cmd_mesh_info
        ctx.engine.view = {"field": "mesh"}
        ctx.engine.emit("view", dict(ctx.engine.view))
        return cmd_mesh_info(ctx, {}, opts)
    if field == "frequency":
        pool = _studies_of(ctx, target_text) if target_text else [ctx.project.study] + list(reversed(ctx.project.studies))
        fit = [st for st in pool if st.results.completed and st.analysis.analysis_type == "modal"]
        if not fit:
            raise CommandError("There is no modal result to show. Run it first.",
                               chips=[f"run modal on {target_text or 'assembly'}"])
        st = fit[0]
        n = study_numbers(ctx, st)
        rows = [[i + 1, f, "rigid-body motion" if i < n.get("rigid_modes", 0) else ""]
                for i, f in enumerate(n.get("frequencies_hz") or [])]
        live = ctx.conditional(st)
        ctx.engine.view = {"field": "frequency", "study": st.id}
        ctx.engine.emit("view", dict(ctx.engine.view))
        return Reply(f"{st.name}: {numbers_text(n)}." +
                     (f" Conditional result, {conditional_label(live)}." if live else ""), "info",
                     table=Table(["mode", "frequency Hz", "note"], rows, "Natural frequencies"),
                     data={**n, "assumption_ids": [a.id for a in live]})
    if field not in FIELD_KEYS:
        raise CommandError(f"'{what}' cannot be shown from the command line yet. Fields: "
                           f"{', '.join(FIELD_KEYS)}, frequency, mesh, results.")
    st = _pick_study(ctx, field, target_text)
    kinds, key, label, unit_kind = FIELD_KEYS[field]
    mesh, rs = s.load_study_results(st.id)
    if rs is None or mesh is None:
        raise CommandError(f"The stored results of {st.name} could not be read. Run it again.")
    if key not in rs.available():
        raise CommandError(f"The results of {st.name} do not contain the {label}. Available: "
                           f"{', '.join(rs.available()[:8])}.")
    from opencae.postprocessing.summary import unit_for
    v = np.asarray(rs.quantity(key), float)
    part = _part_in_mesh(ctx, mesh, target_text)
    if part is not None:                 # one part of a multi-part (bonded) study: only its own nodes
        nodes = _part_nodes(mesh, part.id)
        vv = np.full_like(v, np.nan)
        vv[nodes] = v[nodes]
        v = vv
    i, j = int(np.nanargmax(v)), int(np.nanargmin(v))
    unit = unit_for(unit_kind, us)
    tiny = 1e-9 * max(float(np.abs(mesh.nodes).max()), 1e-30)
    at = ", ".join(f"{0.0 if abs(float(c)) < tiny else float(c):.4g}" for c in mesh.nodes[i])
    live = ctx.conditional(st)
    current = ctx.project.results_are_current(st)
    where = f"{part.name} (in {st.name})" if part is not None else st.name
    txt = (f"{label.capitalize()} of {where}: max {float(v[i]):.5g} {unit} at ({at}) {us.length}, "
           f"min {float(v[j]):.5g} {unit}.")
    if part is not None and key == "S_vm":
        m = ctx.project.material_for_body(part.id, st)
        if m is not None and m.yield_strength:
            sf = m.yield_strength * us.stress_from_si / float(v[i])
            txt += f" Safety factor of {part.name} against its own yield ({m.name}): {sf:.3g}."
    if not current:
        txt += " These results are out of date: the set-up changed since they were solved."
    if live:
        txt += f" Conditional result, {conditional_label(live)}."
    ctx.engine.view = {"field": field, "key": key, "study": st.id}
    ctx.engine.emit("view", dict(ctx.engine.view))
    return Reply(txt, "info" if current else "warn", chips=["report", "results"],
                 data={"field": field, "key": key, "study": st.name, "study_id": st.id, "max": float(v[i]),
                       "min": float(v[j]), "unit": unit, "max_at": [float(c) for c in mesh.nodes[i]],
                       "current": current, "assumption_ids": [a.id for a in live]})


def _part_in_mesh(ctx, mesh, target_text: str):
    """The component named, when it is one of several parts in this mesh; else None."""
    if not target_text or len(getattr(mesh, "body_ids", []) or []) < 2:
        return None
    try:
        t = ctx.one(target_text)
    except Exception:  # noqa: BLE001 - a study name, not a component
        return None
    return t if t.id in mesh.body_ids else None


def _part_nodes(mesh, body_id: str) -> np.ndarray:
    els = mesh.body_elements(body_id)
    return np.unique(np.asarray(mesh.elements)[els].ravel()) if len(els) else np.zeros(0, dtype=np.int64)


@command("stress by part", ["stress by part [{study}]", "stresses by part [{study}]"],
         "Maximum von Mises stress of every part of a solved multi-part study, where it is, and each part's safety "
         "factor against its own material's yield", ["stress by part"], "Results", slots={"study": "study"})
def cmd_stress_by_part(ctx, args, opts):
    s, us, p = ctx.session, ctx.units, ctx.project
    text = args.get("study") if isinstance(args.get("study"), str) else ""
    st = _pick_study(ctx, "stress", text)
    mesh, rs = s.load_study_results(st.id)
    if rs is None or mesh is None:
        raise CommandError(f"The stored results of {st.name} could not be read. Run it again.")
    key = FIELD_KEYS["stress"][1]
    v = np.asarray(rs.quantity(key), float)
    d = np.asarray(rs.quantity(FIELD_KEYS["displacement"][1]), float) if FIELD_KEYS["displacement"][1] in \
        rs.available() else None
    from opencae.postprocessing.summary import unit_for
    su, lu = unit_for("stress", us), us.length
    rows = []
    for bid in mesh.body_ids:
        nodes = _part_nodes(mesh, bid)
        if not len(nodes):
            continue
        k = nodes[int(np.nanargmax(v[nodes]))]
        m = p.material_for_body(bid, st)
        sf = (m.yield_strength * us.stress_from_si / float(v[k])) if (m and m.yield_strength and v[k] > 0) else None
        name = s.bodies[bid].name if bid in s.bodies else bid
        rows.append([name, m.name if m else "none", round(float(v[k]), 4),
                     ", ".join(f"{float(c):.4g}" for c in mesh.nodes[k]),
                     round(sf, 3) if sf is not None else "no yield",
                     round(float(np.nanmax(d[nodes])), 5) if d is not None else "-"])
    rows.sort(key=lambda r: -r[2])
    low = [r for r in rows if isinstance(r[4], float)]
    txt = f"{st.name}: {len(rows)} parts."
    if low:
        w = min(low, key=lambda r: r[4])
        txt += (f" Lowest safety factor: {w[0]} ({w[4]:g}, {w[2]:g} {su} against the yield of {w[1]}). "
                "Peaks at sharp corners and at the edges of bonded faces depend on the mesh: compare medium and "
                "fine meshes before reading them as the part's strength.")
    return Reply(txt, "info", table=Table(["part", "material", f"max von Mises {su}", f"at ({lu})",
                                           "safety factor (own yield)", f"max displacement {lu}"], rows),
                 chips=["show stress", "report"], data={"rows": rows, "study": st.name})


def _one_solved_study(ctx, text: str):
    p = ctx.project
    if text:
        fit = [st for st in _studies_of(ctx, text) if st.results.completed]
        fit = [st for st in fit if st.analysis.analysis_type != "mbd"] or fit
        if not fit:
            raise CommandError(f"No solved study matches '{text}'.", chips=["results"])
    else:
        pool = [p.study] + list(reversed(p.studies))
        fit = [st for st in pool if st.results.completed and st.analysis.analysis_type != "mbd"]
        if not fit:
            raise CommandError("Nothing has been solved yet, so there is nothing to write.",
                               chips=["run structural on assembly"])
    st = fit[0]
    if st.analysis.analysis_type == "mbd":
        raise CommandError("Motion studies are reported by the motion commands (explain motion, run kinematics).")
    ctx.session.set_active_study(st.id)
    if ctx.session.results is None:
        raise CommandError(f"The stored results of {st.name} could not be read. Run it again.")
    return st


@command("report", "report [{study}]", "Write the HTML report of a solved study (assumptions included).",
         ["report", "report structural – Left finger", "report to=C:/out/finger.html"], "Results",
         options={"to": "file to write (default: the project's report folder)"}, slots={"study": "study"})
def cmd_report(ctx, args, opts):
    from opencae.postprocessing.report import write_report
    st = _one_solved_study(ctx, args["study"] if isinstance(args.get("study"), str) else "")
    s = ctx.session
    path = resolve_path(opts["to"]) if "to" in opts else s.data_dir / "report" / f"{safe_name(st.name)}.html"
    live = ctx.conditional(st)
    notes = st.notes or ""
    try:
        out = write_report(s, Path(path), notes=notes)
    except Exception as exc:  # noqa: BLE001
        raise CommandError(f"The report could not be written: {exc}")
    txt = f"Report of {st.name} written to {out}."
    if live:
        txt += f" It states that the result is conditional, {conditional_label(live)}."
    return Reply(txt, data={"path": str(out), "study": st.name, "assumption_ids": [a.id for a in live]})


@command("export csv", "export csv [{study}]", "Export the result table of a solved study (one row per node) "
         "as CSV.", ["export csv", "export csv left finger", "export csv to=C:/out/finger.csv"], "Results",
         options={"to": "file to write (default: the project's export folder)"}, slots={"study": "study"})
def cmd_export_csv(ctx, args, opts):
    from opencae.postprocessing.report import export_results
    st = _one_solved_study(ctx, args["study"] if isinstance(args.get("study"), str) else "")
    s = ctx.session
    path = resolve_path(opts["to"]) if "to" in opts else s.data_dir / "export" / f"{safe_name(st.name)}.csv"
    path = Path(path).with_suffix(".csv")
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        out = export_results(s, path)
    except Exception as exc:  # noqa: BLE001
        raise CommandError(f"The export failed: {exc}")
    return Reply(f"Results of {st.name} exported to {out} ({s.results.mesh.n_nodes} nodes; units "
                 f"{ctx.project.unit_system}).", data={"path": str(out), "study": st.name,
                                                        "nodes": int(s.results.mesh.n_nodes)})

