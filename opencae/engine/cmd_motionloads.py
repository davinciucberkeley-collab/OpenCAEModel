"""Commands: structural analysis of components under the loads of a motion result, and the motor's effect.

    run structural on <component|assembly> with motion loads [at peak|<t>]   [study=<motion study>]
    motion loads [on <component|assembly>] [at peak|<t>]                      [study=<motion study>]
    motor impact [of <motor>] [at peak|<t>]                                   [study=<motion study>]

The loads come from the motion result (``opencae.assembly.motion_loads``); a load is never assumed. What can be
missing goes through ``ctx.assume`` (recorded, labelled): the material of a component, the mount face of a grounded
component, and which motion study to use when several have results.
"""
from __future__ import annotations

import re

import numpy as np

from opencae.assembly import motion_loads as ml
from opencae.engine.core import CommandError, Reply, Table, command

DEFAULT_MATERIAL = "Aluminium 6061-T6"
_WHEN_HELP = "use 'at peak' or a time such as 'at 0.05s' / 'at 50ms'"


# ------------------------------------------------------------------------------------------------ helpers
def _parse_when(ctx, text) -> object:
    if not text or str(text).strip().lower() in ("peak", "the peak", "max"):
        return "peak"
    s = str(text).strip().lower().removeprefix("t=").strip()
    q = getattr(ctx, "quantity", None)
    if q is not None:
        try:
            return float(q(s, "time", "s"))
        except Exception:  # noqa: BLE001 - fall back to the local parser
            pass
    m = re.fullmatch(r"([-+0-9.eE]+)\s*(ms|s)?", s)
    if not m:
        raise CommandError(f"'{text}' is not a time: {_WHEN_HELP}")
    v = float(m.group(1))
    return v * 1e-3 if m.group(2) == "ms" else v


def _mbd_studies(project) -> list:
    return [s for s in project.studies if s.analysis.analysis_type == "mbd"]


def _has_result(session, st) -> bool:
    rs = getattr(st, "results", None)
    return bool(rs and rs.directory and (session.data_dir / rs.directory / "mbd.json").exists())


def _pick_study(ctx, opts):
    project, session = ctx.project, ctx.session
    studies = _mbd_studies(project)
    if not studies:
        raise CommandError("the project has no motion study: define joints and drivers, then 'run motion'")
    want = (opts or {}).get("study")
    if want:
        key = want.strip().lower()
        hits = [s for s in studies if s.id == want or s.name.lower() == key] or \
               [s for s in studies if s.name.lower().startswith(key + " ") or s.name.lower().startswith(key)] or \
               [s for s in studies if key in s.name.lower()]
        if len(hits) != 1:
            raise CommandError(f"motion study '{want}' " + ("is ambiguous" if hits else "not found") + ": "
                               + ", ".join(s.name for s in studies),
                               chips=[f"motion loads study=\"{s.name}\"" for s in studies])
        return hits[0]
    active = project.study
    if active.analysis.analysis_type == "mbd":
        return active
    solved = [s for s in studies if _has_result(session, s)]
    if len(studies) == 1:
        return studies[0]
    pool = solved or studies
    if len(pool) == 1:
        return pool[0]
    name = ctx.assume("motion study", "motion loads", pool[-1].name, "",
                      f"{len(pool)} motion studies could be used; the last one "
                      + ("with a result" if solved else "defined") + " is taken",
                      choices=[s.name for s in pool])
    return next((s for s in pool if s.name == name), pool[-1])


def _result(ctx, st):
    from opencae.mbd.results import MBDResult
    session = ctx.session
    if _has_result(session, st):
        return MBDResult.load(session.data_dir / st.results.directory), False
    from opencae.mbd import run_study
    try:
        return run_study(ctx.project, st, data_dir=session.data_dir), True
    except Exception as exc:  # noqa: BLE001 - shown as is
        raise CommandError(f"the motion study '{st.name}' could not be run: {exc}") from exc


def _components(ctx, text):
    if not text or text.strip().lower() in ("assembly", "all", "everything", "the assembly"):
        return "all"
    asm = ctx.project.assembly
    out = []
    resolve = getattr(ctx, "resolve", None)
    if resolve is not None:
        try:
            for tg in resolve(text, kinds=("component", "body", "assembly", "all")):
                if tg.kind in ("assembly", "all"):
                    return "all"
                out.append(tg.id)
            ml._resolve_bodies(asm, out)
            return out
        except ml.MotionLoadsError:
            out = []
        except (CommandError, AttributeError, TypeError):
            raise
    names = [n.strip() for n in re.split(r",| and ", text) if n.strip()]
    try:
        ml._resolve_bodies(asm, names)
    except ml.MotionLoadsError as exc:
        raise CommandError(str(exc), chips=[f"motion loads on {b.name}" for b in asm.bodies]) from exc
    return names


def _material_named(project, text):
    from opencae.materials.library import builtin_materials
    key = text.lower()
    pool = list(project.materials) + [m for m in builtin_materials() if m.id not in {x.id for x in project.materials}]
    hit = next((m for m in pool if m.name.lower() == key), None) or \
        next((m for m in pool if "6061" in key and "6061" in m.name), None) or \
        next((m for m in pool if key in m.name.lower()), None)
    if hit is not None and hit not in project.materials:
        project.materials.append(hit)
    return hit


def _ensure_materials(ctx, mstudy, comps) -> list:
    """Components without a material get one through ctx.assume (never silently)."""
    project = ctx.project
    asm = project.assembly
    made = []
    for rb in (asm.bodies if comps == "all" else ml._resolve_bodies(asm, comps)):
        for cid in rb.component_ids:
            c = asm.component(cid)
            if c is None or project.material_for_body(c.body_id, mstudy) is not None:
                continue
            val = ctx.assume("material", c.name, DEFAULT_MATERIAL, "",
                             "no material was assigned; a common structural default")
            mat = _material_named(project, str(val))
            if mat is None:
                raise CommandError(f"material '{val}' is not in the library", chips=["materials"])
            project.assign_material(c.body_id, mat.id, mstudy)
            made.append(f"material of {c.name} = {mat.name}")
    return made


def _cases(ctx, mstudy, res, when, comps):
    try:
        cases = ml.load_cases(ctx.project, mstudy, res, when, comps, bodies=ctx.session.bodies)
    except ml.MotionLoadsError as exc:
        raise CommandError(str(exc)) from exc
    for c in cases:  # a grounded component's mount is a choice of the tool: recorded as an assumption
        if c["support"]["kind"] == "ground":
            faces = ", ".join(str(f["index"] + 1) for f in c["support"]["faces"])
            ctx.assume("support", c["body"]["name"], f"fixed on face {faces}", "",
                       f"it is grounded (no joint toward ground): the {c['support']['why']}")
    return cases


def _fmt(v, nd=4):
    return "-" if v is None or (isinstance(v, float) and not np.isfinite(v)) else f"{v:.{nd}g}"


# ------------------------------------------------------------------------------------------------ commands
@command("run structural with motion loads",
         ["run structural on {target} with motion loads [at {when}]"],
         "Structural check of a component (or every component) under the loads of the motion result: joint "
         "reactions, applied loads, the motor's reaction torque, gravity and inertia at one instant",
         ["run structural on left finger with motion loads at peak", "run structural on assembly with motion loads",
          "run structural on palm with motion loads at 0.05s study=C"],
         group="Run", heavy=True,
         options={"study": "the motion study to take the loads from (default: the active / last solved one)",
                  "divisions": "elements across the thinnest dimension (default 2, coarse)"},
         slots={"target": "target", "when": "time"})
def run_structural_motion_cmd(ctx, args, opts):
    mstudy = _pick_study(ctx, opts)
    res, ran = _result(ctx, mstudy)
    when = _parse_when(ctx, args.get("when") or args.get("time"))
    comps = _components(ctx, args.get("target"))
    mats = _ensure_materials(ctx, mstudy, comps)
    cases = _cases(ctx, mstudy, res, when, comps)
    if not cases:
        raise CommandError("no component to analyse (motor-only bodies are analysed with their stator)")
    try:
        studies = ml.make_studies(ctx.project, ctx.session, cases, mesh_divisions=int(opts.get("divisions", 2)))
    except ml.MotionLoadsError as exc:
        raise CommandError(str(exc)) from exc

    def work(job, lock):
        return ml.assembly_report(ctx.project, ctx.session, studies, lock=lock)

    def finish(table):
        failed = [r for r in table.rows if str(r[6]).startswith("failed")]
        lines = [f"Structural check under the motion loads of '{mstudy.name}'"
                 + (" (the motion study was run first)" if ran else "") + ":"]
        for r in table.rows:
            lines.append(f"  {r[0]} ({r[1]}): max von Mises {_fmt(r[2])} MPa, safety factor {_fmt(r[3], 3)}, max "
                         f"displacement {_fmt(r[4])} mm, equilibrium residual {_fmt(r[5], 2)} %, {r[6]}")
        if mats:
            lines.append("Materials assumed: " + "; ".join(mats))
        kind = "err" if failed and len(failed) == len(table.rows) else "warn" if failed else "ok"
        chips = [f"show stress on {r[0]}" for r in table.rows[:3]] + ["report"]
        if ml.motors_of(ctx.project.assembly):
            chips.append("motor impact")
        return Reply("\n".join(lines), kind=kind, table=table, chips=chips,
                     data={"studies": [s.id for s in studies], "motion_study": mstudy.name,
                           "rows": [list(r) for r in table.rows],
                           "fea": {s.id: s.transfer.get("fea") for s in studies}})

    return _heavy(ctx, f"structural with motion loads ({len(studies)} component(s))", work, finish,
                  study=", ".join(s.name for s in studies))


def _heavy(ctx, title, work, finish, study=""):
    """Run ``work`` as a job through the engine's runner when there is one (the runner holds the solver lock for
    the whole job, so the solves inside must not take it again: ``lock=False``); else directly, each solve taking
    the lock itself."""
    run = getattr(ctx, "run", None)
    if run is None:
        return finish(work(None, True))

    def fin(job):
        if job.status != "done":
            return Reply(f"{title} did not finish: {job.error or job.status}", kind="err")
        return finish(job.result)
    return run(title, lambda job: work(job, False), fin, kind="structural", study=study)


@command("motion loads",
         ["motion loads [at {when}]", "motion loads on {target} [at {when}]"],
         "Table of the structural load cases taken from the motion result (support, loads, expected support "
         "reaction, balance) without solving",
         ["motion loads", "motion loads at 0.05s", "motion loads on palm at peak study=C"],
         group="Motion", options={"study": "the motion study to take the loads from"},
         slots={"target": "target", "when": "time"})
def motion_loads_cmd(ctx, args, opts):
    mstudy = _pick_study(ctx, opts)
    res, ran = _result(ctx, mstudy)
    when = _parse_when(ctx, args.get("when"))
    cases = _cases(ctx, mstudy, res, when, _components(ctx, args.get("target")))
    rows = []
    for c in cases:
        e = c["expected_support"]
        rows.append([c["body"]["name"], c["time_s"], c["time_rule"],
                     (c["support"]["joint"] or "mount") + " (face "
                     + ", ".join(str(f["index"] + 1) for f in c["support"]["faces"]) + ")",
                     "; ".join(f"{ld['name']} |F| {np.linalg.norm(ld['force_N']):.3g} N |M| "
                               f"{np.linalg.norm(ld['moment_Nm']):.3g} N m" for ld in c["loads"]) or "-",
                     "yes" if c["body_load"]["applied"] else "no",
                     float(np.linalg.norm(e["force_N"])), float(np.linalg.norm(e["moment_Nm"])),
                     c["mbd_balance"]["residual_pct"]])
    table = Table(["component", "t (s)", "instant", "support", "loads", "gravity/inertia", "support |F| (N)",
                   "support |M| (N m)", "balance residual (%)"], rows,
                  title=f"Load cases from '{mstudy.name}'")
    return Reply(f"{len(cases)} load case(s) from the motion study '{mstudy.name}'"
                 + (" (run first)" if ran else "") + ". Nothing was assumed for the loads: they are the motion "
                 "result's joint reactions, applied loads, motor reaction and body loads.", kind="info", table=table,
                 chips=["run structural on assembly with motion loads"], data={"cases": cases})


@command("motor impact",
         ["motor impact [at {when}]", "motor impact of {motor} [at {when}]"],
         "Effect of the motor system on the component that carries it: its structural case with and without the "
         "motor's reaction torque and mass (delta of max stress and displacement)",
         ["motor impact", "motor impact at peak", "motor impact of left motor study=C"],
         group="Motion", heavy=True, options={"study": "the motion study to take the loads from"},
         slots={"motor": "motor", "when": "time"})
def motor_impact_cmd(ctx, args, opts):
    if not ml.motors_of(ctx.project.assembly):
        return Reply("There is no motor in the assembly, so there is no motor system to compare. Assign one first.",
                     kind="info", chips=["assign motor <component>", "motors"],
                     data={"motor_present": False, "delta_max_von_mises_MPa": 0.0, "delta_max_displacement_mm": 0.0})
    mstudy = _pick_study(ctx, opts)
    res, ran = _result(ctx, mstudy)
    when = _parse_when(ctx, args.get("when"))
    stator = ml.mget(ml.motors_of(ctx.project.assembly)[0], "stator_body")
    _ensure_materials(ctx, mstudy, [stator])
    def work(job, lock):
        try:
            return ml.motor_impact(ctx.project, ctx.session, mstudy, res, when, args.get("motor"), lock=lock)
        except ml.MotionLoadsError as exc:
            raise CommandError(str(exc)) from exc
    return _heavy(ctx, "motor impact", work, _impact_reply)


def _impact_reply(out):
    a, b = out["with"], out["without"]
    table = Table(["case", "max von Mises (MPa)", "max displacement (mm)", "equilibrium residual (%)", "status"],
                  [["with the motor", a["max_von_mises_MPa"], a["max_displacement_mm"],
                    a["equilibrium"]["residual_pct"], a["status"]],
                   ["without the motor", b["max_von_mises_MPa"], b["max_displacement_mm"], None,
                    b["status"] + " (comparison case)"],
                   ["delta", out["delta_max_von_mises_MPa"], out["delta_max_displacement_mm"], None, ""]],
                  title=f"Motor impact on {out['stator_body']['name']} at t = {out['time_s']:g} s")
    pct = out["delta_pct"]
    text = (f"Motor '{out['motor']['name']}' on {out['stator_body']['name']} (t = {out['time_s']:g} s, reaction "
            f"torque {out['motor']['reaction_torque_Nm']:.4g} N m, motor mass {out['motor']['mass_kg']:.4g} kg): "
            f"max von Mises {_fmt(a['max_von_mises_MPa'])} MPa with the motor vs {_fmt(b['max_von_mises_MPa'])} MPa "
            f"without ({_fmt(pct['von_mises'], 3)} %), max displacement {_fmt(a['max_displacement_mm'])} mm vs "
            f"{_fmt(b['max_displacement_mm'])} mm ({_fmt(pct['displacement'], 3)} %). " + out["note"])
    return Reply(text, kind="ok", table=table, data=out,
                 chips=[f"show stress on {out['stator_body']['name']}", "report"])
