"""Run commands: ``run structural|thermal|modal|fluid|motion|kinematics|all on <component|assembly>``, status, stop.

A run finds or creates the study of the component, fills what is missing through the assumption ledger (material,
mesh, support, number of modes, cooling ...; a load or a heat input is never assumed), meshes, solves with the real
solver through the runner, and reports the numbers the solver wrote, with units. "on assembly" runs the structural /
thermal / modal analysis per component (one study per component) and returns one summary table.
Nothing is faked: a solver that is missing or fails is said so, with the reason.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from opencae.engine import resolve as R
from opencae.engine.assumptions import conditional_label, setter
from opencae.engine.cmd_loads import ASSUMED, add_convection, assume_support
from opencae.engine.cmd_material import assign_everywhere, default_material
from opencae.engine.cmd_mesh import ensure_mesh, mesh_is_current
from opencae.engine.core import REGISTRY, CommandError, NeedInput, Reply, Table, command
from opencae.engine.engine import ANALYSIS_OF_TYPE, note_conditional
from opencae.engine.services import HEAT_INPUTS, HEAT_SINKS, STRUCTURAL_SUPPORTS
from opencae.ui.commands import grammar as G

CCX_ANALYSES = ("structural", "thermal", "modal")
DEFAULT_MODES = 10
AMBIENT_C = 20.0                 # documented thermal default
FILM_W_M2K = 10.0                # documented thermal default: natural convection in air
FLUID_DEFAULT = "Air (20 °C)"
INLET_SPEED = 1.0                # m/s, documented fluid default (flagged prominently)
RE_TURBULENT = 5e5               # above this Reynolds number the default flow model is k-omega SST


@dataclass
class Plan:
    """One study ready to run (or the reason it cannot)."""
    analysis: str
    targets: list
    study: object = None
    skip: str = ""               # why it is not run ("no load given") - shown in the table, never hidden
    result: dict = field(default_factory=dict)

    @property
    def label(self) -> str:
        return self.targets[0].name if len(self.targets) == 1 else (self.study.name if self.study else "assembly")


# ------------------------------------------------------------------------------------------------ checks
def _stem(session) -> str:
    from pathlib import Path
    return Path(str(getattr(session, "path", "") or "")).stem


def need_ccx(ctx) -> None:
    be = ctx.session.backend
    if not be.executable():
        raise CommandError("CalculiX (ccx) is not installed, so this cannot run. Check the tools with: "
                           "opencae doctor", chips=["doctor"])
    if be.verified is False:
        raise CommandError("CalculiX failed its self-test, so it was not started. Check it with: opencae doctor",
                           chips=["doctor"])


def analysis_word(text: str) -> str:
    w = text.strip().lower()
    if w in R.ANALYSES:
        return w
    a = G.analysis_of(w)
    if a:
        return a
    raise CommandError(f"I do not know the analysis '{text}'. Use structural, thermal, modal, fluid, motion, kinematics "
                       f"or all.", chips=[f"run {a} on assembly" for a in ("structural", "modal")])


def default_targets(ctx) -> list:
    """`run structural` without "on ...": the selection, else the only component, else a question."""
    comps = R.component_targets(ctx.session)
    sel = [t for t in comps if t.id in ctx.engine.selection]
    if sel:
        return sel
    if len(comps) == 1:
        return comps
    if not comps:
        raise CommandError("The project has no components yet. Import geometry or open an example.",
                           chips=["examples"])
    exc = NeedInput("Run it on which component, or on the whole assembly?",
                    [f"{ctx.line} on {t.name}" for t in comps[:8]] + [f"{ctx.line} on assembly"], missing="target")
    exc.kind = "ambiguous"
    raise exc


# ------------------------------------------------------------------------------------------------ set-up
def ensure_material(ctx, study, targets: list) -> None:
    p = ctx.project
    for t in targets:
        if p.material_for_body(t.id, study) is not None:
            continue
        mat, why = default_material(ctx)
        pool = [m for m in p.materials if not m.validate()][:6]
        name = ctx.assume("material", t.name, mat.name, "", why,
                          [f'assign material "{m.name}" to {t.name}' for m in pool],
                          data={"bodies": [t.id]},
                          question=f"{t.name} has no material. Which one? The usual default is {mat.name}.")
        chosen = R.resolve_material(ctx.session, str(name), "")
        assign_everywhere(ctx, t.id, chosen)
        p.assign_material(t.id, chosen.id, study)


def _prepare_structural(ctx, plan: Plan) -> None:
    st = plan.study
    if not [x for x in st.loads if not x.suppressed]:
        plan.skip = "not run: no load given (a load is never assumed)"


def _prepare_modal(ctx, plan: Plan, opts: dict) -> None:
    st, label = plan.study, plan.label
    if "modes" in opts:
        try:
            n = int(float(opts["modes"]))
        except ValueError:
            raise CommandError(f"modes={opts['modes']} is not a whole number.")
        ctx.ledger.override("modes", study=st.id)
    else:
        n = int(ctx.assume("modes", label, DEFAULT_MODES, "", "the number of modes was not given; "
                           f"{DEFAULT_MODES} is the usual default", [f"{ctx.line} modes={DEFAULT_MODES}"],
                           data={"study": st.id},
                           question=f"How many vibration modes of {label}? The usual default is {DEFAULT_MODES}."))
    if not 1 <= n <= 200:
        raise CommandError("The number of modes must be between 1 and 200.")
    st.analysis.n_modes = n
    free = str(opts.get("support", "")).lower() in ("free", "free-free", "none")
    if free:
        st.constraints = [c for c in st.constraints if c not in ctx.supports(st)]
        ctx.ledger.override("modal support", study=st.id)
        return
    if ctx.supports(st):
        return
    sib = ctx.sibling(st, "structural")
    given = [c for c in ctx.supports(sib) if not c.name.endswith(ASSUMED)] if sib is not None else []
    if given:
        from opencae.project.model import new_id
        for c in given:
            c2 = copy.deepcopy(c)
            c2.id = new_id("bc")
            st.constraints.append(c2)
        ctx.notes.append(f"The supports of {sib.name} are used ({', '.join(c.name for c in given)}).")
        return
    ctx.assume("modal support", label, "free-free", "",
               "no support was given; the part vibrates unconstrained, so the first 6 modes are rigid-body "
               "motion near 0 Hz", [f"{ctx.line} support=free", f"fix {plan.targets[0].name} face largest"],
               data={"study": st.id},
               question=f"{label} has no support. Analyse it free (unconstrained), or fix a face first?")


def _prepare_thermal(ctx, plan: Plan) -> None:
    st, label = plan.study, plan.label
    temps = [c for c in st.constraints if not c.suppressed and c.kind == "temperature"]
    heat = [x for x in st.loads if not x.suppressed and x.kind in HEAT_INPUTS]
    sink = [x for x in st.loads if not x.suppressed and x.kind in HEAT_SINKS]
    if not heat and len(temps) < 2:
        plan.skip = "not run: no heat input given (a heat input is never assumed)"
        return
    if temps or sink:
        return
    T = float(ctx.assume("ambient temperature", label, AMBIENT_C, "°C",
                         "no fixed temperature or cooling was given; the part sits in still air",
                         [f"convection {plan.targets[0].name} h={FILM_W_M2K:g} T={AMBIENT_C:g}C"],
                         data={"study": st.id},
                         question=f"How does {label} lose its heat? The usual default is still air at "
                                  f"{AMBIENT_C:g} °C with h = {FILM_W_M2K:g} W/m²K on the outer faces."))
    h = float(ctx.assume("convection", label, FILM_W_M2K, "W/m²K",
                         "natural convection in air on the outer faces",
                         [f"convection {plan.targets[0].name} h={FILM_W_M2K:g} T={AMBIENT_C:g}C"],
                         data={"study": st.id}))
    add_convection(ctx, st, [ctx.body(t) for t in plan.targets], h, T, assumed=True)


def prepare(ctx, analysis: str, targets: list, opts: dict) -> Plan:
    """Find or create the study and fill what is missing. Assumptions and questions happen here, before any
    solver starts."""
    for t in targets:
        b = ctx.body(t)
        if b.kind != "solid":
            raise CommandError(f"{t.name} is a triangle surface, not an exact solid; it cannot be analysed. "
                               f"Import it as a solid (import <file> solid=yes).")
    st, _created = ctx.study_for(analysis, targets)
    plan = Plan(analysis, targets, st)
    if analysis == "structural":
        _prepare_structural(ctx, plan)
    elif analysis == "thermal":
        _prepare_thermal(ctx, plan)
    if plan.skip:
        return plan
    ensure_material(ctx, st, targets)
    ensure_mesh(ctx, st, plan.label, opts)
    if analysis == "structural" and not ctx.supports(st):
        assume_support(ctx, st, plan.targets)
    if analysis == "modal":
        _prepare_modal(ctx, plan, opts)
    return plan


@setter("modes")
def _set_modes(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    try:
        n = int(float(text))
    except ValueError:
        raise CommandError("Give the number of modes as a whole number, for example 12.")
    if st is None or not 1 <= n <= 200:
        raise CommandError("The number of modes must be between 1 and 200.")
    st.analysis.n_modes = n
    return n


@setter("modal support")
def _set_modal_support(ctx, a, text: str):
    if str(text).strip().lower() in ("free", "free-free", "none"):
        return "free-free"
    raise CommandError("To support the part instead of analysing it free, fix a face: "
                       f"fix {a.target} face <face>, then run the modal analysis again.",
                       chips=[f"fix {a.target} face largest"])


# ------------------------------------------------------------------------------------------------ solving
def solve_plan(ctx, plan: Plan, job, force: bool = False) -> None:
    """Mesh (when needed) and solve one study with the real solver; fills ``plan.result``. Failures are kept."""
    from opencae.boundary_conditions.resolve import ERROR
    s, st = ctx.session, plan.study
    res = plan.result
    try:
        s.set_active_study(st.id)
        if not force and s.project.results_are_current(st) and s.results is not None:
            res.update(ok=True, reused=True)
            return
        if not mesh_is_current(s):
            job.say(f"Meshing {plan.label}…")
            s.generate_mesh()
        res["elements"], res["nodes"] = int(s.mesh.n_elements), int(s.mesh.n_nodes)
        job.say(f"Solving {st.name}…")
        outcome, issues = s.run_solver(cancel=lambda: job.cancelled)
        errs = [i.message for i in issues if i.severity == ERROR]
        if outcome is None:
            res.update(ok=False, error="the set-up is not complete: " + "; ".join(errs[:3]))
        elif outcome.cancelled:
            res.update(ok=False, error="stopped")
        elif not outcome.success:
            why = "; ".join(outcome.errors[:2]) or f"the solver ended with code {outcome.returncode}"
            res.update(ok=False, error=f"the solver failed: {why}")
        else:
            res.update(ok=True, reused=False, wall_time_s=float(outcome.wall_time))
    except Exception as exc:  # noqa: BLE001 - reported in the reply and the table
        res.update(ok=False, error=f"{type(exc).__name__}: {exc}")


def safety_factor(ctx, study, vm: Optional[float]) -> tuple:
    """(safety factor vs yield or None, note). Never invented: without a yield strength it is not evaluated."""
    if not vm or vm <= 0:
        return None, "not evaluated"
    us, p = ctx.units, ctx.project
    ys = []
    for b in study.analysis_body_ids():
        m = p.material_for_body(b, study)
        if m is None or not m.yield_strength:
            return None, f"not evaluated ({m.name if m is not None else 'no material'} has no yield strength)"
        ys.append(m.yield_strength * us.stress_from_si)
    return min(ys) / vm, ""


def study_numbers(ctx, study) -> dict:
    """The key numbers of a solved study, read from what the solver wrote (``study.results.summary``)."""
    sm = study.results.summary or {}
    us = ctx.units
    atype = study.analysis.analysis_type
    out: dict = {"study": study.name, "study_id": study.id, "analysis": ANALYSIS_OF_TYPE.get(atype, atype),
                 "solver": study.results.solver_version}
    if atype == "modal":
        fr = [float(f) for f in sm.get("frequencies_hz") or []]
        top = max(fr) if fr else 0.0
        free = not [c for c in study.constraints if not c.suppressed and c.kind in STRUCTURAL_SUPPORTS]
        # an unsupported part has up to 6 rigid-body modes, which the solver returns as (numerically) zero
        rigid = [f for f in fr[:6] if f < 1e-3 * top] if free else []
        elastic = fr[len(rigid):]
        out.update(frequencies_hz=fr, rigid_modes=len(rigid),
                   first_frequency_hz=elastic[0] if elastic else None)
    elif atype.startswith("thermal_") and atype != "thermal_stress":
        out.update(max_temperature_C=sm.get("max_temperature"), min_temperature_C=sm.get("min_temperature"),
                   heat_input_W=sm.get("heat_input_W"))
    elif atype.startswith("cfd"):
        out.update(max_velocity_m_s=sm.get("max_velocity"), min_pressure_Pa=sm.get("min_pressure"),
                   max_pressure_Pa=sm.get("max_pressure"))
    else:
        vm = sm.get("max_von_mises_nodal")
        sf, sf_note = safety_factor(ctx, study, vm)
        out.update(max_von_mises=vm, max_displacement=sm.get("max_displacement"), safety_factor=sf,
                   safety_factor_note=sf_note, stress_unit=us.stress, length_unit=us.length,
                   max_von_mises_location=sm.get("max_von_mises_location"))
    return out


def numbers_text(n: dict) -> str:
    a = n.get("analysis")
    if a == "modal":
        fr = n.get("frequencies_hz") or []
        if not fr:
            return "no frequencies were returned"
        txt = (f"first natural frequency {n['first_frequency_hz']:.5g} Hz" if n.get("first_frequency_hz")
               else "no elastic mode in the requested range")
        txt += f" ({len(fr)} modes from {min(fr):.4g} to {max(fr):.5g} Hz"
        if n.get("rigid_modes"):
            txt += f"; the first {n['rigid_modes']} are rigid-body motion near 0 Hz"
        return txt + ")"
    if a == "thermal":
        return (f"max temperature {n['max_temperature_C']:.5g} °C, min temperature "
                f"{n['min_temperature_C']:.5g} °C")
    if a == "fluid":
        return (f"max velocity {n['max_velocity_m_s']:.5g} m/s, pressure {n['min_pressure_Pa']:.5g} to "
                f"{n['max_pressure_Pa']:.5g} Pa")
    vm, u, sf = n.get("max_von_mises"), n.get("max_displacement"), n.get("safety_factor")
    parts = []
    if vm is not None:
        parts.append(f"max von Mises stress {vm:.5g} {n['stress_unit']}")
    if u is not None:
        parts.append(f"max displacement {u:.5g} {n['length_unit']}")
    parts.append(f"safety factor against yield {sf:.4g}" if sf is not None
                 else f"safety factor {n.get('safety_factor_note') or 'not evaluated'}")
    return ", ".join(parts)


def _assumption_ids(ctx, study) -> list:
    return [a.id for a in ctx.conditional(study)]


def _columns(ctx, analysis: str) -> list:
    us = ctx.units
    if analysis == "modal":
        return ["component", "first frequency Hz", "modes", "rigid-body modes", "status", "assumptions"]
    if analysis == "thermal":
        return ["component", "max temperature °C", "min temperature °C", "status", "assumptions"]
    return ["component", f"max von Mises {us.stress}", "safety factor", f"max displacement {us.length}", "status",
            "assumptions"]


def _row(ctx, plan: Plan) -> list:
    n = plan.result.get("numbers") or {}
    ids = ", ".join(plan.result.get("assumptions") or []) or "none"
    status = plan.skip or ("solved" if plan.result.get("ok") else "failed: " + str(plan.result.get("error", "?")))
    if plan.result.get("ok") and plan.result.get("assumptions"):
        status = "solved (conditional)"
    if plan.analysis == "modal":
        return [plan.label, n.get("first_frequency_hz"), len(n.get("frequencies_hz") or []) or None,
                n.get("rigid_modes"), status, ids]
    if plan.analysis == "thermal":
        return [plan.label, n.get("max_temperature_C"), n.get("min_temperature_C"), status, ids]
    sf = n.get("safety_factor")
    return [plan.label, n.get("max_von_mises"), sf if sf is not None else (n.get("safety_factor_note") or None),
            n.get("max_displacement"), status, ids]


def plan_ccx(ctx, analysis: str, targets: list, opts: dict, per_component: bool = True) -> list:
    """Set up every study of the run. Every assumption and every question happens here, before any solver starts.
    Parts joined by bonds (bond command) are one group, solved together in the bonded study."""
    need_ccx(ctx)
    groups = [[t] for t in targets] if per_component else [targets]
    if per_component and analysis == "thermal" and len(targets) > 1:
        from opencae.engine.cmd_bond import bond_groups, bonded_study
        if bonded_study(ctx.project) is not None:
            by_id = {t.id: t for t in targets}
            groups = [[by_id[i] for i in g] for g in bond_groups(ctx.project, list(by_id))]
            plans = [_prepare_bonded_thermal(ctx, g, opts) for g in groups if len(g) > 1]
            plans += [prepare(ctx, analysis, g, opts) for g in groups if len(g) == 1]
            return _check_plans(ctx, analysis, plans)
    if per_component and analysis == "structural" and len(targets) > 1:
        from opencae.engine.cmd_bond import bond_groups, bonded_study
        st_b = bonded_study(ctx.project)
        if st_b is not None:
            by_id = {t.id: t for t in targets}
            groups = [[by_id[i] for i in g] for g in bond_groups(ctx.project, list(by_id))]
            for g in groups:
                if len(g) > 1 and not set(t.id for t in g) <= set(st_b.analysis_body_ids()):
                    raise CommandError("The bonded parts are not all in the bonded study; bond them again: "
                                       "bond assembly", chips=["bond assembly", "bonds"])
            bonded = [t for g in groups if len(g) > 1 for t in g]
            plans = [_prepare_bonded(ctx, analysis, bonded, st_b, opts)] if bonded else []
            plans += [prepare(ctx, analysis, g, opts) for g in groups if len(g) == 1]
            return _check_plans(ctx, analysis, plans)
    plans = [prepare(ctx, analysis, g, opts) for g in groups]
    return _check_plans(ctx, analysis, plans)


def _prepare_bonded(ctx, analysis: str, group: list, st, opts: dict) -> Plan:
    """The bonded study as the plan of a group of bonded parts (its bodies may include more parts than the
    group when the bonds form several groups: then the study is solved with all of them)."""
    from opencae.engine.cmd_bond import _move_conditions
    moved = _move_conditions(ctx, st, st.analysis_body_ids())   # given on a part's own study: they belong here
    if moved:
        ctx.notes.append(f"Moved into {st.name}: " + "; ".join(moved) + ".")
    plan = Plan(analysis, group, st)
    _prepare_structural(ctx, plan)
    if plan.skip:
        return plan
    ensure_material(ctx, st, [t for t in R.component_targets(ctx.session) if t.id in st.analysis_body_ids()])
    ensure_mesh(ctx, st, plan.label, opts)
    if not ctx.supports(st):
        assume_support(ctx, st, plan.targets)
    return plan


def _prepare_bonded_thermal(ctx, group: list, opts: dict) -> Plan:
    """Bonded parts conduct heat to each other: one thermal study holds the group, with copies of the bonds of the
    bonded (structural) study, and the thermal conditions given on the parts' own thermal studies move into it."""
    from opencae.engine.cmd_bond import TAG, _move_conditions, bond_items, bonded_study
    from opencae.engine.services import carry_material
    ids = [t.id for t in group]
    st, created = ctx.study_for("thermal", group)
    if created:
        st.name = "thermal – bonded parts" if len(ids) == len(R.component_targets(ctx.session)) else \
            "thermal – bonded " + ", ".join(t.name for t in group[:3]) + ("…" if len(group) > 3 else "")
    st.mesh_settings.assembly_mesh = "separate"
    src = bonded_study(ctx.project)
    keep = [it for it in st.interactions if not (it.params or {}).get(TAG)]
    st.interactions = keep + [copy.deepcopy(it) for it in bond_items(src)
                              if it.master[0].body in ids and it.slave[0].body in ids]
    moved = _move_conditions(ctx, st, ids)
    if moved:
        ctx.notes.append(f"Moved into {st.name}: " + "; ".join(moved) + ".")
    carry_material(ctx.project, st, ids)
    parts = [x for x in ctx.project.studies if x.analysis.analysis_type == st.analysis.analysis_type and x is not st
             and len(x.analysis_body_ids()) == 1 and x.analysis_body_ids()[0] in ids and x.mesh_settings.size_max > 0]
    if parts:                                        # the mesh set on the parts carries over to the group
        src_ms = min((x.mesh_settings for x in parts), key=lambda m: m.size_max)
        if not st.mesh_settings.size_max:
            st.mesh_settings.size_max = src_ms.size_max
            st.mesh_settings.element_order = src_ms.element_order
        st.mesh_settings.curvature_points = min(x.mesh_settings.curvature_points for x in parts)
    plan = Plan("thermal", group, st)
    _prepare_thermal(ctx, plan)
    if plan.skip:
        return plan
    ensure_material(ctx, st, group)
    ensure_mesh(ctx, st, plan.label, opts)
    return plan


def _check_plans(ctx, analysis: str, plans: list) -> list:
    if not [p for p in plans if not p.skip]:
        names = ", ".join(p.label for p in plans[:4])
        what = "load" if analysis == "structural" else "heat input"
        t0 = plans[0].targets[0].name
        example = (f"load {t0} face tip force=<F> dir=-z" if analysis == "structural"
                   else f"heat {t0} face <face> <power>")
        ctx.require(f"{what} on {names}",
                    f"{names} {'has' if len(plans) == 1 else 'have'} no {what}, and a {what} is never assumed. "
                    f"Give one, for example: {example}  Then run the command again.")
    return plans


# ------------------------------------------------------------------------------------------------ adaptive meshing
ADAPT_RATIO = 0.7
ADAPT_TOL = 0.02
ADAPT_MAX_ELEMENTS = 400_000


def adapt_settings(ctx, opts: dict) -> Optional[dict]:
    """The adapt= options of a run, or None when adaptive meshing is off."""
    if not opts.get("adapt"):
        return None
    try:
        passes = int(str(opts["adapt"]).strip())
    except ValueError:
        raise CommandError("adapt= is the largest number of refinement passes, e.g. adapt=3.")
    if passes < 1 or passes > 8:
        raise CommandError("adapt= must be between 1 and 8 passes.")
    tol_t = str(opts.get("tol", f"{ADAPT_TOL * 100:g}%")).strip()
    try:
        tol = float(tol_t.rstrip("%")) / (100.0 if tol_t.endswith("%") or float(tol_t.rstrip("%")) >= 1 else 1.0)
        ratio = float(opts.get("ratio", ADAPT_RATIO))
        cap = int(float(opts.get("max_elements", ADAPT_MAX_ELEMENTS)))
    except ValueError:
        raise CommandError("tol=, ratio= and max_elements= must be numbers (tol=2%, ratio=0.7, max_elements=400000).")
    if not 0 < tol < 1:
        raise CommandError("tol= must be between 0 and 100 %.")
    if not 0.2 <= ratio < 1:
        raise CommandError("ratio= must be between 0.2 and 0.99 (the element size is multiplied by it each pass).")
    return {"passes": passes, "tol": tol, "ratio": ratio, "max_elements": cap}


def adapt_watch(ctx, study, analysis: str) -> dict:
    """The result values adaptive meshing watches, from what the solver wrote."""
    n = study_numbers(ctx, study)
    if analysis == "thermal":
        return {"max temperature °C": n.get("max_temperature_C"), "min temperature °C": n.get("min_temperature_C")}
    if analysis == "modal":
        return {"first frequency Hz": n.get("first_frequency_hz")}
    if analysis == "fluid":
        return {"max velocity m/s": n.get("max_velocity_m_s"), "max pressure Pa": n.get("max_pressure_Pa"),
                "min pressure Pa": n.get("min_pressure_Pa")}
    return {f"max von Mises {n.get('stress_unit')}": n.get("max_von_mises"),
            f"max displacement {n.get('length_unit')}": n.get("max_displacement")}


def adapt_change(analysis: str, old: dict, new: dict) -> Optional[float]:
    """Largest relative change between two passes. Temperatures and pressures are compared with the spread of the
    field (an offset such as the ambient temperature does not make a change look small)."""
    keys = [k for k in new if new.get(k) is not None and old.get(k) is not None]
    if not keys:
        return None
    if analysis in ("thermal", "fluid"):
        lo = [k for k in keys if k.startswith("min")]
        hi = [k for k in keys if k.startswith("max") and "velocity" not in k]
        spread = abs(new[hi[0]] - new[lo[0]]) if hi and lo else 0.0
        out = []
        for k in keys:
            ref = abs(new[k]) if "velocity" in k else spread
            out.append(abs(new[k] - old[k]) / ref if ref > 0 else 0.0)
        return max(out)
    return max(abs(new[k] - old[k]) / abs(new[k]) if new[k] else 0.0 for k in keys)


def _refine_near(ctx, study, analysis: str, size: float) -> str:
    """Local refinement at the hot spot (the location of the peak stress / temperature), if the solver gave it."""
    from opencae.geometry.references import make_ref
    from opencae.project.model import MeshRefinement
    sm = study.results.summary or {}
    loc = sm.get("max_von_mises_location") if analysis == "structural" else \
        sm.get("max_temperature_location") if analysis == "thermal" else None
    if not loc or len(loc) != 3:
        return ""
    r = 3.0 * size
    for bid in study.analysis_body_ids():
        body = ctx.session.bodies.get(bid)
        if body is None:
            continue
        try:
            faces, _note = R.resolve_faces(ctx.session, body, f"near({loc[0]:.6g},{loc[1]:.6g},{loc[2]:.6g},{r:.6g})",
                                           study)
        except Exception:  # noqa: BLE001 - this body is not at the hot spot
            continue
        if faces:
            n = len(study.mesh_settings.refinements) + 1
            study.mesh_settings.refinements.append(
                MeshRefinement([make_ref(body, "face", int(i)) for i in faces], float(size / 2.0),
                               name=f"Adaptive refinement {n}"))
            return f"{body.name}, {len(faces)} face(s) near ({loc[0]:.4g}, {loc[1]:.4g}, {loc[2]:.4g})"
    return ""


def adapt_solve(ctx, plan: Plan, job, ad: dict, force: bool) -> None:
    """Solve, then refine and solve again until the watched values change by less than tol between passes, the
    pass limit or the element limit is reached. Every pass is kept in plan.result["adapt"] (never hidden)."""
    from opencae.engine.cmd_mesh import mesh_size_for
    st = plan.study
    ms = st.mesh_settings
    if not ms.size_max:
        ms.size_max = mesh_size_for(ctx, st, "medium") if not plan.analysis == "fluid" else 0.0
    rows, prev, status = [], None, f"not settled after {ad['passes']} refinement pass(es)"
    for k in range(ad["passes"] + 1):
        if job.cancelled:
            status = "stopped"
            break
        if k:
            plan.result.clear()
        solve_plan(ctx, plan, job, force or k > 0)
        if not plan.result.get("ok"):
            status = f"pass {k} failed: {plan.result.get('error')}"
            plan.result["adapt"] = {"rows": rows, "status": status}
            return
        cur = adapt_watch(ctx, st, plan.analysis)
        ch = adapt_change(plan.analysis, prev, cur) if prev else None
        n_el = plan.result.get("elements") or (st.results.summary or {}).get("cells")
        rows.append([k, round(ms.size_max, 6) if ms.size_max else "auto", n_el,
                     *[None if v is None else round(float(v), 6) for v in cur.values()],
                     "–" if ch is None else f"{100 * ch:.2f} %"])
        if ch is not None and ch <= ad["tol"]:
            status = f"settled: change {100 * ch:.2f} % ≤ {100 * ad['tol']:g} % at pass {k}"
            break
        if k == ad["passes"]:
            break
        if n_el and n_el * (1.0 / ad["ratio"]) ** 3 > ad["max_elements"]:
            status = (f"stopped at pass {k}: the next mesh would exceed max_elements={ad['max_elements']} "
                      f"(about {int(n_el / ad['ratio'] ** 3)})")
            break
        prev = cur
        job.say(f"Refining the mesh of {plan.label} (pass {k + 1})…")
        if plan.analysis == "fluid":
            dom = ctx.session.bodies.get(st.analysis_body_ids()[0])
            base = ms.size_max or (dom.size / 20.0 if dom is not None else 0.0)
            ms.size_max = float(base * ad["ratio"])
        else:
            ms.size_max = float(ms.size_max * ad["ratio"])
            for r in ms.refinements:
                r.size = min(r.size, ms.size_max)
            where = _refine_near(ctx, st, plan.analysis, ms.size_max)
            if where:
                rows[-1].append(f"refined near {where}")
    plan.result["adapt"] = {"rows": rows, "status": status, "watch": list(adapt_watch(ctx, st, plan.analysis))}


def adapt_table(plan: Plan) -> Optional[Table]:
    a = plan.result.get("adapt")
    if not a or not a.get("rows"):
        return None
    watch = a.get("watch") or [f"value {i + 1}" for i in range(len(a["rows"][0]) - 4)]
    cols = ["pass", "element size", "elements"] + watch + ["change"]
    rows = [r[:len(cols)] for r in a["rows"]]
    return Table(cols, rows, f"Adaptive meshing – {plan.label}: {a['status']}")


def run_ccx(ctx, analysis: str, targets: list, opts: dict, per_component: bool = True) -> Reply:
    return exec_ccx(ctx, analysis, plan_ccx(ctx, analysis, targets, opts, per_component), opts)


def exec_ccx(ctx, analysis: str, plans: list, opts: dict) -> Reply:
    runnable = [p for p in plans if not p.skip]
    force = str(opts.get("force", "")).lower() in ("yes", "true", "1")
    s = ctx.session
    ad = adapt_settings(ctx, opts)

    def work(job):
        for p in runnable:
            if job.cancelled:
                p.result.update(ok=False, error="stopped")
                continue
            if ad:
                adapt_solve(ctx, p, job, ad, force)
            else:
                solve_plan(ctx, p, job, force)
        return len([p for p in runnable if p.result.get("ok")])

    def finish(job):
        if job.status == "failed":
            return Reply(f"The {analysis} run failed: {job.error}", "err", chips=["status"])
        for p in runnable:
            if p.result.get("ok"):
                live = ctx.conditional(p.study)
                note_conditional(p.study, live)
                p.result["assumptions"] = [a.id for a in live]
                p.result["numbers"] = study_numbers(ctx, p.study)
        ok = [p for p in runnable if p.result.get("ok")]
        ctx.engine.emit("changed", "results")
        if ok:
            s.set_active_study(ok[-1].study.id)
        if len(plans) == 1:
            rep = _single_reply(ctx, plans[0])
            t = adapt_table(plans[0])
            if t is not None:
                rep.text += f" Adaptive meshing: {plans[0].result['adapt']['status']}."
                rep.table = t
                rep.data["adapt"] = plans[0].result["adapt"]
            return rep
        tab = Table(_columns(ctx, analysis), [_row(ctx, p) for p in plans], f"{analysis} – assembly summary")
        bad = [p for p in runnable if not p.result.get("ok")]
        skipped = [p for p in plans if p.skip]
        cond = sorted({i for p in ok for i in p.result.get("assumptions", [])}, key=lambda x: int(x[1:]))
        txt = f"{analysis} on {len(plans)} components: {len(ok)} solved"
        if bad:
            txt += f", {len(bad)} failed ({bad[0].label}: {bad[0].result.get('error')})"
        if skipped:
            txt += f", {len(skipped)} not run ({', '.join(p.label for p in skipped)}: " \
                   f"{skipped[0].skip.replace('not run: ', '')})"
        txt += ". One study per component (bonded parts: one study per bonded group)."
        ad_txt = [f"{p.label}: {p.result['adapt']['status']}" for p in plans if p.result.get("adapt")]
        if ad_txt:
            txt += " Adaptive meshing – " + "; ".join(ad_txt) + "."
        if cond:
            txt += f" Conditional results, based on {len(cond)} assumption{'s' if len(cond) != 1 else ''}: " \
                   f"{', '.join(cond)}."
        kind = "ok" if ok and not bad else ("warn" if ok else "err")
        chips = [f"show {'stress' if analysis == 'structural' else 'results'} on {p.label}" for p in ok[:2]]
        return Reply(txt, kind, table=tab, chips=chips + ["report", "assumptions"],
                     data={"analysis": analysis, "rows": tab.rows, "columns": tab.columns,
                           "studies": [p.study.name for p in plans if p.study is not None],
                           "solved": [p.label for p in ok], "failed": [p.label for p in bad],
                           "not_run": [p.label for p in skipped], "assumption_ids": cond,
                           "conditional": bool(cond), "results": {p.label: p.result for p in plans},
                           "adapt_tables": [adapt_table(p) for p in plans if adapt_table(p) is not None]})

    title = f"{analysis} on " + ("assembly" if len(plans) > 1 else plans[0].label)
    return ctx.run(title, work, finish, kind=analysis, study=", ".join(p.study.name for p in runnable))


def _single_reply(ctx, plan: Plan) -> Reply:
    st, res = plan.study, plan.result
    if not res.get("ok"):
        return Reply(f"{st.name} was not solved: {res.get('error', 'unknown reason')}. No result exists.", "err",
                     chips=["loads", "status"], data={"study": st.name, "error": res.get("error")})
    n = res["numbers"]
    ids = res.get("assumptions") or []
    live = [a for a in ctx.conditional(st)]
    txt = f"{st.name} solved with {n.get('solver') or 'the solver'}: {numbers_text(n)}."
    if res.get("reused"):
        txt = (f"{st.name} is up to date (not solved again; add force=yes to solve again): "
               f"{numbers_text(n)}.")
    if "elements" in res:
        txt += f" Mesh: {res['elements']} elements."
    if ids:
        txt += f" Conditional result, {conditional_label(live)}."
    a = plan.analysis
    chips = {"structural": [f"show stress on {plan.label}", f"show displacement on {plan.label}"],
             "modal": [f"show frequency on {plan.label}"],
             "thermal": [f"show temperature on {plan.label}"]}.get(a, []) + ["report", "results"]
    data = dict(n)
    data.update(conditional=bool(ids), assumption_ids=ids, elements=res.get("elements"), nodes=res.get("nodes"),
                reused=bool(res.get("reused")))
    return Reply(txt, "ok", chips=chips, data=data)


# ------------------------------------------------------------------------------------------------ fluid
DOMAIN_PRESETS = {  # flow box sizes as multiples of the largest part dimension: upstream, downstream, lateral
    "compact": (1.0, 2.0, 0.75), "standard": (3.0, 6.0, 2.0), "large": (5.0, 10.0, 3.0)}


def domain_settings(opts: dict) -> dict:
    """The flow-box size from domain=compact|standard|large and upstream=/downstream=/lateral= (multiples of the
    largest part dimension) and symmetry=+y etc. Empty when none of them was given (the box keeps its size)."""
    out: dict = {}
    if "domain" in opts:
        name = str(opts["domain"]).strip().lower()
        if name not in DOMAIN_PRESETS:
            raise CommandError("domain= must be compact, standard or large (or give upstream=, downstream=, lateral=).")
        out.update(zip(("upstream", "downstream", "lateral"), DOMAIN_PRESETS[name]))
    for k, lo in (("upstream", 0.5), ("downstream", 1.0), ("lateral", 0.25)):
        if k in opts:
            try:
                v = float(str(opts[k]).strip().rstrip("xX"))
            except ValueError:
                raise CommandError(f"{k}= is a multiple of the largest part dimension, e.g. {k}=1.5.")
            if not lo <= v <= 20:
                raise CommandError(f"{k}= must be between {lo:g} and 20 (times the largest part dimension).")
            out[k] = v
    if "symmetry" in opts:
        sym = str(opts["symmetry"]).strip().lower()
        if sym in ("none", "no", "off", ""):
            out["symmetry"] = ""
        else:
            d = R.direction_label(R.direction(sym))
            if d.startswith("("):
                raise CommandError("symmetry= is the side of the box on the symmetry plane: +x, -x, +y, -y, +z or -z.")
            out["symmetry"] = d
    return out


def _domain_text(feat) -> str:
    q = feat.params
    t = (f"flow box {q.get('upstream', 3.0):g}x upstream, {q.get('downstream', 6.0):g}x downstream, "
         f"{q.get('lateral', 2.0):g}x to the sides (x = largest part dimension)")
    return t + (f", symmetry plane on {q['symmetry']}" if q.get("symmetry") else "")


def rebuild_flow_domain(ctx, st, axis: Optional[str] = None, domain: Optional[dict] = None):
    """Build the flow box and its study again (new direction or size); the fluid, model, speed and mesh settings
    and the assumptions that point at the study are kept."""
    p, s = ctx.project, ctx.session
    dom = st.analysis_body_ids()[0]
    feat = next((f for f in p.geometry.features if f.id == dom and f.kind == "enclosure"), None)
    inlet = next((x for x in st.loads if x.kind == "velocity_inlet"), None)
    if feat is None or inlet is None:
        raise CommandError("The flow domain of this study was changed by hand; set the direction and size there.")
    q = dict(feat.params)
    q.update(domain or {})
    ids, speed, an, name = list(q["bodies"]), float(inlet.params["magnitude"]), st.analysis, st.name
    ms = st.mesh_settings
    p.geometry.features = [f for f in p.geometry.features if f.id != feat.id]
    p.geometry.body_names.pop(feat.id, None)
    if p.active_study == st.id:
        nxt = next((x.id for x in p.studies if x.id != st.id), None)
        if nxt:
            s.set_active_study(nxt)
    s.delete_study(st.id)
    s.regenerate()
    try:
        new = s.create_flow_domain(ids, axis or q.get("axis", "+x"), speed, upstream=float(q.get("upstream", 3.0)),
                                   downstream=float(q.get("downstream", 6.0)), lateral=float(q.get("lateral", 2.0)),
                                   name=name, symmetry=q.get("symmetry", "") or "")
    except (ValueError, LookupError) as exc:
        raise CommandError(f"The flow domain could not be made again: {exc}")
    new.analysis.fluid_name, new.analysis.fluid_density = an.fluid_name, an.fluid_density
    new.analysis.fluid_viscosity, new.analysis.flow_model = an.fluid_viscosity, an.flow_model
    new.mesh_settings.size_max, new.mesh_settings.refinements = ms.size_max, []
    for other in ctx.ledger.items:
        if other.data.get("study") == st.id:
            other.data["study"] = new.id
            ctx.ledger.update(other)
    return new


def _flow_study_for(ctx, ids: list):
    p = ctx.project
    for f in p.geometry.features:
        if f.kind == "enclosure" and not f.suppressed and sorted(f.params.get("bodies") or []) == sorted(ids):
            for st in p.studies:
                if st.analysis.analysis_type.startswith("cfd") and f.id in st.analysis_body_ids():
                    return st, f
    return None, None


def _reynolds(ctx, targets: list, axis: str, speed: float, rho: float, mu: float) -> tuple:
    """(Re, length in m): the length is the extent of the parts along the flow."""
    k = "xyz".index(axis[-1])
    lo = min(float(ctx.body(t).bbox[0][k]) for t in targets)
    hi = max(float(ctx.body(t).bbox[1][k]) for t in targets)
    L = (hi - lo) / ctx.units.length_from_si
    return rho * speed * L / mu, L


def _make_flow_study(ctx, targets: list, opts: dict, label: str):
    from opencae.materials.library import FLUIDS
    s = ctx.session
    ids = [t.id for t in targets]
    data = {"bodies": ids}
    if "fluid" in opts:
        key = str(opts["fluid"]).lower()
        fluid = next((k for k in FLUIDS if k.lower() == key or k.lower().startswith(key)), None)
        if fluid is None:
            raise CommandError(f"Unknown fluid '{opts['fluid']}'. Available: {', '.join(FLUIDS)}.")
    else:
        fluid = ctx.assume("fluid", label, FLUID_DEFAULT, "", "no fluid was given; air at room temperature",
                           [f'{ctx.line} fluid=air speed=<speed> dir=+x'], data=data,
                           question=f"Which fluid flows around {label}, how fast and in which direction? "
                                    f"Usual defaults: air at 20 °C, 1 m/s along +x.")
    if "speed" in opts:
        speed = ctx.quantity(opts["speed"], "velocity", "m/s")
    else:
        speed = float(ctx.assume("inlet speed", label, INLET_SPEED, "m/s",
                                 "NO FLOW SPEED WAS GIVEN; 1 m/s is only a placeholder, set the real speed",
                                 [f"{ctx.line} speed=<speed>"], data=data))
    if speed <= 0:
        raise CommandError("The flow speed must be greater than zero.")
    if "dir" in opts:
        d = R.direction_label(R.direction(opts["dir"]))
        if d.startswith("("):
            raise CommandError("The flow direction must be along an axis: +x, -x, +y, -y, +z or -z.")
        axis = d
    else:
        axis = str(ctx.assume("flow direction", label, "+x", "", "no flow direction was given; along +x",
                              [f"{ctx.line} dir=+x"], data=data))
    rho, mu = FLUIDS[fluid]
    re, L = _reynolds(ctx, targets, axis, speed, rho, mu)
    if "model" in opts:
        model = str(opts["model"]).lower()
        if model not in ("laminar", "sst", "sa"):
            raise CommandError("model must be laminar, sst or sa.")
    else:
        dflt = "sst" if re > RE_TURBULENT else "laminar"
        model = str(ctx.assume("flow model", label, dflt, "",
                               f"Reynolds number {re:.3g} (speed x length {L:.3g} m / viscosity) is "
                               f"{'above' if re > RE_TURBULENT else 'below'} {RE_TURBULENT:.0e}",
                               [f"{ctx.line} model=laminar", f"{ctx.line} model=sst"], data=data))
    try:
        dm = {"upstream": 3.0, "downstream": 6.0, "lateral": 2.0, "symmetry": ""}
        dm.update(domain_settings(opts))
        st = s.create_flow_domain(ids, axis, speed, upstream=dm["upstream"], downstream=dm["downstream"],
                                  lateral=dm["lateral"], name=ctx.study_name("fluid", targets),
                                  symmetry=dm["symmetry"])
    except (ValueError, LookupError) as exc:
        raise CommandError(f"The flow domain around {label} could not be made: {exc}")
    st.analysis.fluid_name = fluid
    st.analysis.fluid_density, st.analysis.fluid_viscosity = rho, mu
    st.analysis.flow_model = model
    for a in ctx.made:               # the fluid assumptions belong to this study
        if a.topic in ("fluid", "inlet speed", "flow direction", "flow model"):
            a.data["study"] = st.id
            ctx.ledger.update(a)
    return st, {"fluid": fluid, "speed_m_s": speed, "direction": axis, "model": model, "reynolds": re,
                "length_m": L}


def run_fluid(ctx, targets: list, opts: dict) -> Reply:
    s = ctx.session
    ids = [t.id for t in targets]
    label = targets[0].name if len(targets) == 1 else "the assembly"
    for t in targets:
        if ctx.body(t).kind != "solid":
            raise CommandError(f"{t.name} is not an exact solid; a flow domain cannot be built around it.")
    st, _feat = _flow_study_for(ctx, ids)
    setup: dict = {}
    if st is None:
        ctx.save_point("flow domain")
        st, setup = _make_flow_study(ctx, targets, opts, label)
    else:
        want = domain_settings(opts)
        if want and any(_feat.params.get(k) != v for k, v in want.items()):
            ctx.save_point("flow domain size")
            st = rebuild_flow_domain(ctx, st, domain=want)
        inlet = next((x for x in st.loads if x.kind == "velocity_inlet"), None)
        if "speed" in opts and inlet is not None:
            inlet.params["magnitude"] = ctx.quantity(opts["speed"], "velocity", "m/s")
            ctx.ledger.override("inlet speed", study=st.id)
        setup = {"fluid": st.analysis.fluid_name, "model": st.analysis.flow_model,
                 "speed_m_s": inlet.params.get("magnitude") if inlet is not None else None}
    s.set_active_study(st.id)
    live = ctx.conditional(st)
    note_conditional(st, live)
    ids_txt = [a.id for a in live]
    flag = ""
    if any(a.topic == "inlet speed" for a in live):
        flag = (f" IMPORTANT: the inlet speed of {setup.get('speed_m_s'):g} m/s is an assumption, not your "
                f"operating point. Set it with speed=<value>.")
    # write the OpenFOAM case (this needs no solver) so the set-up can be checked before anything runs
    from opencae.boundary_conditions.resolve import ERROR
    from opencae.cfd.openfoam import study as foam_study
    case = s.data_dir / "mesh" / f"foam_case_{st.id}"
    try:
        fsetup, issues = foam_study.build(s, case)
    except Exception as exc:  # noqa: BLE001
        return Reply(f"The flow domain and study '{st.name}' were made, but the OpenFOAM case could not be "
                     f"written: {exc}. Nothing was solved.", "err",
                     data={"study": st.name, "study_id": st.id, "setup": setup, "assumption_ids": ids_txt})
    errs = [i.message for i in issues if i.severity == ERROR]
    if errs or fsetup is None:
        return Reply(f"The flow study '{st.name}' is not complete: {'; '.join(errs[:3])}. Nothing was solved.",
                     "err", data={"study": st.name, "study_id": st.id, "setup": setup, "errors": errs})
    data = {"study": st.name, "study_id": st.id, "case": str(case), "setup": setup, "assumption_ids": ids_txt,
            "conditional": bool(ids_txt), "domain_body": st.analysis_body_ids()[0],
            "patches": [p.name for p in fsetup.patches]}
    be = s.solver_backend()
    if be is None or not getattr(be, "install", None):
        data["solver_missing"] = "openfoam"
        return Reply(f"Fluid analysis needs the OpenFOAM solver, which is not installed on this machine, so "
                     f"nothing was solved and there is no flow result. Install it with: opencae setup openfoam "
                     f"--yes  (check with: opencae doctor). Prepared and kept: the flow domain around {label}, "
                     f"the study '{st.name}' (inlet {setup.get('speed_m_s')} m/s, {setup.get('fluid')}, "
                     f"{setup.get('model')}) and the OpenFOAM case in {case}." + flag, "err",
                     chips=["list studies", "assumptions"], data=data)
    plan = Plan("fluid", targets, st)
    if "mesh" in opts:                 # background cell size of the flow box (walls are refined from it)
        from opencae.engine.cmd_mesh import apply_mesh
        apply_mesh(ctx, st, opts["mesh"])
    ad = adapt_settings(ctx, opts)

    def work(job):
        force = str(opts.get("force", "")).lower() in ("yes", "true", "1")
        if ad:
            adapt_solve(ctx, plan, job, ad, force)
        else:
            solve_plan(ctx, plan, job, force)
        return plan.result.get("ok")

    def finish(job):
        res = plan.result
        if job.status != "done" or not res.get("ok"):
            return Reply(f"{st.name} was not solved: {job.error or res.get('error')}. No flow result exists.",
                         "err", data=data)
        live2 = ctx.conditional(st)
        note_conditional(st, live2)
        n = study_numbers(ctx, st)
        txt = f"{st.name} solved with {n.get('solver')}: {numbers_text(n)}."
        dfeat = next((f for f in ctx.project.geometry.features
                      if f.kind == "enclosure" and f.id in st.analysis_body_ids()), None)
        if dfeat is not None:
            txt += f" Domain: {_domain_text(dfeat)}."
        if live2:
            txt += f" Conditional result, {conditional_label(live2)}."
        t = adapt_table(plan)
        if t is not None:
            txt += f" Adaptive meshing: {plan.result['adapt']['status']}."
        return Reply(txt + flag, "ok", chips=[f"show velocity on {label}", "show pressure", "report"],
                     table=t, data={**data, **n, **({"adapt": plan.result["adapt"]} if t is not None else {})})

    return ctx.run(f"fluid on {label}", work, finish, kind="fluid", study=st.name)


@setter("inlet speed")
def _set_inlet_speed(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    v = ctx.quantity(text, "velocity", "m/s")
    inlet = next((x for x in st.loads if x.kind == "velocity_inlet"), None) if st is not None else None
    if inlet is None or v <= 0:
        raise CommandError("The flow study or its inlet no longer exists, or the speed is not positive.")
    inlet.params["magnitude"] = float(v)
    return float(v)


@setter("fluid")
def _set_fluid(ctx, a, text: str):
    from opencae.materials.library import FLUIDS
    st = ctx.project.study_by_id(a.data.get("study") or "")
    key = str(text).strip().lower()
    fluid = next((k for k in FLUIDS if k.lower() == key or k.lower().startswith(key)), None)
    if st is None or fluid is None:
        raise CommandError(f"Unknown fluid '{text}'. Available: {', '.join(FLUIDS)}.")
    st.analysis.fluid_name = fluid
    st.analysis.fluid_density, st.analysis.fluid_viscosity = FLUIDS[fluid]
    return fluid


@setter("flow model")
def _set_flow_model(ctx, a, text: str):
    st = ctx.project.study_by_id(a.data.get("study") or "")
    m = str(text).strip().lower()
    if st is None or m not in ("laminar", "sst", "sa"):
        raise CommandError("The flow model must be laminar, sst or sa.")
    st.analysis.flow_model = m
    return m


@setter("flow direction")
def _set_flow_direction(ctx, a, text: str):
    """The flow box depends on the direction, so the domain and its study are built again."""
    st = ctx.project.study_by_id(a.data.get("study") or "")
    d = R.direction_label(R.direction(text))
    if st is None or d.startswith("("):
        raise CommandError("The flow direction must be +x, -x, +y, -y, +z or -z (and the flow study must exist).")
    new = rebuild_flow_domain(ctx, st, axis=d)
    a.data["study"] = new.id
    return d


# ------------------------------------------------------------------------------------------------ motion
def run_motion(ctx, target_text: str, opts: dict) -> Reply:
    p, s = ctx.project, ctx.session
    studies = [st for st in p.studies if st.analysis.analysis_type == "mbd"]
    if not studies:
        raise CommandError("This project has no motion study. Open an assembly example, or define joints and a "
                           "drive first.", chips=["open gripper", "help drive"])
    st = None
    low = target_text.strip().lower()
    if low in ("latest", "last", "newest"):
        st = studies[-1]
    elif low and low not in R.ASSEMBLY_WORDS and G.norm(low) not in (G.norm(p.name), G.norm(_stem(s))):
        cand = R.resolve_one(target_text, [t for t in R.study_targets(s) if t.data["analysis"] == "mbd"],
                             "motion study", ctx.line)
        st = p.study_by_id(cand.id)
    if st is None:
        if p.study in studies:
            st = p.study
        else:
            # the first motion study (the active one is used when it is a motion study); the others are offered
            st = studies[0]
            if len(studies) > 1:
                ctx.notes.append("Ran the first motion study, '" + st.name + "'. Others: "
                                 + "; ".join(x.name for x in studies[1:]) + " (run motion on \"<name>\").")
    from opencae.mbd import backend as B
    ok, why = B.available()
    if not ok:
        raise CommandError(f"The motion solver (MuJoCo) is not available, so nothing was run: "
                           f"{str(why).splitlines()[0] if why else ''} Install it with: opencae setup mujoco --yes")

    def work(job):
        from opencae.mbd import run_study
        return run_study(p, st, progress=lambda f, m="": job.say(f"{int(100 * f)} % {m}".strip()),
                         cancelled=lambda: job.cancelled, data_dir=s.data_dir)

    def finish(job):
        if job.status != "done":
            return Reply(f"Motion study {st.name} was not solved: {job.error or job.status}. No result exists.",
                         "err", data={"study": st.name, "error": job.error})
        res = job.result
        meta = getattr(res, "meta", {}) or {}
        t = np.asarray(res.t, float)
        peak, unit = {}, {}
        joints = {j.id: j for j in p.assembly.joints}
        for jid, arr in (res.joint_effort or {}).items():
            a = np.abs(np.asarray(arr, float))
            if a.size and jid in joints:
                name = joints[jid].name or jid
                peak[name] = float(a.max())
                unit[name] = "N" if joints[jid].kind == "prismatic" else "N·m"
        txt = (f"{st.name} solved with MuJoCo {B.version()}: {len(t)} stored instants over "
               f"{float(t[-1]) if t.size else 0:g} s")
        if peak:
            k = max(peak, key=peak.get)
            txt += f", largest joint effort {peak[k]:.5g} {unit[k]} at {k}"
        if "constraint_violation_max" in meta:
            txt += f", largest constraint error {float(meta['constraint_violation_max']):.3g}"
        txt += "."
        for w in (meta.get("warnings") or [])[:2]:
            txt += f" Warning: {w}"
        extra = _motion_extras(ctx, st, res)
        for line in extra["lines"]:
            txt += "\n" + line
        ctx.engine.emit("changed", "results")
        chips = [c for c in ("run kinematics", "explain motion", "motion loads") if c in REGISTRY] + ["results"]
        return Reply(txt, "warn" if extra["motor_short"] else "ok", chips=chips,
                     data={"study": st.name, "study_id": st.id, "analysis": "motion", "instants": int(len(t)),
                           "duration_s": float(t[-1]) if t.size else 0.0, "peak_joint_effort": peak,
                           "model_assumptions": list(meta.get("assumptions") or []),
                           "motor_checks": extra["motor_checks"], "kinematics": extra["kinematics"]})

    return ctx.run(f"motion {st.name}", work, finish, kind="motion", study=st.name)


def _motion_extras(ctx, st, res) -> dict:
    """What the motor (M1) and kinematics (K1) modules say about a finished motion run, when they are present.
    Their text and numbers are passed on as they are; a module that is missing or fails is said so, not replaced."""
    out = {"lines": [], "motor_checks": {}, "kinematics": None, "motor_short": False}
    motors = list(getattr(ctx.project.assembly, "motors", []) or [])
    if motors:
        try:
            from opencae.assembly.motors import motor_check
            for m in motors:
                chk = motor_check(m, res)
                out["motor_checks"][m.name or m.id] = chk
                out["motor_short"] = out["motor_short"] or chk.get("ok") is False
                out["lines"].append(f"Motor {m.name or m.id}: " + str(chk.get("verdict") or
                                                                       ("sufficient" if chk.get("ok") else
                                                                        "not sufficient")))
        except Exception as exc:  # noqa: BLE001
            out["lines"].append(f"The motor check could not be made ({type(exc).__name__}: {exc}).")
    try:
        from opencae.mbd import kinematics as K
    except ImportError:
        return out
    try:
        kin = K.analyse(ctx.project, st, res, session=ctx.session)
        out["kinematics"] = {k: kin.get(k) for k in ("explanation", "events", "joint_ranges", "transmission")
                             if k in kin}
        for sentence in list(kin.get("explanation") or [])[:3]:
            out["lines"].append(str(sentence))
    except Exception as exc:  # noqa: BLE001
        out["lines"].append(f"The kinematics summary could not be made ({type(exc).__name__}: {exc}).")
    return out


# ------------------------------------------------------------------------------------------------ commands
@command("run", ["run {analysis} [on {target}] [with motion loads] [at {time}]", "run {analysis} for {target}",
                 "run {analysis} around {target}", "analyse {target}", "analyze {target}"],
         "Run an analysis on a component or on the whole assembly: structural, thermal, modal, fluid, motion, "
         "kinematics or all. Missing inputs are assumed and listed (a load is never assumed).",
         ["run structural on left finger", "run structural on assembly", "run modal on palm modes=6",
          "run thermal on palm", "run fluid on assembly speed=5m/s dir=+x", "run thermal on assembly adapt=3 tol=2%",
          "run motion", "run all on left finger"],
         "Run", heavy=True,
         options={"mesh": "coarse, medium, fine or a size for this run", "modes": "modal: number of modes",
                  "support": "modal: free = analyse unconstrained", "speed": "fluid: inlet speed, e.g. 5m/s",
                  "dir": "fluid: flow direction +x … -z", "fluid": "fluid: air or water",
                  "model": "fluid: laminar, sst or sa", "force": "yes = solve again even when up to date",
                  "domain": "fluid: flow box size compact (1x up, 2x down, 0.75x sides), standard (3/6/2) or large (5/10/3)",
                  "upstream": "fluid: box length before the parts, times the largest part dimension",
                  "downstream": "fluid: box length behind the parts, times the largest part dimension",
                  "lateral": "fluid: box clearance to the sides, times the largest part dimension",
                  "symmetry": "fluid: put this side of the box on the parts' symmetry plane (+y, -z, ...)",
                  "adapt": "adaptive meshing: up to this many refinement passes (e.g. 3), until the result settles",
                  "tol": "adapt: change between passes that counts as settled (default 2%)",
                  "ratio": "adapt: element size factor per pass (default 0.7)",
                  "max_elements": "adapt: stop refining above this many elements/cells (default 400000)"},
         slots={"analysis": "analysis", "target": "component"})
def cmd_run(ctx, args, opts):
    analysis = analysis_word(args["analysis"]) if "analysis" in args else "all"
    target_text = args.get("target") if isinstance(args.get("target"), str) else ""
    if args.get("with_motion_loads"):
        other = REGISTRY.get("run structural with motion loads")
        if other is None:
            raise CommandError("Structural runs with motion loads are not available in this build.")
        return other.handler(ctx, args, opts)
    if analysis == "kinematics":
        other = REGISTRY.get("run kinematics")
        if other is None:
            raise CommandError("The kinematics analysis is not available in this build.")
        return other.handler(ctx, {"study": target_text} if target_text else {}, opts)
    if analysis == "motion":
        return run_motion(ctx, target_text, opts)
    targets = ctx.resolve(target_text) if target_text else default_targets(ctx)
    whole = len(targets) > 1
    if analysis == "fluid":
        return run_fluid(ctx, targets, opts)
    if analysis in CCX_ANALYSES:
        return run_ccx(ctx, analysis, targets, opts, per_component=True)
    # all = structural + modal (+ motion when the assembly has joints); everything is set up before anything is solved
    parts = []
    for name in ("structural", "modal"):
        try:
            plans = plan_ccx(ctx, name, targets, opts)
            parts.append((name, lambda name=name, plans=plans: exec_ccx(ctx, name, plans, opts), ""))
        except NeedInput as q:
            if getattr(q, "kind", "") != "required":
                raise
            parts.append((name, None, q.question))
    if ctx.project.assembly.joints and any(st.analysis.analysis_type == "mbd" for st in ctx.project.studies):
        parts.append(("motion", lambda: run_motion(ctx, "", opts), ""))
    rows, texts, data, kinds = [], [], {}, []
    where = "assembly" if whole else targets[0].name
    for name, fn, why in parts:
        if fn is None:
            rep = Reply(f"{name}: not run. {why}", "warn")
        else:
            try:
                rep = fn()
            except CommandError as e:
                rep = Reply(f"{name}: not run. {e}", "warn")
            except NeedInput as q:       # e.g. several motion studies: say so, keep what was already solved
                rep = Reply(f"{name}: not run. {q.question}", "warn", chips=list(q.choices))
        kinds.append(rep.kind)
        texts.append(rep.text)
        data[name] = rep.data
        if rep.table is not None:
            cols = rep.table.columns
            for r in rep.table.rows:
                key = "; ".join(f"{c}: {core_cell(v)}" for c, v in zip(cols[1:-2], r[1:-2]) if v is not None)
                rows.append([name, r[0], key, r[-2], r[-1]])
        else:
            d = rep.data
            key = numbers_text(d) if rep.ok and d.get("analysis") in ("structural", "modal", "thermal") else ""
            status = ("solved (conditional)" if d.get("conditional") else "solved") if rep.kind == "ok" \
                else ("not run" if rep.kind == "warn" else "failed")
            rows.append([name, "assembly" if name == "motion" else where, key, status,
                         ", ".join(d.get("assumption_ids") or []) or "none"])
    good = [k for k in kinds if k in ("ok", "info")]
    kind = "ok" if len(good) == len(kinds) else ("warn" if good else "err")
    return Reply("\n".join(texts), kind,
                 table=Table(["analysis", "component", "key results", "status", "assumptions"], rows,
                             "All analyses"), chips=["results", "report", "assumptions"],
                 data={"analysis": "all", "parts": data, "rows": rows})


def core_cell(v) -> str:
    return f"{v:.4g}" if isinstance(v, float) else str(v)


def jobs_table(ctx) -> Table:
    rows = [[j.id, j.title, j.status, f"{j.wall_time:.1f}", j.error] for j in ctx.runner.jobs()]
    return Table(["job", "what", "state", "time s", "problem"], rows, "Jobs")


@command("status", "status", "What is running, what ran, and the state of the active study.", ["status"], "Run")
def cmd_status(ctx, args, opts):
    s = ctx.session
    jobs = ctx.runner.jobs()
    running = [j for j in jobs if not j.finished]
    st = s.study
    lines = [f"{len(running)} job{'s' if len(running) != 1 else ''} running, {len(jobs)} in this session."
             if jobs else "No jobs yet in this session.",
             f"Active study: {st.name}."]
    rows = []
    try:
        if st.analysis.analysis_type != "mbd":
            rows = [[stage, state.replace("_", " "), msg] for stage, state, msg in s.workflow_status()]
    except Exception:  # noqa: BLE001 - the job list is still useful
        rows = []
    live = [a for a in ctx.ledger.items if a.status == "assumed"]
    if live:
        lines.append(f"{len(live)} open assumption{'s' if len(live) != 1 else ''}: "
                     f"{', '.join(a.id for a in live)}.")
    tab = Table(["step", "state", "detail"], rows, st.name) if rows else (jobs_table(ctx) if jobs else None)
    return Reply(" ".join(lines), "info", table=tab, chips=["list jobs", "results", "assumptions"],
                 data={"jobs": [j.to_dict() for j in jobs], "running": [j.id for j in running],
                       "active_study": st.name, "assume": ctx.engine.assume_mode})


@command("stop", "stop [{job}]", "Stop the running job (or the named one).", ["stop", "stop J2"], "Run",
         aliases=["cancel [{job}]"])
def cmd_stop(ctx, args, opts):
    jid = args.get("job")
    if isinstance(jid, str):
        jid = jid.replace("job", "").replace("#", "").strip().upper()
        if jid and not jid.startswith("J"):
            jid = "J" + jid
    hit = ctx.runner.stop(jid or None)
    if not hit:
        return Reply("Nothing is running.", "info", chips=["status"])
    return Reply("Asked to stop: " + ", ".join(getattr(j, "id", str(j)) for j in hit) + ".", "ok", chips=["status"],
                 data={"stopped": [getattr(j, "id", str(j)) for j in hit]})
