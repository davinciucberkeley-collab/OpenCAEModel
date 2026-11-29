"""Orthogonal cutting commands: hand estimate (Merchant) and the 2-D explicit chip-formation simulation."""
from __future__ import annotations

import math
import time

from opencae.engine.core import CommandError, Reply, Table, command

GROUP = "Cutting"
_MESH = {"coarse": 4, "medium": 4, "fine": 6}
_JC_KEYS = {"a": ("A", "pressure", "mpa", 1e6), "b": ("B", "pressure", "mpa", 1e6), "n": ("n", None, None, 1.0),
            "c": ("C", None, None, 1.0), "m": ("m", None, None, 1.0), "tm": ("T_melt", "temperature", "c", 1.0)}
_OPTS = {
    "material": "Johnson-Cook material from the cutting library (see: cutting materials), e.g. material=1045",
    "speed": "cutting speed, e.g. speed=2m/s or speed=120m/min", "mu": "Coulomb friction on the tool, e.g. mu=0.3",
    "time": "how long the tool moves, e.g. time=0.2ms (the cut length = speed x time)",
    "depth": "uncut chip thickness (depth of cut), e.g. depth=0.1mm (default: from the CAD)",
    "width": "cutting width b (default: the z extent in the CAD)",
    "rake": "rake angle, e.g. rake=5deg (default: from the tool face in the CAD)",
    "clearance": "clearance angle (default: from the CAD)", "radius": "edge radius, e.g. radius=0.02mm",
    "length": "how far the tool cuts in the simulation, e.g. length=0.6mm",
    "mesh": "medium (default, 4 elements through the depth of cut) | fine (6; slower; more element removal on the "
            "rake face - use it to see how much the result moves)",
    "separation": "plastic strain at which the chip separates on the cut line (default 1.0)",
    "quality": "kept for compatibility; every setting gives an indicative result (see the report)",
    "A": "own Johnson-Cook A, e.g. A=553MPa (with B= n= C= m= Tm=)",
}


def _bodies(ctx, work_text, tool_text):
    """Workpiece and tool bodies: as named, else the two bodies of the model (the tool is the one whose top is
    higher, or the one called tool/insert/cutter)."""
    s = ctx.session
    bodies = list(s.bodies.values())
    if work_text and tool_text:
        return ctx.body(ctx.one(work_text)), ctx.body(ctx.one(tool_text))
    if len(bodies) < 2:
        raise CommandError("Cutting needs two parts in the model, the workpiece and the tool. Import the assembly "
                           "first (import \"cutting.step\") or give both: run cutting on <workpiece> with <tool>.",
                           chips=["list components"])
    named = [b for b in bodies if any(w in b.name.lower() for w in ("tool", "insert", "cutter", "blade"))]
    if tool_text:
        tool = ctx.body(ctx.one(tool_text))
    elif len(named) == 1:
        tool = named[0]
    else:
        tool = max(bodies, key=lambda b: float(b.bbox[1][1]))
    if work_text:
        work = ctx.body(ctx.one(work_text))
    else:
        rest = [b for b in bodies if b.id != tool.id]
        work = max(rest, key=lambda b: float((b.bbox[1] - b.bbox[0]).prod()))
    if work.id == tool.id:
        raise CommandError("The workpiece and the tool are the same part. Name both: run cutting on <workpiece> "
                           "with <tool>.")
    return work, tool


def _material(ctx, work, opts):
    from opencae.cutting import materials as JC
    base = None
    if opts.get("material"):
        base = JC.find(opts["material"])
        if base is None:
            raise CommandError(f"There is no cutting material '{opts['material']}'. Choose one of: "
                               + ", ".join(m.name for m in JC.LIBRARY.values())
                               + ", or give your own Johnson-Cook values: A= B= n= C= m= Tm=.",
                               chips=["cutting materials"])
    else:
        mat = ctx.session.project.material_for_body(work.id)
        if mat is not None:
            base = JC.find(mat.name)
    own = {k: v for k, v in opts.items() if k in _JC_KEYS}
    if own:
        kw = {}
        for k, v in own.items():
            attr, dim, unit, f = _JC_KEYS[k]
            kw[attr] = ctx.quantity(v, dim, unit) * f if dim else float(v)
        need = {"A", "B", "n", "C", "m", "T_melt"} - set(kw)
        if base is None and need:
            raise CommandError("Your own Johnson-Cook set needs all of A= B= n= C= m= Tm= (missing: "
                               + ", ".join(sorted(need)) + "), or a material= from the library to start from.")
        return JC.custom(f"{work.name} (own Johnson-Cook data)", base, **kw)
    if base is not None:
        return base
    name = ctx.assume("cutting material (Johnson-Cook)", work.name, "AISI 1045", "",
                      "the workpiece has no Johnson-Cook flow-stress data; AISI 1045 steel (Jaspers & Dautzenberg "
                      "2002) is used. Give material= or your own A= B= n= C= m= Tm=",
                      choices=[f"run cutting material={k}" for k in JC.LIBRARY])
    m = JC.find(str(name))
    if m is None:
        raise CommandError(f"There is no cutting material '{name}'.", chips=["cutting materials"])
    return m


def _cfg(ctx) -> dict:
    """Cutting settings given with tool motion / cutting mesh (cutting.json in the project data folder)."""
    import json
    p = ctx.session.data_dir / "cutting.json"
    if p.exists():
        try:
            return json.loads(p.read_text())
        except (OSError, ValueError):
            return {}
    return {}


def _save_cfg(ctx, cfg: dict, label: str) -> None:
    import json
    sp = getattr(ctx, "save_point", None)
    if callable(sp):
        sp(label)
    p = ctx.session.data_dir / "cutting.json"
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(cfg, indent=1))


def _supports(ctx, work, sense: float) -> tuple:
    """Supports of the 2-D cutting model from the person's fix / displace conditions on the workpiece.
    Returns ({"bottom": kind, "left": kind} or None when none was given, notes)."""
    import numpy as np
    held = {"bottom": set(), "left": set()}
    notes, any_given = [], False
    far = np.array([-1.0, 0.0, 0.0]) if sense < 0 else np.array([1.0, 0.0, 0.0])
    for st in ctx.project.studies:
        for c in st.constraints:
            if getattr(c, "suppressed", False) or c.kind not in ("fixed", "displacement"):
                continue
            for ref in c.targets:
                if ref.body != work.id or ref.kind != "face" or ref.index >= len(work.faces):
                    continue
                any_given = True
                f = work.faces[ref.index]
                n = None if f.normal is None else np.asarray(f.normal, float)
                lab = f"face {ref.index + 1}"
                if n is None:
                    notes.append(f"{work.name} {lab} ({c.name}) is not flat: not used by the cutting model")
                    continue
                if c.kind == "fixed":
                    dirs = {"x", "y"}
                else:
                    p = c.params or {}
                    dirs = set()
                    for k, d in (("ux", "x"), ("uy", "y")):
                        v = p.get(k)
                        if v is None:
                            continue
                        if abs(float(v)) > 0:
                            notes.append(f"{work.name} {lab}: the prescribed {k} = {v} is not used (the tool's "
                                         "motion loads the workpiece); the face is held in that direction")
                        dirs.add(d)
                if n[1] < -0.9:
                    held["bottom"] |= dirs
                elif float(n @ far) > 0.9:
                    held["left"] |= dirs
                elif n[1] > 0.9:
                    notes.append(f"{work.name} {lab} is the cut surface: it cannot be held in the cutting model "
                                 "(ignored)")
                elif abs(n[2]) > 0.9:
                    notes.append(f"{work.name} {lab} faces the width direction: the plane-strain model already "
                                 "holds the out-of-plane motion (ignored)")
                else:
                    notes.append(f"{work.name} {lab} is the end where the tool enters: holding it would block the "
                                 "chip (ignored)")
    if not any_given:
        return None, notes
    kind = lambda d: "fixed" if d == {"x", "y"} else (d.pop() if len(d) == 1 else "none")  # noqa: E731
    sup = {"bottom": kind(set(held["bottom"])), "left": kind(set(held["left"]))}
    if sup == {"bottom": "none", "left": "none"}:
        raise CommandError(f"None of the conditions on {work.name} holds its bottom or its far end, so the "
                           f"workpiece would fly away. Hold one: fix {work.name} face -y",
                           chips=[f"fix {work.name} face -y", f"faces of {work.name}"])
    return sup, notes


_SUP_TEXT = {"fixed": "fixed", "x": "held along the cut", "y": "held vertically", "none": "free"}


def _setup(ctx, args, opts, for_sim=True):
    from opencae.cutting import explicit2d as X
    from opencae.cutting import geometry as GEO
    work, tool = _bodies(ctx, args.get("work"), args.get("tool"))
    to_m = {"mm": 1e-3, "m": 1.0, "cm": 1e-2, "in": 0.0254, "um": 1e-6}.get(str(ctx.units.length).lower(), 1e-3)
    geo = GEO.read_setup(work, tool, to_m)
    f = geo["found"]
    q = lambda key, dim, unit: ctx.quantity(opts[key], dim, unit) if key in opts else None  # noqa: E731
    s = X.CutSetup()
    s.length, s.height = f["length"], f["height"]
    depth = q("depth", "length", "mm")
    s.depth = depth * 1e-3 if depth is not None else f.get("depth") or ctx.require(
        "depth of cut", "What is the depth of cut (uncut chip thickness)? It is not in the CAD: the tool's lowest "
        "point is not below the workpiece top.", ["run cutting depth=0.1mm"])
    width = q("width", "length", "mm")
    s.width = width * 1e-3 if width is not None else f.get("width") or ctx.require(
        "cutting width", "What is the cutting width?", ["run cutting width=1mm"])
    rake = q("rake", "angle", "deg")
    s.rake_deg = rake if rake is not None else (f["rake_deg"] if "rake_deg" in f else ctx.require(
        "rake angle", "What is the rake angle? No tool face facing the cut was found.", ["run cutting rake=5deg"]))
    clr = q("clearance", "angle", "deg")
    s.clearance_deg = clr if clr is not None else (f["clearance_deg"] if "clearance_deg" in f else ctx.assume(
        "clearance angle", tool.name, 5.0, "deg", "no flank face found on the tool"))
    rad = q("radius", "length", "mm")
    s.edge_radius = rad * 1e-3 if rad is not None else (f["edge_radius"] if "edge_radius" in f else ctx.assume(
        "edge radius", tool.name, 0.01, "mm", "no cylindrical edge face on the tool; a honed edge of 0.01 mm is "
        "used (a perfectly sharp edge cannot be modelled)") * 1e-3)
    cfg = _cfg(ctx)
    sp = q("speed", "velocity", "m/s")
    if sp is None and cfg.get("speed"):
        sp = float(cfg["speed"])
    s.speed = sp if sp is not None else ctx.assume(
        "cutting speed", work.name, 2.0, "m/s", "not given; 2 m/s (120 m/min) is a typical finishing speed for "
        "steel with a carbide tool")
    s.mu = float(opts["mu"]) if "mu" in opts else float(cfg["mu"]) if "mu" in cfg else ctx.assume(
        "tool-chip friction", tool.name, 0.3, "", "not given; Coulomb friction 0.2-0.5 is usual in cutting models "
        "of steel with carbide")
    mat = _material(ctx, work, opts)
    notes = list(geo["notes"])
    tmat = ctx.session.project.material_for_body(tool.id)
    if tmat is not None:
        ratio = tmat.youngs_modulus / mat.E if mat.E else float("inf")
        notes.append(f"tool material {tmat.name}: E {tmat.youngs_modulus / 1e9:.0f} GPa, {ratio:.1f} x the "
                     "workpiece's; the cutting model treats the tool as rigid"
                     + (" - questionable for a tool this soft" if ratio < 2 else ""))
    else:
        notes.append("the tool has no material: the cutting model treats it as rigid (assign one to check the tool's "
                     "stress with cutting tool loads)")
    sup, sup_notes = _supports(ctx, work, geo.get("sense", -1.0))
    notes += sup_notes
    if sup is None:
        sup = {"bottom": "fixed", "left": "x"}
        ctx.assume("cutting supports", work.name, "bottom fixed, far end held along the cut", "",
                   "no fix or displace condition on the workpiece; a clamped part is held this way",
                   [f"fix {work.name} face -y", f"fix {work.name} face -x"])
    s.supports = sup
    loaded = [ld.name for st in ctx.project.studies for ld in st.loads
              if any(getattr(r, "body", None) == work.id for r in ld.targets)]
    if loaded:
        notes.append("loads on the workpiece (" + ", ".join(loaded) + ") are not used by the cutting model: the "
                     "tool's motion loads it")
    if for_sim:
        mesh = str(opts.get("mesh") or cfg.get("mesh") or "medium").lower()
        if mesh in _MESH:
            s.elements_per_depth = _MESH[mesh]
        else:
            size = ctx.quantity(mesh, "length", "mm") * 1e-3
            if size <= 0:
                raise CommandError("The cutting mesh size must be greater than zero.")
            epd = int(round(s.depth / size))
            s.elements_per_depth = min(10, max(2, epd))
            if s.elements_per_depth != epd:
                notes.append(f"cutting mesh: {size * 1e3:g} mm gives {epd} elements through the depth of cut; "
                             f"limited to {s.elements_per_depth}")
        s.quality = str(opts.get("quality", "standard")).lower()
        if s.quality not in X.QUALITY_MASS_SCALING:
            raise CommandError("quality= is quick, standard or accurate.")
        if "separation" in opts:
            s.separation_strain = float(opts["separation"])
        cl = q("length", "length", "mm")
        t_cut = q("time", "time", "s")
        if cl is None and t_cut is None:
            if cfg.get("time"):
                t_cut = float(cfg["time"])
            elif cfg.get("length"):
                cl = float(cfg["length"]) * 1e3
        if t_cut is not None:
            if t_cut <= 0:
                raise CommandError("The cutting time must be greater than zero.")
            cl = s.speed * t_cut * 1e3
            notes.append(f"the tool moves for {t_cut * 1e3:.4g} ms at {s.speed:g} m/s: {cl:.4g} mm of cut")
        s.cut_length = cl * 1e-3 if cl is not None else min(0.6e-3, max(6 * s.depth, 0.3 * f["length"]))
        max_cut = f["length"] - 3 * s.depth
        if s.cut_length > max_cut:
            raise CommandError(
                f"A cut of {s.cut_length * 1e3:.4g} mm does not fit on the {f['length'] * 1e3:.4g} mm workpiece (at most "
                f"{max_cut * 1e3:.4g} mm, so the tool stays on the part). At {s.speed:g} m/s that is at most "
                f"{max_cut / s.speed * 1e3:.4g} ms: tool motion speed={s.speed:g}m/s time={max_cut / s.speed * 1e3:.3g}ms",
                chips=[f"tool motion speed={s.speed:g}m/s time={0.9 * max_cut / s.speed * 1e3:.3g}ms"])
        if s.cut_length > 1.0e-3:
            notes.append(f"a {s.cut_length * 1e3:.3g} mm cut takes about {s.cut_length / 0.6e-3:.1f} x as long to "
                         "compute as the default 0.6 mm")
        # the modelled window: the end of the workpiece the tool cuts through, a few depths deep, bottom fixed
        win_len = min(f["length"], s.cut_length + 10 * s.depth + 0.2e-3)
        win_h = min(f["height"], max(5 * s.depth, 0.4e-3))
        if win_len < f["length"] - 1e-9 or win_h < f["height"] - 1e-9:
            notes.append(f"modelled window: the last {win_len * 1e3:.3g} mm of the workpiece, {win_h * 1e3:.3g} mm "
                         f"deep; its bottom and far end carry the supports you set for the part's bottom and far end "
                         f"(the material between is far from the cut and taken as rigid)")
        s.length, s.height = win_len, win_h
    return work, tool, s, mat, notes


def _results_root(ctx):
    """Next to the project when it is saved; otherwise in the user folder (an unsaved project's scratch folder is
    deleted when the program ends, and the report must survive)."""
    import opencae
    if getattr(ctx.session, "path", None):
        return ctx.session.data_dir / "results" / "cutting"
    return opencae.home() / "results" / "cutting"


def _table(sim, est):
    fmt = lambda v: "-" if v is None or (isinstance(v, float) and v != v) else round(float(v), 4)  # noqa: E731
    rows = [
        ["cutting force Fc", "N", fmt(sim and sim["cutting_force_N"]), fmt(est["Fc_N"])],
        ["thrust force Ft", "N", fmt(sim and sim["thrust_force_N"]), fmt(est["Ft_N"])],
        ["specific cutting energy", "N/mm2", fmt(sim and sim["specific_cutting_energy_N_mm2"]),
         fmt(est["specific_cutting_energy_N_mm2"])],
        ["chip thickness", "mm", fmt(sim and sim["chip_thickness_mm"]), fmt(est["chip_thickness_mm"])],
        ["shear angle", "deg", fmt(sim and sim["shear_angle_deg"]), fmt(est["shear_angle_deg"])],
        ["max temperature", "C", fmt(sim and sim["max_temperature_C"]), fmt(est["shear_plane_temperature_C"])],
        ["max plastic strain", "-", fmt(sim and sim["max_plastic_strain"]), fmt(est["equivalent_strain"])],
    ]
    if sim:
        rows += [["max von Mises below the cut line", "MPa", fmt(sim["max_von_mises_below_cut_MPa"]), "-"],
                 ["plastic layer under the machined surface", "mm", fmt(sim["plastic_layer_depth_mm"]), "-"]]
    cols = ["result", "unit"] + (["simulation (2-D explicit FE)"] if sim else []) + ["hand estimate (Merchant)"]
    if not sim:
        rows = [[r[0], r[1], r[3]] for r in rows]
    return Table(cols, rows)


@command("cutting materials", "cutting materials",
         "List the Johnson-Cook flow-stress data available for cutting simulations, with their sources",
         ["cutting materials"], GROUP)
def cutting_materials(ctx, args, opts):
    from opencae.cutting import materials as JC
    rows = [[m.name, round(m.A / 1e6, 1), round(m.B / 1e6, 1), m.n, m.C, m.m, m.T_melt, m.source]
            for m in JC.LIBRARY.values()]
    return Reply("Johnson-Cook data (flow stress = (A + B eps^n)(1 + C ln rate*)(1 - T*^m)). Published sets: check "
                 "them against data for your exact material and heat treatment.", "info",
                 table=Table(["material", "A MPa", "B MPa", "n", "C", "m", "T melt C", "source"], rows),
                 chips=["cutting estimate", "run cutting"])


@command("cutting estimate", ["cutting estimate [on {work}] [with {tool}]"],
         "Hand estimate of an orthogonal cut (Merchant shear plane + Johnson-Cook): forces, chip thickness, shear "
         "angle, temperature - instant, no simulation", ["cutting estimate", "cutting estimate speed=3m/s mu=0.4"],
         GROUP, options=_OPTS, slots={"work": "component", "tool": "component"})
def cutting_estimate(ctx, args, opts):
    from opencae.cutting import mechanics as ME
    work, tool, s, mat, notes = _setup(ctx, args, opts, for_sim=False)
    est = ME.merchant(mat, s.depth, s.width, s.speed, s.rake_deg, s.mu)
    text = (f"Hand estimate for cutting {work.name} with {tool.name}: depth {s.depth * 1e3:g} mm, width "
            f"{s.width * 1e3:g} mm, rake {s.rake_deg:.1f} deg, {s.speed:g} m/s, friction {s.mu:g}, {mat.name}. "
            f"Cutting force {est['Fc_N']:.1f} N, thrust {est['Ft_N']:.1f} N. This is a first estimate "
            "(Merchant overpredicts the shear angle for many materials); run cutting simulates the chip.")
    return Reply(text, "ok", table=_table(None, est), chips=["run cutting", "cutting materials"],
                 data={"estimate": est, "notes": notes})


@command("run cutting", ["run cutting [on {work}] [with {tool}]"],
         "Simulate the orthogonal cut: chip formation, cutting and thrust forces, stress, plastic strain and "
         "temperature in the workpiece and chip (2-D explicit finite elements, Johnson-Cook plasticity)",
         ["run cutting", "run cutting material=1045 speed=2m/s mu=0.3", "run cutting on Workpiece with Tool mesh=fine"],
         GROUP, heavy=True, options=_OPTS, slots={"work": "component", "tool": "component"})
def run_cutting(ctx, args, opts):
    from opencae.cutting import explicit2d as X
    from opencae.cutting import mechanics as ME
    from opencae.cutting import report as RP
    work, tool, s, mat, notes = _setup(ctx, args, opts, for_sim=True)
    est = ME.merchant(mat, s.depth, s.width, s.speed, s.rake_deg, s.mu)
    folder = _results_root(ctx) / time.strftime("%Y%m%d-%H%M%S")

    def work_fn(job):
        last = [0.0]

        def prog(frac, msg):
            if frac - last[0] >= 0.05:
                last[0] = frac
                job.say(f"{frac * 100:.0f} % {msg}")
        r = X.run(mat, s, progress=prog, cancelled=lambda: job.cancelled)
        if r["status"] == "unstable":
            raise RuntimeError("the simulation became unstable (an element collapsed faster than the step "
                               "could follow). Try mesh=coarse, a lower speed, or length= shorter.")
        RP.save(r, folder)
        imgs = RP.plots(r, folder)
        page = RP.write_html(r, est, folder, imgs)
        return {"summary": r["summary"], "folder": str(folder), "report": str(page), "status": r["status"]}

    def finish(job):
        if job.status != "done":
            return Reply(f"The cutting simulation did not finish: {job.error or job.status}.", "err",
                         chips=["cutting estimate"])
        m = job.result["summary"]
        ctx.engine.last_cutting = job.result
        rel = m["reliability"]
        warn = ("INDICATIVE result (a 2-D explicit model without remeshing: forces moved -35 % to +15 % across "
                "settings in our check). " + ("Checks of this run: " + "; ".join(rel["issues"]) + ". "
                                              if rel["issues"] else ""))
        text = warn + (f"Cutting simulated ({mat.name}, depth {s.depth * 1e3:g} mm, rake {s.rake_deg:.1f} deg, "
                f"{s.speed:g} m/s): cutting force {m['cutting_force_N']:.1f} N, thrust {m['thrust_force_N']:.1f} N, "
                f"chip {m['chip_thickness_mm']:.3f} mm thick (shear angle {m['shear_angle_deg']:.1f} deg), "
                f"up to {m['max_temperature_C']:.0f} C. In the workpiece below the cut line the von Mises stress "
                f"reaches {m['max_von_mises_below_cut_MPa']:.0f} MPa (yield starts at {mat.A / 1e6:.0f} MPa). "
                f"Report: {job.result['report']}")
        if job.result["status"] == "cancelled":
            text = "Stopped early - the numbers cover the part that ran. " + text
        return Reply(text, "warn" if rel["issues"] else "ok", table=_table(m, est),
                     chips=["show cutting", "cutting estimate"],
                     data={"summary": m, "estimate": est, "folder": job.result["folder"],
                           "report": job.result["report"], "notes": notes + m["limitations"]})

    return ctx.run(f"Cutting {work.name} with {tool.name}", work_fn, finish, kind="cutting", study="cutting")


@command("show cutting", "show cutting",
         "Open the report of the last cutting simulation (fields, forces, stress below the tool, animation)",
         ["show cutting"], GROUP)
def show_cutting(ctx, args, opts):
    from pathlib import Path
    last = getattr(ctx.engine, "last_cutting", None)
    page = None
    if last:
        page = last["report"]
    else:
        root = _results_root(ctx)
        runs = sorted(root.glob("*/report.html")) if root.is_dir() else []
        page = str(runs[-1]) if runs else None
    if not page or not Path(page).is_file():
        raise CommandError("There is no cutting result yet. Run one first: run cutting", chips=["run cutting"])
    ctx.engine.emit("open_file", page)
    return Reply(f"Cutting report: {page}", "ok", data={"report": page})


# ------------------------------------------------------------------------------------------------ set-up steps
@command("tool motion", "tool motion",
         "The tool's prescribed motion for the cutting simulation: cutting speed and how far it cuts",
         ["tool motion speed=3m/s", "tool motion speed=3m/s time=0.2ms", "tool motion speed=180m/min length=0.5mm"],
         GROUP,
         options={"speed": "cutting speed (m/s, mm/s or m/min), required",
                  "time": "how long the tool moves, e.g. 0.2ms or 200us (the cut length = speed x time)",
                  "length": "how far the tool cuts (default 6 x depth, at most 0.6 mm); or give time=",
                  "dir": "-x or +x: the direction the tool moves (checked against the CAD)",
                  "mu": "tool-chip Coulomb friction (default 0.3, assumed)"})
def tool_motion(ctx, args, opts):
    if "speed" not in opts:
        raise CommandError("Give the cutting speed: tool motion speed=3m/s")
    sp = ctx.quantity(opts["speed"], "velocity", "m/s")
    if sp <= 0:
        raise CommandError("The cutting speed must be greater than zero.")
    cfg = _cfg(ctx)
    cfg["speed"] = sp
    txt = f"The tool moves at {sp:g} m/s ({sp * 60:g} m/min)"
    if "length" in opts and "time" in opts:
        raise CommandError("Give either time= or length= (one follows from the other and the speed).")
    if "length" in opts:
        L = ctx.quantity(opts["length"], "length", "mm") * 1e-3
        if L <= 0:
            raise CommandError("length= must be greater than zero.")
        cfg["length"] = L
        cfg.pop("time", None)
        txt += f" over {L * 1e3:g} mm ({L / sp * 1e3:.4g} ms)"
    if "time" in opts:
        T = ctx.quantity(opts["time"], "time", "s")
        if T <= 0:
            raise CommandError("time= must be greater than zero, e.g. time=0.2ms")
        cfg["time"] = T
        cfg.pop("length", None)
        txt += f" for {T * 1e3:.4g} ms ({sp * T * 1e3:.4g} mm of cut)"
    if "dir" in opts:
        from opencae.cutting import geometry as GEO
        work, tool = _bodies(ctx, None, None)
        geo = GEO.read_setup(work, tool, 1e-3)
        want = str(opts["dir"]).strip().lower()
        if want not in ("-x", "+x"):
            raise CommandError("dir= is -x or +x (the cut runs along x; the workpiece top faces +y).")
        if want != geo["found"]["direction"]:
            raise CommandError(f"In the CAD the tool sits on the side that makes it move {geo['found']['direction']}"
                               f", not {want}. Move the tool in the CAD, or leave dir= out.")
    if "time" in opts or "length" in opts:            # the cut must fit on the workpiece
        try:
            from opencae.cutting import geometry as GEO
            work, tool = _bodies(ctx, None, None)
            to_m = {"mm": 1e-3, "m": 1.0, "cm": 1e-2, "in": 0.0254, "um": 1e-6}.get(str(ctx.units.length).lower(), 1e-3)
            f = GEO.read_setup(work, tool, to_m)["found"]
        except CommandError:
            f = {}
        if f.get("length") and f.get("depth"):
            cut = cfg.get("length") or sp * cfg["time"]
            max_cut = f["length"] - 3 * f["depth"]
            if cut > max_cut:
                raise CommandError(
                    f"A cut of {cut * 1e3:.4g} mm does not fit on the {f['length'] * 1e3:.4g} mm workpiece (at most "
                    f"{max_cut * 1e3:.4g} mm, so the tool stays on the part). At {sp:g} m/s that is at most "
                    f"{max_cut / sp * 1e3:.4g} ms.",
                    chips=[f"tool motion speed={sp:g}m/s time={0.9 * max_cut / sp * 1e3:.3g}ms"])
    if "mu" in opts:
        mu = float(opts["mu"])
        if not 0 <= mu < 2:
            raise CommandError("mu= is a friction coefficient between 0 and about 1.")
        cfg["mu"] = mu
        txt += f", friction {mu:g} on the tool"
    _save_cfg(ctx, cfg, "tool motion")
    return Reply(txt + ", along the workpiece towards its far end, at the depth of cut read from the CAD. This is "
                 "the loading of the cutting simulation (a prescribed velocity of the rigid tool).", "ok",
                 chips=["cutting setup", "run cutting"])


@command("cutting mesh", "cutting mesh {level}",
         "Element size of the cutting simulation's workpiece mesh: medium (4 elements through the depth of cut), "
         "fine (6) or a size such as 0.02mm", ["cutting mesh medium", "cutting mesh fine", "cutting mesh 0.02mm"],
         GROUP, slots={"level": "level"})
def cutting_mesh(ctx, args, opts):
    lev = str(args["level"]).strip().lower()
    if lev not in _MESH:
        try:
            size = ctx.quantity(lev, "length", "mm")
        except Exception:  # noqa: BLE001
            raise CommandError("cutting mesh medium | fine | an element size such as 0.02mm")
        if size <= 0:
            raise CommandError("The element size must be greater than zero.")
    cfg = _cfg(ctx)
    cfg["mesh"] = lev
    _save_cfg(ctx, cfg, "cutting mesh")
    return Reply(f"Cutting mesh: {lev}. The workpiece is meshed with quadrilaterals of this size in the cut zone, "
                 "growing towards the bottom; the tool is rigid and not meshed in the cutting simulation (use assign "
                 "mesh ... to Tool for its stress check).", "ok", chips=["cutting setup", "run cutting"])


@command("cutting setup", ["cutting setup [on {work}] [with {tool}]"],
         "Show everything the cutting simulation will use: parts, materials, geometry, mesh, supports, tool motion, "
         "and what is assumed", ["cutting setup"], GROUP, options=_OPTS, slots={"work": "component", "tool": "component"})
def cutting_setup(ctx, args, opts):
    from opencae.cutting import explicit2d as X
    work, tool, s, mat, notes = _setup(ctx, args, opts, for_sim=True)
    h = s.depth / s.elements_per_depth
    rows = [["workpiece", work.name, f"material {mat.name} (Johnson-Cook A {mat.A / 1e6:.0f} MPa, B "
                                     f"{mat.B / 1e6:.0f} MPa, n {mat.n:g}, C {mat.C:g}, m {mat.m:g})"],
            ["tool", tool.name, f"rigid; rake {s.rake_deg:.2f} deg, clearance {s.clearance_deg:.2f} deg, edge radius "
                                f"{s.edge_radius * 1e3:.3g} mm"],
            ["depth of cut / width", "", f"{s.depth * 1e3:.4g} mm / {s.width * 1e3:.4g} mm"],
            ["mesh (workpiece)", "", f"{s.elements_per_depth} elements through the depth of cut ({h * 1e3:.3g} mm) "
                                     "in the cut zone"],
            ["supports", work.name, f"bottom {_SUP_TEXT[s.supports['bottom']]}, far end "
                                    f"{_SUP_TEXT[s.supports['left']]}"],
            ["loading (tool motion)", tool.name, f"{s.speed:g} m/s over {s.cut_length * 1e3:.3g} mm"],
            ["friction tool-chip", "", f"{s.mu:g}"],
            ["modelled window", "", f"{s.length * 1e3:.3g} x {s.height * 1e3:.3g} mm"]]
    text = "Cutting simulation set-up:"
    if notes:
        text += "\n" + "\n".join(f"- {n}" for n in notes)
    made = [f"- assumed: {a.topic} = {a.value} {a.unit} ({a.reason})" for a in ctx.made]
    if made:
        text += "\n" + "\n".join(made)
    return Reply(text, "ok", table=Table(["item", "part", "value"], rows), chips=["run cutting", "cutting estimate"])


@command("cutting tool loads", ["cutting tool loads [on {tool}]"],
         "Put the cutting and thrust forces of the last cutting simulation (else the hand estimate) on the tool's "
         "rake face and hold its shank, ready for run structural on the tool",
         ["cutting tool loads", "cutting tool loads face=6"], GROUP,
         options={"face": "the face that carries the forces (default: the rake face found in the CAD)",
                  "hold": "faces to hold, e.g. 4,7 (default: the shank faces looking away from the cut and up)"},
         slots={"tool": "component"})
def cutting_tool_loads(ctx, args, opts):
    from opencae.cutting import geometry as GEO
    from opencae.cutting import mechanics as ME
    work, tool = _bodies(ctx, None, args.get("tool"))
    to_m = {"mm": 1e-3, "m": 1.0, "cm": 1e-2, "in": 0.0254, "um": 1e-6}.get(str(ctx.units.length).lower(), 1e-3)
    geo = GEO.read_setup(work, tool, to_m)
    last = getattr(ctx.engine, "last_cutting", None)
    if last:
        Fc, Ft = last["summary"]["cutting_force_N"], last["summary"]["thrust_force_N"]
        src = "the last cutting simulation"
    else:
        _w, _t, s, mat, _n = _setup(ctx, {}, opts, for_sim=False)
        est = ME.merchant(mat, s.depth, s.width, s.speed, s.rake_deg, s.mu)
        Fc, Ft = est["Fc_N"], est["Ft_N"]
        src = "the hand estimate (no cutting simulation in this session)"
    face = int(opts["face"]) - 1 if opts.get("face") else geo["faces"].get("rake")
    if face is None:
        raise CommandError("No rake face was found on the tool; name it: cutting tool loads face=<n> (see faces of "
                           f"{tool.name})", chips=[f"faces of {tool.name}"])
    hold = [int(x) - 1 for x in str(opts["hold"]).split(",")] if opts.get("hold") else geo["faces"].get("shank", [])
    if not hold:
        raise CommandError(f"Name the faces that hold the tool: cutting tool loads hold=4,7 (see faces of "
                           f"{tool.name})", chips=[f"faces of {tool.name}"])
    sense = geo.get("sense", -1.0)
    dx = "-x" if sense > 0 else "+x"
    out = []
    for f in hold:
        r = ctx.engine.execute(f'fix "{tool.name}" face {f + 1}')
        if not r.ok:
            raise CommandError(r.text)
        out.append(r.text)
    flip = {"+x": "-x", "-x": "+x", "+y": "-y"}
    for F, d in ((Fc, dx), (Ft, "+y")):          # on the tool: against its motion, and pushed up off the work
        if abs(F) < 1e-12:
            continue
        d = d if F > 0 else flip[d]
        r = ctx.engine.execute(f'load "{tool.name}" face {face + 1} force={abs(F):.6g}N dir={d}')
        if not r.ok:
            raise CommandError(r.text)
        out.append(r.text)
    text = (f"Tool loads from {src}: cutting force {Fc:.4g} N and thrust {Ft:.4g} N, spread over face {face + 1} "
            f"(the rake face); the tool is held on face(s) {', '.join(str(h + 1) for h in hold)}.\n"
            + "\n".join(out) + "\nThe real contact is only the first few tenths of a millimetre of the rake face "
            "near the edge, so spreading the force over the whole face underestimates the stress at the edge. "
            f"Assign the tool's material and mesh, then: run structural on {tool.name}")
    return Reply(text, "ok", chips=[f"assign mesh medium to {tool.name}", f"run structural on {tool.name}"],
                 data={"Fc_N": Fc, "Ft_N": Ft, "face": face + 1, "hold": [h + 1 for h in hold]})
