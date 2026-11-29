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
    sp = q("speed", "velocity", "m/s")
    s.speed = sp if sp is not None else ctx.assume(
        "cutting speed", work.name, 2.0, "m/s", "not given; 2 m/s (120 m/min) is a typical finishing speed for "
        "steel with a carbide tool")
    s.mu = float(opts["mu"]) if "mu" in opts else ctx.assume(
        "tool-chip friction", tool.name, 0.3, "", "not given; Coulomb friction 0.2-0.5 is usual in cutting models "
        "of steel with carbide")
    mat = _material(ctx, work, opts)
    notes = list(geo["notes"])
    if for_sim:
        s.elements_per_depth = _MESH.get(str(opts.get("mesh", "medium")).lower(), 6)
        s.quality = str(opts.get("quality", "standard")).lower()
        if s.quality not in X.QUALITY_MASS_SCALING:
            raise CommandError("quality= is quick, standard or accurate.")
        if "separation" in opts:
            s.separation_strain = float(opts["separation"])
        cl = q("length", "length", "mm")
        s.cut_length = cl * 1e-3 if cl is not None else min(0.6e-3, max(6 * s.depth, 0.3 * f["length"]))
        # the modelled window: the end of the workpiece the tool cuts through, a few depths deep, bottom fixed
        win_len = min(f["length"], s.cut_length + 10 * s.depth + 0.2e-3)
        win_h = min(f["height"], max(5 * s.depth, 0.4e-3))
        if win_len < f["length"] - 1e-9 or win_h < f["height"] - 1e-9:
            notes.append(f"modelled window: the last {win_len * 1e3:.3g} mm of the workpiece, {win_h * 1e3:.3g} mm "
                         f"deep, fixed at its bottom and far end (the rest of the part is far from the cut)")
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
