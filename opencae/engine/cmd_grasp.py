"""Grasp commands: the gripper's finger mechanism read from the CAD (closed loops allowed), grasp statics
(scooping with a passive or active roller, Begey, Yigit & Gosselin 2025, Eq. 1-2), drive forces (motor, gears,
series-elastic spring, roller), a check of the drives against the requirement, and a contact simulation.

    find pins | pins | add pin between A and B at=x,y,z | remove pin NAME | weld A to B
    grasp ground PART | grasp input PIN | grasp finger PART | grasp thumb PART
    run linkage [from=-180deg to=180deg step=2deg tolerance=0.5mm]
    grasp object [NAME] mass= height= length= width=
    scoop analysis [preset=paper] attack= tilt= contact= mu_thumb= mu_roller= roller_force=0,-0.5,-1N
    finger drive torque=4.4mNm ratio=24,7:5b,20w [eff=] [spring=0.5Nm/rad]
    roller drive torque=4.4mNm ratio=5.4,3:2,40w [radius=9mm]
    grasp check | simulate scoop [fc=8N speed=20mm/s pile=2 mu_between=0.3] | show grasp
    example roller gripper
"""
from __future__ import annotations

import math
import time
from pathlib import Path

import numpy as np

from opencae.engine.core import CommandError, Reply, Table, command

GROUP = "Grasp"

PAPER = {"mass": 0.15, "height": 12.0, "length": 120.0, "width": 60.0, "contact": 80.0, "attack": 35.0, "tilt": 0.0,
         "mu_thumb": 0.4, "mu_roller": 0.8, "roller_force": [0.0, -0.5, -1.0]}
PAPER_SOURCE = ("Begey, Yigit & Gosselin, 'Design, Analysis and Experimental Validation of a Gripper With Active "
                "Surface for Enhanced Grasping', IFAC PapersOnLine 59-18 (2025) 67-72, Section 4 and Fig. 6 "
                "(book: 0.15 kg, 12 x 120 mm, l_c 80 mm, alpha 35 deg, phi 0, mu_t 0.4 ABS-steel, mu_f 0.8 "
                "rubber-steel); width 60 mm is ours (the 2-D model does not use it)")


# ------------------------------------------------------------------------------------------------ helpers
def _cfg(ctx) -> dict:
    from opencae.grasp import model as M
    return M.load_settings(ctx.session.data_dir)


def _save_cfg(ctx, cfg: dict, label: str) -> None:
    from opencae.grasp import model as M
    sp = getattr(ctx, "save_point", None)
    if callable(sp):
        sp(label)
    M.save_settings(ctx.session.data_dir, cfg)


def _root(ctx) -> Path:
    """Results folder: next to a saved project, else in the user folder (an unsaved project's scratch folder is
    removed when the program ends)."""
    import opencae
    if getattr(ctx.session, "path", None):
        return ctx.session.data_dir / "results" / "grasp"
    return opencae.home() / "results" / "grasp"


def _len_m(ctx) -> float:
    return {"mm": 1e-3, "m": 1.0, "cm": 1e-2, "in": 0.0254, "um": 1e-6}.get(str(ctx.units.length).lower(), 1e-3)


def _grounded_parts(ctx) -> list:
    asm = getattr(ctx.project, "assembly", None)
    out = []
    if asm is not None:
        for rb in asm.bodies:
            if getattr(rb, "grounded", False):
                for cid in rb.component_ids:
                    c = asm.component(cid)
                    if c is not None:
                        out.append(c.body_id)
    return out


def _build(ctx):
    from opencae.grasp import model as M
    try:
        return M.build(ctx.session, ctx.project, _cfg(ctx), _grounded_parts(ctx))
    except ValueError as exc:
        raise CommandError(str(exc), chips=["list components", "pins"])


def _part(ctx, text: str) -> str:
    from opencae.grasp import model as M
    shapes, names = M.part_shapes(ctx.session, ctx.project)
    hit = M.find_by_name(names, text)
    if not hit:
        raise CommandError(f"There is no part '{text}'.", chips=["list components"])
    return names[hit[0]]


def _f(v, nd=4):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "-"
    return round(float(v), nd)


# ------------------------------------------------------------------------------------------------ pins
@command("find pins", ["find pins", "pins"],
         "Find the finger mechanism in the CAD: pins (coaxial holes), parts fixed together, rollers, ground, input",
         ["find pins", "pins"], GROUP)
def find_pins(ctx, args, opts):
    from opencae.grasp import linkage as L
    mdl = _build(ctx)
    sol = L.Solver(mdl["mech"], mdl["input"])
    mob = sol.mobility()
    rows = [[p["name"], mdl["names"][p["a"]], mdl["names"][p["b"]],
             ", ".join(f"{v:.4g}" for v in np.asarray(p["point"], float)), p["source"]] for p in mdl["pins"]]
    text = (f"{len(mdl['pins'])} pins. Linkage: {mob['bodies']} moving bodies, {mob['dof']} degree(s) of freedom"
            + (f", {mob['redundant_constraints']} redundant constraint(s) (a parallelogram or other over-constraint; "
               "accepted)" if mob["redundant_constraints"] else "")
            + f". Input: {mdl['input']}.")
    kind = "ok"
    if mob["dof_with_input"] > 0:
        kind = "warn"
        text += (f" With the input held the linkage still has {mob['dof_with_input']} free motion(s) in the CAD "
                 "position: it is underactuated, a pin is missing, or the position is singular (for example a "
                 "parallelogram whose offset is perpendicular to the path).")
    if mob["dof"] == 0:
        kind = "warn"
        text += " The linkage cannot move (0 degrees of freedom): check the pins."
    notes = mdl["notes"] + [f"assumed: {a}" for a in mdl["assumed"]]
    if notes:
        text += "\n" + "\n".join(f"- {n}" for n in notes)
    return Reply(text, kind, table=Table(["pin", "part", "part", "position", "source"], rows, "Pins"),
                 chips=["run linkage", "remove pin <name>", "add pin between <a> and <b> at=x,y,z"],
                 data={"mobility": mob, "input": mdl["input"]})


@command("add pin", "add pin between {a} and {b}", "Add a pin (hinge) between two parts at a point; loops allowed",
         ["add pin between Coupler and Finger at=40,80,0"], GROUP,
         options={"at": "point on the pin axis x,y,z (project units)", "name": "pin name"},
         slots={"a": "component", "b": "component"})
def add_pin(ctx, args, opts):
    if not opts.get("at"):
        raise CommandError("Give the pin position: add pin between A and B at=x,y,z")
    try:
        at = [float(v) for v in opts["at"].replace(" ", "").split(",")]
    except ValueError:
        raise CommandError("at=x,y,z with three numbers")
    if len(at) != 3:
        raise CommandError("at=x,y,z with three numbers")
    a, b = _part(ctx, args["a"]), _part(ctx, args["b"])
    cfg = _cfg(ctx)
    name = opts.get("name") or f"{a}-{b} (hand)"
    cfg.setdefault("pins", []).append({"name": name, "a": a, "b": b, "at": at})
    _save_cfg(ctx, cfg, f"add pin {name}")
    return Reply(f"Pin '{name}' added between {a} and {b} at {at}.", "ok", chips=["pins", "run linkage"])


@command("remove pin", "remove pin {name}", "Ignore a found pin, or delete one added by hand", ["remove pin Base-Crank"],
         GROUP, slots={"name": "pin"})
def remove_pin(ctx, args, opts):
    cfg = _cfg(ctx)
    nm = args["name"].strip()
    before = len(cfg.get("pins", []))
    cfg["pins"] = [p for p in cfg.get("pins", []) if p["name"].lower() != nm.lower()]
    if len(cfg["pins"]) == before:
        cfg.setdefault("removed_pins", []).append(nm)
    _save_cfg(ctx, cfg, f"remove pin {nm}")
    return Reply(f"Pin '{nm}' removed.", "ok", chips=["pins"])


@command("weld", "weld {a} to {b}", "Fix one part rigidly to another (no relative motion)", ["weld Pad to Finger"],
         GROUP, slots={"a": "component", "b": "component"})
def weld(ctx, args, opts):
    a, b = _part(ctx, args["a"]), _part(ctx, args["b"])
    cfg = _cfg(ctx)
    cfg.setdefault("welds", []).append([a, b])
    _save_cfg(ctx, cfg, f"weld {a} to {b}")
    return Reply(f"{a} is fixed to {b}.", "ok", chips=["pins"])


def _setter(key: str, what: str):
    def fn(ctx, args, opts):
        cfg = _cfg(ctx)
        val = args["x"].strip()
        if key in ("ground",):
            cfg[key] = [_part(ctx, v) for v in val.replace(" and ", ",").split(",") if v.strip()]
        elif key == "input":
            cfg[key] = val
        else:
            cfg[key] = _part(ctx, val)
        _save_cfg(ctx, cfg, f"grasp {key} {val}")
        return Reply(f"{what}: {cfg[key] if not isinstance(cfg[key], list) else ', '.join(cfg[key])}.", "ok",
                     chips=["pins", "run linkage"])
    return fn


command("grasp ground", "grasp ground {x}", "Parts fixed to the world (the gripper base)", ["grasp ground Base"], GROUP,
        slots={"x": "component"})(_setter("ground", "Ground"))
command("grasp input", "grasp input {x}", "The driven pin (the motor's or SEA's output)", ["grasp input Base-Crank"],
        GROUP, slots={"x": "pin"})(_setter("input", "Input pin"))
command("grasp finger", "grasp finger {x}", "The moving jaw (default: the part carrying the roller)",
        ["grasp finger Finger"], GROUP, slots={"x": "component"})(_setter("finger", "Finger"))
command("grasp thumb", "grasp thumb {x}", "The opposing jaw (default: a part named thumb, jaw or palm)",
        ["grasp thumb Thumb"], GROUP, slots={"x": "component"})(_setter("thumb", "Thumb"))


# ------------------------------------------------------------------------------------------------ linkage
@command("run linkage", "run linkage",
         "Move the finger mechanism through its range: path of the roller or fingertip and how straight it is, "
         "finger parallelism, opening, force per input torque",
         ["run linkage", "run linkage from=-120deg to=120deg tolerance=0.2mm"], GROUP,
         options={"from": "lowest input angle (default -180deg; the sweep stops earlier where the loop cannot close)",
                  "to": "highest input angle (default 180deg)", "step": "angle step (default 2deg)",
                  "tolerance": "straight-line tolerance (default 0.5 mm)"})
def run_linkage(ctx, args, opts):
    from opencae.grasp import linkage as L
    from opencae.grasp import model as M
    from opencae.grasp import report as RP
    mdl = _build(ctx)
    sol = L.Solver(mdl["mech"], mdl["input"])
    mob = sol.mobility()
    if mob["dof"] == 0:
        raise CommandError("The linkage cannot move (0 degrees of freedom). Check the pins (find pins).",
                           chips=["find pins"])
    q_lo = math.radians(ctx.quantity(opts.get("from", "-180deg"), "angle", "deg"))
    q_hi = math.radians(ctx.quantity(opts.get("to", "180deg"), "angle", "deg"))
    step = math.radians(ctx.quantity(opts.get("step", "2deg"), "angle", "deg"))
    unit = str(ctx.units.length)
    tol = ctx.quantity(opts.get("tolerance", "0.5mm"), "length", unit)
    try:
        res = sol.sweep(q_lo, q_hi, step, mdl["size"])
    except ValueError as exc:
        raise CommandError(str(exc), chips=["find pins"])
    notes = list(mdl["notes"])
    finger = mdl["finger"]
    spin = next((s for s in mdl["spinners"] if s["carrier"] == finger), None) if finger else None
    pts = {}
    if spin is not None:
        key = f"{spin['name']} centre"
        pts[key] = (spin["carrier"], spin["centre"])
    else:
        cfgp = _cfg(ctx).get("points", {})
        key = None
        for nm, p in cfgp.items():
            hit = M.find_by_name(mdl["names"], p["body"])
            if hit:
                pts[nm] = (mdl["uf"].find(hit[0]), mdl["to2"](np.asarray(p["at"], float)))
                key = key or nm
        if key is None:
            g = finger if finger is not None else next(iter(sol.idx))
            key = f"{mdl['group_names'][g]} centre"
            pts[key] = (g, mdl["mech"].centres[g])
            notes.append(f"no roller found: followed the centre of {mdl['group_names'][g]} (mark a fingertip point "
                         "to follow it instead)")
    for p in mdl["mech"].pins:
        if p.a in sol.idx or p.b in sol.idx:
            body = p.b if p.b in sol.idx else p.a
            pts[f"pin {p.name}"] = (body, p.p)
    paths = L.point_paths(sol, res, pts)
    straight = L.straightness(paths[key], tol)
    fg = finger if finger is not None else pts[key][0]
    thumb_g = mdl["uf"].find(mdl["thumb_parts"][0]) if mdl["thumb_parts"] else None
    fa = np.degrees([sol.theta(z, fg) - (sol.theta(z, thumb_g) if thumb_g else 0.0) for z in res["z"]])
    i0, i1 = straight["straight_from"], straight["straight_to"]
    # jaw gap and force transmission
    gap = fpt = None
    n = len(res["z"])
    if finger is not None and mdl["thumb_parts"]:
        idx = sorted(set(np.linspace(0, n - 1, min(n, 90)).astype(int).tolist()))
        gs = [M.jaw_gap(mdl, sol, res["z"][i]) for i in idx]
        if all(g is not None for g in gs):
            gap = np.interp(np.arange(n), idx, [g["gap"] for g in gs])
            dirs = np.array([g["direction"] if g["direction"] is not None else [np.nan, np.nan] for g in gs])
            dirs = np.column_stack([np.interp(np.arange(n), idx, dirs[:, 0]), np.interp(np.arange(n), idx, dirs[:, 1])])
            v = L.point_rates(sol, res, pts[key][0], pts[key][1]) * _len_m(ctx)
            along = np.abs((v * dirs).sum(1))
            with np.errstate(divide="ignore"):
                fpt = np.where(along > 1e-12, 1.0 / along, np.inf)
    rep = {"q": res["q"], "key": key, "straight": straight, "finger_angle_deg": fa, "gap": gap,
           "force_per_torque": fpt, "mobility": mob, "input": mdl["input"], "unit": unit,
           "stopped": [res["stopped_low"], res["stopped_high"]], "notes": notes, "assumed": mdl["assumed"]}
    ctx.engine.last_grasp_linkage = rep
    q = np.degrees(res["q"])
    rot = float(np.ptp(fa[i0:i1 + 1])) if i1 > i0 else 0.0
    lines = [f"Finger mechanism moved by {mdl['input']}: {mob['bodies']} moving bodies, {mob['dof']} degree(s) of "
             f"freedom; input from {q[0]:.0f} to {q[-1]:.0f} deg"
             + (" (the loop cannot close beyond: a dead point or the end of its range)"
                if res["stopped_low"] is not None or res["stopped_high"] is not None else "") + "."]
    lines.append(f"{key} moves on a straight line within {tol:g} {unit} over {straight['straight_length']:.4g} {unit} "
                 f"(input {q[i0]:.0f} to {q[i1]:.0f} deg; largest deviation there {straight['straight_deviation']:.3g}"
                 f" {unit}); over the whole range it deviates up to {straight['max_deviation_whole']:.3g} {unit}.")
    lines.append(f"Over the straight part the finger turns by {rot:.3g} deg relative to the "
                 f"{'thumb' if thumb_g is not None else 'ground'} (0 = stays parallel).")
    table_rows = [["straight-line stroke", unit, _f(straight["straight_length"])],
                  ["deviation from the line on that stroke", unit, _f(straight["straight_deviation"])],
                  ["finger rotation on that stroke", "deg", _f(rot)]]
    if gap is not None:
        g_s = gap[i0:i1 + 1]
        lines.append(f"Opening (closest distance finger side to thumb) on the straight part: {g_s.min():.4g} to "
                     f"{g_s.max():.4g} {unit}; over the whole motion {gap.min():.4g} to {gap.max():.4g} {unit}.")
        f_s = fpt[i0:i1 + 1]
        fin = f_s[np.isfinite(f_s)]
        if fin.size:
            lines.append(f"Force at {key} towards the thumb per N m at the input (no friction, rigid links): "
                         f"{fin.min():.4g} to {fin.max():.4g} N on the straight part.")
        table_rows += [["opening on the straight part", unit, f"{g_s.min():.4g} - {g_s.max():.4g}"],
                       ["opening over the motion", unit, f"{gap.min():.4g} - {gap.max():.4g}"],
                       ["force per input torque on the straight part", "N/(N m)",
                        f"{fin.min():.4g} - {fin.max():.4g}" if fin.size else "-"]]
    else:
        notes.append("no thumb part found (name one: grasp thumb <part>): opening and force transmission not computed")
    if mob["dof_with_input"] > 0:
        lines.append(f"WARNING: with the input held the linkage has {mob['dof_with_input']} free motion(s) in the CAD "
                     "position (underactuated, a pin missing, or singular).")
    # figures
    folder = _root(ctx) / "latest"
    folder.mkdir(parents=True, exist_ok=True)
    imgs = []
    try:
        outl = M.outlines(mdl, mdl["size"])
        RP.fig_linkage(mdl, sol, res, outl, {k: v for k, v in paths.items() if k == key or k.startswith("pin")},
                       straight, key, folder / "linkage.png")
        RP.fig_linkage_curves(rep, folder / "linkage_curves.png", unit)
        RP.gif_linkage(mdl, sol, res, outl, paths, key, folder / "linkage.gif")
        imgs = ["linkage.png", "linkage_curves.png", "linkage.gif"]
    except Exception as exc:  # noqa: BLE001 - drawings must not hide the numbers
        notes.append(f"drawings failed: {exc}")
    RP.save_section(folder, "linkage", {
        "summary": " ".join(lines), "table": {"head": ["result", "unit", "value"], "rows": table_rows},
        "notes": notes, "assumptions": mdl["assumed"],
        "limitations": ["rigid links and pins without clearance; friction in the pins is neglected in the force "
                        "transmission", "planar: pins not parallel to the main axis are ignored",
                        "interference between parts is not checked"],
        "q": res["q"], "gap": gap, "force_per_torque": fpt, "key": key, "unit": unit, "straight": straight},
        imgs)
    page = RP.write_html(folder)
    text = "\n".join(lines)
    extra = [f"- {n}" for n in notes] + [f"- assumed: {a}" for a in mdl["assumed"]]
    if extra:
        text += "\n" + "\n".join(extra)
    return Reply(text, "warn" if mob["dof_with_input"] > 0 else "ok",
                 table=Table(["result", "unit", "value"], table_rows, "Finger mechanism"),
                 chips=["show grasp", "grasp object", "scoop analysis", "grasp check"],
                 data={"report": str(page)})


# ------------------------------------------------------------------------------------------------ object / scoop
@command("grasp object", ["grasp object [{name}]"], "Describe the object to grasp (mass and size)",
         ["grasp object book mass=0.15kg height=12mm length=120mm width=60mm", "grasp object preset=paper"], GROUP,
         options={"mass": "object mass", "height": "thickness h", "length": "length l (along the grasp)",
                  "width": "width across", "preset": "paper: the book of the paper's Section 4"},
         slots={"name": "object"})
def grasp_object(ctx, args, opts):
    cfg = _cfg(ctx)
    ob = dict(cfg.get("object", {}))
    if (opts.get("preset") or "").lower() == "paper":
        ob = {"name": "book (paper)", "mass": PAPER["mass"], "height": PAPER["height"] * 1e-3,
              "length": PAPER["length"] * 1e-3, "width": PAPER["width"] * 1e-3, "source": PAPER_SOURCE}
    if args.get("name"):
        ob["name"] = args["name"]
    if opts.get("mass"):
        ob["mass"] = ctx.quantity(opts["mass"], "mass", "kg")
    for k in ("height", "length", "width"):
        if opts.get(k):
            ob[k] = ctx.quantity(opts[k], "length", "mm") * 1e-3
    missing = [k for k in ("mass", "height", "length") if k not in ob]
    if missing:
        raise CommandError("The object needs " + ", ".join(missing) + " (e.g. grasp object book mass=0.15kg "
                           "height=12mm length=120mm), or preset=paper.", chips=["grasp object preset=paper"])
    cfg["object"] = ob
    _save_cfg(ctx, cfg, "grasp object")
    return Reply(f"Object {ob.get('name', '')}: {ob['mass']:g} kg, {ob['height'] * 1e3:g} x {ob['length'] * 1e3:g}"
                 + (f" x {ob['width'] * 1e3:g}" if ob.get("width") else "") + " mm.", "ok",
                 chips=["scoop analysis", "grasp check"])


def _scoop_case(ctx, opts, need_object=True):
    """ScoopCase from the options, the stored settings and labelled defaults."""
    from opencae.grasp.statics import ScoopCase
    cfg = _cfg(ctx)
    preset = (opts.get("preset") or cfg.get("scoop", {}).get("preset") or "").lower() == "paper"
    ob = cfg.get("object")
    if preset and (not ob or opts.get("preset")):
        ob = {"name": "book (paper)", "mass": PAPER["mass"], "height": PAPER["height"] * 1e-3,
              "length": PAPER["length"] * 1e-3, "width": PAPER["width"] * 1e-3}
    if not ob:
        ctx.require("object", "What is grasped? Give its mass and size: grasp object <name> mass=.. height=.. "
                    "length=.. (or scoop analysis preset=paper for the paper's book).",
                    ["grasp object preset=paper", "scoop analysis preset=paper"])
    sc = dict(cfg.get("scoop", {}))
    src = []

    def val(key, dim, unit, default, why):
        if opts.get(key) is not None:
            v = ctx.quantity(opts[key], dim, unit) if dim else float(opts[key])
            sc[key] = v
            return v
        if key in sc:
            return sc[key]
        if preset:
            src.append(f"{key} = {PAPER[key]:g} from the paper")
            return PAPER[key]
        return ctx.assume(f"scooping {key}", ob.get("name", "object"), default, unit or "", why)
    lc_default = round(ob["length"] * 1e3 * 2 / 3, 3)
    alpha = val("attack", "angle", "deg", 35.0, "the angle of attack is set by how the robot holds the gripper; "
                "35 deg is the paper's value")
    phi = val("tilt", "angle", "deg", 0.0, "phi = 0 (object flat) is the paper's most challenging case")
    lc = val("contact", "length", "mm", lc_default, "roller contact at 2/3 of the object length from the thumb end "
             "(the paper's 80 mm on 120 mm)")
    mu_t = val("mu_thumb", None, None, 0.4, "thumb-object static friction 0.4 (the paper's ABS on steel)")
    mu_f = val("mu_roller", None, None, 0.8, "roller-object static friction 0.8 (the paper's rubber on steel)")
    case = ScoopCase(ob["mass"], ob["height"], ob["length"], lc * 1e-3, math.radians(alpha), math.radians(phi),
                     mu_t, mu_f)
    return case, ob, sc, src, preset


def _fr_list(ctx, opts, default):
    t = opts.get("roller_force")
    if not t:
        return default
    vals = []
    for x in str(t).replace(";", ",").split(","):
        x = x.strip()
        if x:
            vals.append(ctx.quantity(x if any(c.isalpha() for c in x) else x + "N", "force", "n"))
    return vals


@command("scoop analysis", "scoop analysis",
         "Scooping statics (paper Eq. 1-2): smallest roller force for a successful scoop, with and without the "
         "active roller; friction-cone figure (paper Fig. 6) and sensitivity to the angle of attack and contact",
         ["scoop analysis preset=paper", "scoop analysis attack=30deg contact=70mm roller_force=0,-1,-2N"], GROUP,
         options={"preset": "paper: the book of the paper's Section 4 (reproduces Fig. 6)",
                  "attack": "angle of attack alpha", "tilt": "object tilt phi", "contact": "roller contact distance "
                  "l_c from the thumb end of the object", "mu_thumb": "thumb-object friction",
                  "mu_roller": "roller-object friction", "roller_force": "tangential roller forces to compare "
                  "(negative pulls in), e.g. 0,-0.5,-1N"})
def scoop_analysis(ctx, args, opts):
    from opencae.grasp import report as RP
    from opencae.grasp import statics as S
    case, ob, sc, src, preset = _scoop_case(ctx, opts)
    frs = _fr_list(ctx, opts, PAPER["roller_force"])
    try:
        res = S.scoop(case, frs)
    except ValueError as exc:
        raise CommandError(str(exc))
    cfg = _cfg(ctx)
    sc["preset"] = "paper" if preset else ""
    cfg["scoop"] = sc
    if "object" not in cfg:
        cfg["object"] = dict(ob)
    _save_cfg(ctx, cfg, "scoop analysis")
    rows = []
    for r in res["rows"]:
        rows.append([f"{r['fr_N']:g}", _f(r["fc_min_N"]), _f(r["fc_max_N"]) if r["fc_max_N"] is not None else "none",
                     f"{100 * r['reduction_vs_passive']:.0f} %" if r.get("reduction_vs_passive") is not None else "-",
                     _f(r.get("thumb_force_N")), _f(r.get("surface_reaction_N")),
                     "yes" if r.get("contacts_compressive", True) else "NO"])
    sweeps = [S.sweep(case, "alpha", np.linspace(10, 60, 51), frs),
              S.sweep(case, "lc", np.linspace(0.2, 0.95, 40) * case.l, frs)]
    folder = _root(ctx) / "latest"
    folder.mkdir(parents=True, exist_ok=True)
    imgs = []
    try:
        RP.fig_friction_cone(res, folder / "friction_cone.png")
        RP.fig_sensitivity(sweeps, folder / "scoop_sensitivity.png")
        imgs = ["friction_cone.png", "scoop_sensitivity.png"]
    except Exception as exc:  # noqa: BLE001
        src.append(f"figures failed: {exc}")
    base = res["rows"][0]
    lines = [f"Scooping {ob.get('name', 'the object')} ({case.m:g} kg, h {case.h * 1e3:g} mm, l {case.l * 1e3:g} mm) "
             f"at alpha {math.degrees(case.alpha):g} deg, phi {math.degrees(case.phi):g} deg, l_c "
             f"{case.lc * 1e3:g} mm, mu_t {case.mu_t:g}, mu_f {case.mu_f:g}: a_s = {res['a_s']:.4f}, b_s = "
             f"{res['b_s']:.4f} N (Eq. 1)."]
    for r in res["rows"]:
        if r["fc_min_N"] is None:
            lines.append(f"f_r = {r['fr_N']:g} N: no roller force gives a successful scoop (mu_f <= a_s and the "
                         "roller does not pull enough).")
        else:
            lines.append(f"f_r = {r['fr_N']:g} N: f_c,min = {r['fc_min_N']:.3f} N (Eq. 2)"
                         + (f", {100 * r['reduction_vs_passive']:.0f} % below the passive roller"
                            if r.get("reduction_vs_passive") else "") + ".")
    lines.append(f"Free-body check: the numerical equilibrium gives the same a_s to {res['fbd_check']:.1e}.")
    if preset:
        lines.append("Paper Fig. 6 reads about 6.7, 4.2 and 1.6 N for f_r = 0, -0.5, -1 N.")
    limitations = [res["model"],
                   "in Eq. 1 the roller force f_r is applied in addition to the friction f_f that must stay in the "
                   "cone |f_f| <= mu_f f_c (the paper's model)",
                   "rigid object and contacts; thin flexible objects (paper, bags) are outside this model"]
    RP.save_section(folder, "scoop", {"summary": " ".join(lines), "table": {
        "head": ["f_r (N)", "f_c,min (N)", "f_c,max (N)", "vs passive", "thumb force f_t (N)",
                 "surface reaction r_y (N)", "contacts pressed"], "rows": rows},
        "notes": src, "assumptions": [f"{a.topic}: {a.value} {a.unit} - {a.reason}" for a in ctx.made],
        "limitations": limitations, "result": res, "sweeps": sweeps}, imgs)
    page = RP.write_html(folder)
    return Reply("\n".join(lines), "ok",
                 table=Table(["f_r (N)", "f_c,min (N)", "f_c,max (N)", "vs passive",
                                                  "f_t (N)", "r_y (N)", "pressed"], rows, "Scooping statics"),
                 chips=["show grasp", "grasp check", "simulate scoop"], data={"result": res, "report": str(page)})


# ------------------------------------------------------------------------------------------------ drives
def _drive(kind: str):
    def fn(ctx, args, opts):
        from opencae.grasp import drive as D
        cfg = _cfg(ctx)
        d = dict(cfg.get(kind, {}))
        try:
            if opts.get("torque"):
                d["motor_torque"] = D.parse_torque(opts["torque"])
            if opts.get("ratio"):
                D.parse_stages(opts["ratio"], opts.get("eff"))
                d["ratio"], d["eff"] = opts["ratio"], opts.get("eff")
            if opts.get("lead"):
                d["lead_deg"] = ctx.quantity(opts["lead"], "angle", "deg")
            if opts.get("worm_mu"):
                d["worm_mu"] = float(opts["worm_mu"])
            if kind == "finger_drive" and opts.get("spring"):
                d["spring"] = D.parse_stiffness(opts["spring"])
            if kind == "roller_drive" and opts.get("radius"):
                d["radius"] = ctx.quantity(opts["radius"], "length", "mm") * 1e-3
        except ValueError as exc:
            raise CommandError(str(exc))
        if "motor_torque" not in d:
            raise CommandError("Give the motor torque at the motor shaft (datasheet continuous or stall torque), "
                               "e.g. torque=4.4mNm", chips=[f"{kind.replace('_', ' ')} torque=4.4mNm ratio=24,20w"])
        cfg[kind] = d
        _save_cfg(ctx, cfg, kind.replace("_", " "))
        ch = D.parse_stages(d.get("ratio") or "1", d.get("eff"))
        ch.worm_lead_deg = d.get("lead_deg", D.DEFAULT_WORM_LEAD_DEG)
        ch.worm_mu = d.get("worm_mu", D.DEFAULT_WORM_MU)
        text = (f"{kind.replace('_', ' ').capitalize()}: motor {d['motor_torque'] * 1e3:g} mN m through "
                f"{ch.describe()} -> {ch.output_torque(d['motor_torque']):.4g} N m at the output.")
        w = ch.worm()
        if w:
            text += (f" Worm (lead {w['lead_deg']:g} deg, mu {w['mu']:g}"
                     + ("" if "lead_deg" in d else ", lead angle ASSUMED: give lead=") + "): "
                     + ("self-locking, the load cannot turn it back." if w["self_locking"]
                        else f"NOT self-locking (back-drive efficiency {w['backward']:.2f})."))
        if any(s.eff is None and s.kind != "worm" for s in ch.stages):
            text += " Stage efficiencies not given are the defaults (gearhead 0.80, spur 0.95, belt 0.95)."
        return Reply(text, "ok", chips=["grasp check"])
    return fn


_DOPTS = {"torque": "motor torque at its shaft (continuous or stall, from the datasheet), e.g. 4.4mNm",
          "ratio": "gear stages, e.g. 24,7:5b,20w (b belt, w worm)", "eff": "efficiency per stage, e.g. 0.8,0.95,0.4",
          "lead": "worm lead angle (default 4 deg, assumed)", "worm_mu": "worm friction (default 0.1)"}
command("finger drive", "finger drive", "Motor and gears that close the finger (torque at the input pin)",
        ["finger drive torque=4.4mNm ratio=24,7:5b,20w spring=0.5Nm/rad"], GROUP,
        options=dict(_DOPTS, spring="series-elastic spring stiffness at the input, e.g. 0.5Nm/rad"))(
    _drive("finger_drive"))
command("roller drive", "roller drive", "Motor and gears that turn the roller (tangential force at its surface)",
        ["roller drive torque=4.4mNm ratio=5.4,3:2,40w radius=9mm"], GROUP,
        options=dict(_DOPTS, radius="roller radius (default: from the CAD)"))(_drive("roller_drive"))


def _chain(d):
    from opencae.grasp import drive as D
    ch = D.parse_stages(d.get("ratio") or "1", d.get("eff"))
    ch.worm_lead_deg = d.get("lead_deg", D.DEFAULT_WORM_LEAD_DEG)
    ch.worm_mu = d.get("worm_mu", D.DEFAULT_WORM_MU)
    return ch


def _linkage_rep(ctx):
    import json
    rep = getattr(ctx.engine, "last_grasp_linkage", None)
    if rep is not None:
        return rep
    p = _root(ctx) / "latest" / "linkage.json"
    if p.exists():
        d = json.loads(p.read_text())
        return {"q": np.array(d["q"]), "gap": None if d["gap"] is None else np.array(d["gap"], float),
                "force_per_torque": None if d["force_per_torque"] is None else
                np.array([np.inf if v is None else v for v in d["force_per_torque"]], float),
                "key": d["key"], "unit": d["unit"], "straight": d["straight"]}
    return None


def _roller_radius(ctx):
    cfg = _cfg(ctx)
    r = cfg.get("roller_drive", {}).get("radius")
    if r:
        return r, "given"
    try:
        mdl = _build(ctx)
        sp = mdl["spinners"]
        if sp and sp[0]["radius"]:
            return sp[0]["radius"] * _len_m(ctx), f"from the CAD ({sp[0]['name']})"
    except CommandError:
        pass
    return None, ""


# ------------------------------------------------------------------------------------------------ check
@command("grasp check", "grasp check",
         "Do the drives deliver what the grasp needs? Finger force at the object's thickness (from the linkage and "
         "the finger drive) against the scooping requirement, roller pulling force, pull-in window, pinch-lift "
         "and worm self-locking", ["grasp check", "grasp check safety=2 accel=2m/s2"], GROUP,
         options={"safety": "safety factor on the pinch-lift requirement (default 2, assumed)",
                  "accel": "lift acceleration (default 0)"})
def grasp_check(ctx, args, opts):
    from opencae.grasp import report as RP
    from opencae.grasp import statics as S
    case, ob, sc, src, preset = _scoop_case(ctx, opts)
    cfg = _cfg(ctx)
    rows, lines, warn = [], [], False
    rep = _linkage_rep(ctx)
    fdrive, rdrive = cfg.get("finger_drive"), cfg.get("roller_drive")
    fc_avail = None
    if fdrive and rep is not None and rep.get("gap") is not None and rep.get("force_per_torque") is not None:
        ch = _chain(fdrive)
        tau = ch.output_torque(fdrive["motor_torque"])
        gap, fpt = np.asarray(rep["gap"]), np.asarray(rep["force_per_torque"], float)
        s0, s1 = rep["straight"]["straight_from"], rep["straight"]["straight_to"]
        h_unit = case.h / _len_m(ctx)
        seg = np.arange(s0, s1 + 1)
        i = int(seg[np.argmin(np.abs(gap[seg] - h_unit))]) if len(seg) else int(np.argmin(np.abs(gap - h_unit)))
        fc_avail = tau * fpt[i]
        lines.append(f"Finger: {tau:.4g} N m at the input ({ch.describe()}); at an opening of {gap[i]:.3g} "
                     f"{rep['unit']} (object thickness {h_unit:.3g}) that is {fc_avail:.4g} N at the roller.")
        if abs(gap[i] - h_unit) > 0.2 * h_unit + 1:
            lines.append(f"The finger's straight stroke does not reach an opening of {h_unit:.3g} {rep['unit']}; "
                         f"the nearest is {gap[i]:.3g}.")
        if fdrive.get("spring"):
            dfl = math.degrees(tau / fdrive["spring"])
            lines.append(f"Series-elastic spring: {dfl:.3g} deg of wind-up holds that torque.")
        w = ch.worm()
        if w:
            rows.append(["finger worm self-locking (holds force with the motor off)", "-",
                         "yes" if w["self_locking"] else "no", "-", "ok" if w["self_locking"] else "CHECK"])
    else:
        missing = [m for m, ok in (("finger drive (finger drive torque=.. ratio=..)", fdrive),
                                   ("linkage result with a thumb (run linkage)",
                                    rep is not None and rep.get("gap") is not None)) if not ok]
        lines.append("Finger force not computed: missing " + " and ".join(missing) + ".")
    r_m, r_src = _roller_radius(ctx)
    fr_avail = None
    if rdrive and r_m:
        rch = _chain(rdrive)
        fr_avail = rch.output_torque(rdrive["motor_torque"]) / r_m
        lines.append(f"Roller: {rch.output_torque(rdrive['motor_torque']):.4g} N m on a radius of {r_m * 1e3:.3g} mm "
                     f"({r_src}) gives up to {fr_avail:.4g} N of tangential force.")
        w = rch.worm()
        if w:
            rows.append(["roller worm self-locking (roller stays locked when not driven)", "-",
                         "yes" if w["self_locking"] else "no", "-", "ok" if w["self_locking"] else "CHECK"])
    elif rdrive:
        lines.append("Roller radius unknown: give roller drive radius=..mm.")
    res = S.scoop(case, [0.0])
    p0 = res["rows"][0]
    if p0["fc_min_N"] is None:
        rows.append(["scoop with the roller locked: f_c,min (Eq. 2)", "N", "impossible", _f(fc_avail), "FAIL"])
        warn = True
    else:
        ok = fc_avail is not None and fc_avail >= p0["fc_min_N"]
        rows.append(["scoop with the roller locked: f_c,min (Eq. 2)", "N", _f(p0["fc_min_N"]), _f(fc_avail),
                     ("ok" if ok else "FAIL") if fc_avail is not None else "-"])
        warn |= fc_avail is not None and not ok
    if fr_avail:
        win = S.pull_window(case, fr_avail)
        inside = fc_avail is not None and win["possible"] and win["fc_low_N"] <= fc_avail <= win["fc_high_N"]
        rows.append(["pull-in with the roller driven at a speed: finger-force window (our estimate)", "N",
                     f"{win['fc_low_N']:.3g} - {win['fc_high_N']:.3g}" if win["possible"] else "none",
                     _f(fc_avail), ("ok" if inside else "OUTSIDE") if fc_avail is not None else "-"])
        warn |= fc_avail is not None and not inside
    sf = float(opts.get("safety") or ctx.assume("pinch-lift safety factor", ob.get("name", "object"), 2.0, "",
                                                "a factor of 2 on the friction grip covers friction scatter"))
    acc = 0.0
    if opts.get("accel"):
        try:
            acc = float(str(opts["accel"]).lower().replace("m/s2", "").replace("m/s^2", "").strip())
        except ValueError:
            raise CommandError("accel=2m/s2 (lift acceleration in m/s2)")
    need = sf * case.m * (9.81 + acc) / (case.mu_t + case.mu_f)
    ok = fc_avail is not None and fc_avail >= need
    rows.append([f"pinch-lift (thumb mu {case.mu_t:g} + roller mu {case.mu_f:g}, safety {sf:g})", "N", _f(need),
                 _f(fc_avail), ("ok" if ok else "FAIL") if fc_avail is not None else "-"])
    warn |= fc_avail is not None and not ok
    head = ["requirement", "unit", "needed", "available", "verdict"]
    folder = _root(ctx) / "latest"
    lim = ["quasi-static; rigid links; drive efficiencies as listed (defaults where not given)",
           "the finger force is taken at the opening equal to the object's thickness on the straight stroke",
           "the pull-in window is our extension: with the roller driven at a speed its drive force and friction act "
           "through the same contact; it is not in the paper",
           "a pass plans a test with the real gripper; it does not prove the grasp"]
    RP.save_section(folder, "check", {"summary": " ".join(lines), "table": {"head": head, "rows": rows},
                                      "notes": src, "assumptions": [f"{a.topic}: {a.value} {a.unit} - {a.reason}"
                                                                    for a in ctx.made], "limitations": lim}, [])
    page = RP.write_html(folder)
    return Reply("\n".join(lines), "warn" if warn else "ok", table=Table(head, rows, "Grasp check"),
                 chips=["show grasp", "simulate scoop", "scoop analysis"], data={"report": str(page)})


# ------------------------------------------------------------------------------------------------ simulation
@command("simulate scoop", "simulate scoop",
         "Contact simulation of the scoop: the smallest roller force that holds the object while the thumb slides "
         "under it (checked against Eq. 2), and a run of the roller pulling the object in (also from a pile)",
         ["simulate scoop", "simulate scoop fc=6N speed=20mm/s", "simulate scoop pile=2 mu_between=0.3"], GROUP,
         heavy=True,
         options={"fc": "finger (roller) force for the pull-in run (default: from grasp check, else 1.5 x f_c,min)",
                  "speed": "roller surface speed for the pull-in run (default 20 mm/s)",
                  "torque": "roller torque limit at the roller (default: from the roller drive)",
                  "pile": "objects stacked (the top one is grasped), default 1",
                  "mu_between": "object-object friction in a pile (default 0.3, assumed)",
                  "tilt": "object tilt for the simulation (default: max(phi, 3 deg); the far corner must rest on "
                          "the surface and the near one on the thumb)"})
def simulate_scoop(ctx, args, opts):
    from opencae.grasp import report as RP
    from opencae.grasp import scoopsim as SIM
    from opencae.grasp import statics as S
    case, ob, sc, src, preset = _scoop_case(ctx, opts)
    cfg = _cfg(ctx)
    phi_sim = math.radians(ctx.quantity(opts["tilt"], "angle", "deg")) if opts.get("tilt") else max(case.phi,
                                                                                                       math.radians(3))
    notes = list(src)
    if phi_sim != case.phi:
        notes.append(f"simulated at phi = {math.degrees(phi_sim):g} deg (the statics value is recomputed for it): "
                     "the object must rest on its far corner and on the thumb")
    case_s = S.ScoopCase(case.m, case.h, case.l, case.lc, case.alpha, phi_sim, case.mu_t, case.mu_f)
    eq = S.scoop(case_s, [0.0])["rows"][0]
    r_m, r_src = _roller_radius(ctx)
    if not r_m:
        r_m = ctx.assume("roller radius", "roller", 9.0, "mm", "no roller found in the CAD and none given") * 1e-3
    width = ob.get("width") or ctx.assume("object width", ob.get("name", "object"), 60.0, "mm",
                                           "not given (the planar result does not depend on it)") * 1e-3
    pile = int(opts.get("pile", 1))
    mu_oo = float(opts["mu_between"]) if opts.get("mu_between") else (
        ctx.assume("object-object friction", ob.get("name", "object"), 0.3, "",
                   "typical for paper or plastic covers on each other") if pile > 1 else 0.3)
    rd = cfg.get("roller_drive")
    if opts.get("torque"):
        from opencae.grasp.drive import parse_torque
        t_lim = parse_torque(opts["torque"])
    elif rd:
        t_lim = _chain(rd).output_torque(rd["motor_torque"])
    else:
        t_lim = ctx.assume("roller torque limit", "roller", 0.05, "N m", "no roller drive given")
    speed = ctx.quantity(opts.get("speed", "20mm/s"), "velocity", "mm/s") * 1e-3
    fc_run = ctx.quantity(opts["fc"], "force", "n") if opts.get("fc") else None
    sim = SIM.SimCase(case.m, case.h, case.l, width, case.lc, case.alpha, phi_sim, case.mu_t, case.mu_f, 0.0,
                      r_m, pile, mu_oo)
    hi = max(4 * (eq["fc_min_N"] or 5.0), 5.0)

    def work(job):
        t0 = time.time()
        job.say("passive scoop: smallest roller force (bisection)")
        thr = SIM.threshold(SIM.SimCase(**{**sim.__dict__, "pile": 1}), "insert", hi=hi)
        fc = fc_run if fc_run is not None else 1.5 * (eq["fc_min_N"] or thr.get("fc", 5.0))
        job.say(f"pull-in run at {fc:.3g} N")
        run = SIM.simulate(sim, fc, "speed", speed=speed, torque_limit=t_lim, frames=60)
        run["label"] = f"roller driven, f_c {fc:.3g} N" + (f", pile of {pile}" if pile > 1 else "")
        lock = SIM.simulate(SIM.SimCase(**{**sim.__dict__, "pile": 1}), max(fc, 1e-3), "insert")
        lock["label"] = f"roller locked, thumb sliding in, f_c {fc:.3g} N"
        return {"thr": thr, "run": run, "lock": lock, "fc": fc, "time": time.time() - t0}

    def finish(job):
        r = job.result
        thr, run, fc = r["thr"], r["run"], r["fc"]
        lines = []
        table = []
        if thr.get("found"):
            d = 100 * (thr["fc"] / eq["fc_min_N"] - 1) if eq["fc_min_N"] else float("nan")
            lines.append(f"Passive scoop (roller locked, thumb sliding in): the simulation holds the object from "
                         f"f_c = {thr['fc']:.3g} N; Eq. 2 gives {eq['fc_min_N']:.3g} N at phi "
                         f"{math.degrees(phi_sim):g} deg ({d:+.0f} %).")
            table.append(["smallest f_c, roller locked", "N", _f(thr["fc"]), _f(eq["fc_min_N"])])
        else:
            lines.append(f"Passive scoop: {thr['note']}.")
        if run.get("ok"):
            travel = run.get("roller_travel") or speed * 0.55
            pulled = run["moved_in"]
            slip = float(np.mean(run["slip"][-10:])) if run["slip"] else 0.0
            okp = pulled > 0.5 * travel
            lines.append(f"Roller driven at {speed * 1e3:g} mm/s (torque limit {t_lim:.3g} N m) with f_c = {fc:.3g} N: "
                         f"{pulled * 1e3:.3g} mm of the object passed under the roller in 0.6 s (roller surface "
                         f"{travel * 1e3:.3g} mm) - " + ("pulled in." if okp else "NOT pulled in (the roller slips or "
                                                          "stalls)."))
            if okp and pulled > 1.2 * travel:
                lines.append("The object went further than the roller surface: once lifted onto the thumb it slid in "
                             "faster than the roller turned. The quasi-static model does not predict this, so take "
                             "the distance as qualitative; the pulled-in / not pulled-in outcome is the result.")
            if pile > 1:
                lines.append(f"Object below moved {max(run['pile_moved']) * 1e3:.3g} mm.")
            table.append(["pull-in run: object moved in", "mm", _f(pulled * 1e3), "-"])
            table.append(["pull-in run: roller slip at the end", "mm/s", _f(slip * 1e3), "-"])
        else:
            lines.append(f"Pull-in run failed: {run.get('error')}.")
        folder = _root(ctx) / "latest"
        imgs = []
        try:
            RP.fig_sim([r["lock"], run], folder / "scoop_sim.png")
            RP.gif_sim(sim, run, folder / "scoop_sim.gif")
            imgs = ["scoop_sim.png", "scoop_sim.gif"]
        except Exception as exc:  # noqa: BLE001
            notes.append(f"figures failed: {exc}")
        lim = ["rigid bodies with soft contacts (MuJoCo, elliptic friction cones); creep below 0.5 mm counts as held",
               "the pull-in run is a single run: near the edge of the force window its outcome varied between runs "
               "in our checks (stick-slip), so it demonstrates the behaviour and is not a threshold",
               "the object-surface contact is frictionless for a single object (the statics model's worst case)",
               "thin flexible objects are outside this model"]
        RP.save_section(folder, "sim", {"summary": " ".join(lines), "table": {
            "head": ["result", "unit", "simulation", "statics (Eq. 2)"], "rows": table}, "notes": notes,
            "assumptions": [f"{a.topic}: {a.value} {a.unit} - {a.reason}" for a in ctx.made], "limitations": lim},
            imgs)
        page = RP.write_html(folder)
        return Reply("\n".join(lines), "ok", table=Table(["result", "unit", "simulation", "statics"], table, "Scooping simulation"),
                     chips=["show grasp"], data={"report": str(page)})

    return ctx.run("Scooping simulation", work, finish, kind="grasp", study="grasp")


@command("show grasp", "show grasp", "Open the grasp report (linkage, statics, check, simulation)", ["show grasp"],
         GROUP)
def show_grasp(ctx, args, opts):
    page = _root(ctx) / "latest" / "report.html"
    if not page.is_file():
        raise CommandError("There is no grasp result yet: run linkage, scoop analysis or grasp check first.",
                           chips=["run linkage", "scoop analysis preset=paper"])
    ctx.engine.emit("open_file", str(page))
    return Reply(f"Grasp report: {page}", "ok", data={"report": str(page)})


@command("example roller gripper", "example roller gripper",
         "Write a STEP file of a roller gripper with the paper's architecture (Hoekens finger, parallelogram, "
         "roller, fixed thumb) and import it", ["example roller gripper"], GROUP)
def example_roller_gripper(ctx, args, opts):
    import opencae
    from opencae.examples.roller_gripper import build
    path = opencae.home() / "examples" / "roller_gripper.step"
    path.parent.mkdir(parents=True, exist_ok=True)
    build(path)
    r = ctx.engine.execute(f'import "{path}"')
    return Reply(f"Example gripper written to {path} and imported.\n{r.text}", r.kind,
                 chips=["find pins", "run linkage", "scoop analysis preset=paper"])
