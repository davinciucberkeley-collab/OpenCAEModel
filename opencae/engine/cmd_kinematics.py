"""Kinematics commands: how the mechanism moves and why it works.

    run kinematics [on <study>]           analyse the motion result (runs the motion study first when it has no result)
    explain motion [of <study>]           the explanation in plain words, every number computed
    path of <point|body>                  the path of a tracked point (length, radius, speed, a few positions)
    track point <name> on <body> at x,y,z follow one more point of a body (reference-configuration coordinates)
    distance between <point> and <point>  distance over time between two tracked points
    plot <channel>                        gap, distance, speed, acceleration, advantage (data + sparkline; save=file.png)

The analysis itself is ``opencae.mbd.kinematics``; these commands only find the study, call it and phrase the reply.
"""
from __future__ import annotations

import difflib
import math
import re
from pathlib import Path
from typing import Optional

import numpy as np

from opencae.engine.core import CommandError, NeedInput, Reply, Table, command

GROUP = "Motion"
SPARK = "▁▂▃▄▅▆▇█"


# ------------------------------------------------------------------------------------------------ helpers
def _mbd_studies(ctx) -> list:
    return [s for s in ctx.project.studies if getattr(s, "mbd", None)]


def _result_dir(ctx, study) -> Path:
    return ctx.session.data_dir / "results" / study.id


def _has_result(ctx, study) -> bool:
    d = _result_dir(ctx, study)
    return (d / "mbd.json").exists() and (d / "mbd.npz").exists()


def _study(ctx, text: Optional[str] = None, opts: Optional[dict] = None):
    """The motion study named by ``text`` (or ``study=``), else the active one, else the newest result, else the first."""
    studies = _mbd_studies(ctx)
    if not studies:
        raise CommandError("This project has no motion study. Add joints and a driver first (see `joints` and "
                           "`drive`), then run `run motion on assembly`.", chips=["joints", "help motion"])
    q = (text or (opts or {}).get("study") or "").strip().strip("\"'").lower()
    if q:
        tiers = ([s for s in studies if s.name.lower() == q or s.id == q],
                 [s for s in studies if s.name.lower().startswith(q)],
                 [s for s in studies if q in s.name.lower()])
        part = next((t for t in tiers if t), [])
        if len(part) == 1:
            return part[0]
        if not part:
            near = difflib.get_close_matches(q, [s.name.lower() for s in studies], n=3, cutoff=0.4)
            raise CommandError(f"No motion study is called '{text}'.",
                               chips=[f"run kinematics on {s.name}" for s in studies
                                      if s.name.lower() in near or not near][:4])
        raise NeedInput(f"'{text}' fits {len(part)} motion studies. Which one?",
                        [f"run kinematics on {s.name}" for s in part[:4]])
    cur = next((s for s in studies if s.id == ctx.project.active_study), None)
    if cur is not None:
        return cur
    done = [(s, (_result_dir(ctx, s) / "mbd.json").stat().st_mtime) for s in studies if _has_result(ctx, s)]
    return max(done, key=lambda x: x[1])[0] if done else studies[0]


def _result(ctx, study, run_if_missing: bool = False, say=None):
    """(MBDResult, ran: bool). Without a stored result the motion study is run when ``run_if_missing`` (a fast
    MuJoCo run), else the command stops and says what to do."""
    from opencae.mbd import MBDResult
    if _has_result(ctx, study):
        return MBDResult.load(_result_dir(ctx, study)), False
    if not run_if_missing:
        raise CommandError(f"The motion study '{study.name}' has no result yet. Run it first.",
                           chips=[f"run kinematics on {study.name}", "run motion on assembly"])
    from opencae.mbd import MBDModelError, run_study
    if say:
        say(f"Running the motion study '{study.name}' first.")
    try:
        return run_study(ctx.project, study, data_dir=ctx.session.data_dir), True
    except MBDModelError as exc:
        raise CommandError(f"The motion study '{study.name}' could not run: {exc}") from exc


def _report(ctx, study, run_if_missing: bool = False, fresh: bool = False, say=None):
    """(report, MBDResult, ran). ``fresh``: always analyse again (after the points changed)."""
    from opencae.mbd import kinematics as K
    res, ran = _result(ctx, study, run_if_missing, say)
    rep = None
    if not fresh and not ran and res.path is not None and K.is_fresh(Path(res.path)):
        rep = K.load(Path(res.path))
    if rep is None:
        rep = K.analyse(ctx.project, study, res, session=ctx.session, save=True)
    return rep, res, ran


def _points_table(rep: dict) -> Table:
    rows = []
    for p in rep["points"]:
        if not p.get("show", True):
            continue
        pid = p["id"]
        r = rep["radius_of_curvature"].get(pid)
        rows.append([p["name"], rep["shape"].get(pid, ""), round(rep["path_length_mm"][pid], 3),
                     round(rep["net_displacement_mm"][pid], 3), round(rep["peak_speed"][pid]["value"], 3),
                     "-" if r is None else round(r, 3)])
    return Table(["point", "path", "length mm", "net mm", "peak speed mm/s", "radius mm"], rows,
                 "Tracked points")


def _summary(rep: dict) -> dict:
    """Machine-readable summary (no arrays)."""
    return {"study": rep["study"], "study_id": rep["study_id"], "duration_s": rep["duration_s"],
            "points": [{"id": p["id"], "name": p["name"], "kind": p["kind"], "body": p["body_name"],
                        "path_length_mm": rep["path_length_mm"][p["id"]],
                        "net_displacement_mm": rep["net_displacement_mm"][p["id"]],
                        "radius_of_curvature_mm": rep["radius_of_curvature"][p["id"]],
                        "shape": rep["shape"][p["id"]], "peak_speed_mm_s": rep["peak_speed"][p["id"]]["value"],
                        "t_peak_speed_s": rep["peak_speed"][p["id"]]["t"]} for p in rep["points"]],
            "joint_ranges": rep["joint_ranges"], "transmission": rep["transmission"],
            "mechanical_advantage": [{k: v for k, v in m.items() if k != "N_per_Nm"}
                                     for m in rep["mechanical_advantage"]],
            "distances": [{k: v for k, v in d.items() if k != "d"} for d in rep["distances"]],
            "events": rep["events"], "workspace": rep["workspace"], "explanation": rep["explanation"]}


def _chips(rep: dict) -> list:
    chips = ["explain motion"]
    tips = [p for p in rep["points"] if p["kind"] == "tip"]
    if tips:
        chips.append(f"path of {tips[0]['name']}")
    if rep["distances"]:
        chips.append("plot gap")
    if tips:
        chips.append("plot speed")
    return chips


def _point(rep: dict, text: str) -> dict:
    from opencae.mbd.kinematics import find_point
    hits = [p for p in find_point(rep, text) if p.get("show", True) or text.lower() == p["name"].lower()]
    if not hits:
        names = [p["name"] for p in rep["points"] if p.get("show", True)]
        raise CommandError(f"No tracked point or body is called '{text}'.",
                           chips=[f"path of {n}" for n in names[:5]] + ["track point <name> on <body> at x,y,z"])
    if len(hits) > 1 and not any(h["name"].lower() == text.strip().lower() for h in hits):
        # a body name gives its tip first (the one people mean); a short name that fits several points asks
        if hits[0]["kind"] == "tip" and all(h["body"] == hits[0]["body"] for h in hits):
            return hits[0]
        raise NeedInput(f"'{text}' fits {len(hits)} points. Which one?", [f"path of {h['name']}" for h in hits[:5]])
    return hits[0]


def _spark(values) -> str:
    v = np.asarray([x for x in values if x is not None and math.isfinite(x)], float)
    if not v.size:
        return ""
    k = max(1, int(math.ceil(len(v) / 48)))
    v = v[::k]
    lo, hi = v.min(), v.max()
    if hi - lo < 1e-12 * max(abs(hi), 1.0):
        return SPARK[3] * len(v)
    return "".join(SPARK[min(7, int((x - lo) / (hi - lo) * 8))] for x in v)


# ------------------------------------------------------------------------------------------------ commands
# The matcher prefers the pattern with more literal words and E1's generic ``run {analysis} [on ..] [with motion loads]
# [at ..]`` has six, so this one carries optional filler words ("for the motion results") to reach seven and win.
@command("run kinematics", "run kinematics [on {study}] [for the motion results]",
         "Analyse how the mechanism moves: paths, speeds, arcs, joint ranges, transmission, mechanical advantage, "
         "gaps, and an explanation in plain words (runs the motion study first if it has no result)",
         ["run kinematics", "run kinematics on A - prescribed closing"], GROUP, heavy=True,
         options={"study": "motion study name (default: the active one)"}, slots={"study": "study"})
def run_kinematics(ctx, args, opts):
    study = _study(ctx, args.get("study"), opts)

    def work(job):
        rep, res, ran = _report(ctx, study, run_if_missing=True, fresh=True, say=job.say)
        return {"rep": rep, "ran": ran}

    def finish(job):
        if job.status != "done":
            return Reply(f"The kinematic analysis of '{study.name}' did not finish: "
                         f"{job.error or job.status}.", "err")
        rep, ran = job.result["rep"], job.result["ran"]
        n = sum(1 for p in rep["points"] if p.get("show", True))
        head = (f"Kinematics of '{study.name}': {n} tracked point{'s' if n != 1 else ''}"
                + (" (the motion study was run first)" if ran else "") + ". How it moves and why:")
        text = head + "\n" + "\n".join("- " + s for s in rep["explanation"])
        data = _summary(rep)
        data["files"] = ["kinematics.json", "kinematics.npz"]
        return Reply(text, "ok", table=_points_table(rep), chips=_chips(rep), data=data)

    return ctx.run(f"Kinematics of {study.name}", work, finish, kind="kinematics", study=study.name)


@command("explain motion", "explain motion [of {study}]",
         "Explain in plain words how the mechanism moves and why, from the computed kinematics",
         ["explain motion"], GROUP, options={"study": "motion study name"}, slots={"study": "study"})
def explain_motion(ctx, args, opts):
    study = _study(ctx, args.get("study"), opts)
    rep, _, _ = _report(ctx, study)
    if not rep["explanation"]:
        return Reply("Nothing moves in this study, so there is nothing to explain.", "info")
    text = f"How '{study.name}' moves:\n" + "\n".join("- " + s for s in rep["explanation"])
    return Reply(text, "ok", chips=_chips(rep)[1:], data={"explanation": rep["explanation"],
                                                         "numbers": rep["explanation_numbers"],
                                                         "study": study.name})


@command("path of", "path of {point}",
         "The path of a tracked point or of a body's tip: length, shape, radius, speed and a few positions",
         ["path of left finger tip", "path of Left finger"], GROUP, options={"study": "motion study name"})
def path_of(ctx, args, opts):
    study = _study(ctx, None, opts)
    rep, _, _ = _report(ctx, study)
    p = _point(rep, args["point"])
    pid = p["id"]
    t, X, sp = rep["t"], rep["paths"][pid], rep["speed"][pid]
    idx = np.unique(np.round(np.linspace(0, len(t) - 1, min(11, len(t)))).astype(int))
    tab = Table(["t s", "x mm", "y mm", "z mm", "speed mm/s"],
                [[round(float(t[i]), 4), round(float(X[i, 0]), 3), round(float(X[i, 1]), 3), round(float(X[i, 2]), 3),
                  round(float(sp[i]), 3)] for i in idx], f"Path of {p['name']}")
    shape = rep["shape"][pid]
    r = rep["radius_of_curvature"][pid]
    bits = [f"{p['name']} ({p['why']}): {rep['path_length_mm'][pid]:.4g} mm long, net displacement "
            f"{rep['net_displacement_mm'][pid]:.4g} mm, {'a straight line' if shape == 'line' else 'an arc' if shape == 'arc' else 'a curve' if shape == 'curve' else 'not moving'}"]
    if r is not None:
        a = rep["arc"].get(pid) or {}
        bits.append(f"radius {r:.4g} mm" + (f" about the {a['about']}" if a.get("about") else ""))
    bits.append(f"peak speed {rep['peak_speed'][pid]['value']:.4g} mm/s at t = {rep['peak_speed'][pid]['t']:.3g} s")
    if rep["aliased"][pid]:
        bits.append("the stored samples are too far apart in angle to follow it, so the positions below are only "
                    "sample values")
    return Reply("; ".join(bits) + ".", "ok", table=tab, chips=[f"plot speed", "explain motion"],
                 data={"point": p, "t": t.tolist(), "path_mm": X.tolist(), "speed_mm_s": sp.tolist(),
                       "path_length_mm": rep["path_length_mm"][pid], "radius_mm": r, "shape": shape})


_NUM = re.compile(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?")


def _coords(text: str) -> list:
    vals = [float(x) for x in _NUM.findall(text.replace("−", "-"))]
    if len(vals) != 3:
        raise CommandError(f"A point needs three coordinates x, y, z (got '{text}'). Example: at -30,45,0 "
                           "(project units, reference configuration).")
    return vals


@command("track point", "track point {name} on {body} at {coords}",
         "Follow one more point of a part: its path, speed and distances appear in the kinematics",
         ["track point mark on left finger at -30,45,0"], GROUP,
         options={"study": "motion study name"}, slots={"body": "component"})
def track_point(ctx, args, opts):
    from opencae.mbd import kinematics as K
    study = _study(ctx, None, opts)
    name = args["name"].strip().strip("\"'")
    if not name:
        raise CommandError("Give the point a name, e.g. track point mark on left finger at -30,45,0.")
    ref = _coords(args["coords"])
    target = ctx.one(args["body"], kinds=("component",))
    asm = ctx.project.assembly
    comp = next((c for c in asm.components if c.body_id == target.id or c.id == target.id), None)
    rb = asm.body_of_component(comp.id) if comp else asm.body(target.id)
    if rb is None:
        raise CommandError(f"'{target.name}' is not part of a rigid body of the assembly, so it has no motion to "
                           "follow.")
    if rb.grounded:
        raise CommandError(f"'{target.name}' is on the grounded body: it does not move.")
    unit = ctx.session.units.length
    K.add_user_point(ctx.session.data_dir, study.id, name, rb.id, ref, unit)
    text = (f"Tracking point '{name}' on {rb.name} at ({ref[0]:g}, {ref[1]:g}, {ref[2]:g}) {unit} "
            "(reference configuration: all joints at zero).")
    chips = [f"distance between {name} and <point>"]
    data = {"point": name, "body": rb.name, "ref": ref, "unit": unit, "study": study.name}
    if _has_result(ctx, study):
        rep, _, _ = _report(ctx, study, fresh=True)
        p = next(p for p in rep["points"] if p["name"].lower() == name.lower())
        text += (f" Its path is {rep['path_length_mm'][p['id']]:.4g} mm long, peak speed "
                 f"{rep['peak_speed'][p['id']]['value']:.4g} mm/s.")
        chips = [f"path of {name}", f"plot speed"] + chips
        data["path_length_mm"] = rep["path_length_mm"][p["id"]]
    else:
        text += " Run kinematics to see it."
        chips = ["run kinematics"] + chips
    return Reply(text, "ok", chips=chips, data=data)


@command("distance between", "distance between {a} and {b}",
         "Distance over time between two tracked points (the start, the end, the smallest and the largest)",
         ["distance between left finger tip and right finger tip"], GROUP, options={"study": "motion study name"})
def distance_between(ctx, args, opts):
    from opencae.mbd import kinematics as K
    study = _study(ctx, None, opts)
    rep, _, _ = _report(ctx, study)
    a, b = _point(rep, args["a"]), _point(rep, args["b"])
    if a["id"] == b["id"]:
        raise CommandError("Name two different points.")
    K.add_user_distance(ctx.session.data_dir, study.id, a["name"], b["name"])
    rep, _, _ = _report(ctx, study, fresh=True)
    d = next(d for d in rep["distances"] if {d["a"], d["b"]} == {a["id"], b["id"]})
    text = (f"Distance between {a['name']} and {b['name']}: {d['start']:.4g} mm at the start, {d['end']:.4g} mm at "
            f"the end; smallest {d['min']:.4g} mm at t = {d['t_min']:.3g} s, largest {d['max']:.4g} mm at "
            f"t = {d['t_max']:.3g} s.")
    return Reply(text, "ok", chips=["plot distance", "explain motion"],
                 data={"a": a["name"], "b": b["name"], "t": rep["t"].tolist(), "d_mm": d["d"].tolist(),
                       **{k: d[k] for k in ("start", "end", "min", "t_min", "max", "t_max")}})


CHANNELS = {"gap": "distance", "distance": "distance", "distances": "distance", "speed": "point speed",
            "velocity": "point speed", "acceleration": "point acceleration", "accel": "point acceleration",
            "advantage": "mechanical advantage", "mechanical advantage": "mechanical advantage",
            "ma": "mechanical advantage"}


@command("plot", "plot {channel}",
         "Plot a kinematic quantity over time: gap, distance, speed, acceleration or mechanical advantage "
         "(a text sparkline here; save=file.png writes a picture)",
         ["plot gap", "plot speed", "plot advantage save=gap.png"], GROUP,
         options={"study": "motion study name", "save": "write a PNG picture to this file"})
def plot_cmd(ctx, args, opts):
    from opencae.mbd import kinematics as K
    study = _study(ctx, None, opts)
    rep, _, _ = _report(ctx, study)
    word = args["channel"].strip().lower()
    quantity = CHANNELS.get(word)
    if quantity is None:
        close = difflib.get_close_matches(word, list(CHANNELS), n=1, cutoff=0.6)
        quantity = CHANNELS[close[0]] if close else None
    if quantity is None:
        raise CommandError(f"I can plot: {', '.join(sorted(set(CHANNELS)))}.", chips=["plot gap", "plot speed"])
    items = [i for i in K.plot_items(rep) if i["quantity"] == quantity]
    if not items:
        raise CommandError(f"This study has no {quantity} to plot"
                           + (" (no coupled pair or tracked distance; use `distance between <a> and <b>`)."
                              if quantity == "distance" else
                              " (no tracked point with a single driving joint)." if "advantage" in quantity else "."))
    item = items[0]
    lines, chips = [], []
    for s in item["series"]:
        y = [v for v in s["y"] if v is not None]
        lines.append(f"{s['name']}: {min(y):.4g} .. {max(y):.4g} {item['y']['unit']}  {_spark(s['y'])}")
    text = f"{item['title']} over t = {rep['t'][0]:.3g} .. {rep['t'][-1]:.3g} s\n" + "\n".join(lines)
    saved = opts.get("save")
    if saved:
        text += "\n" + _save_png(item, Path(saved))
    return Reply(text, "ok", chips=["explain motion"], data={"plot": item})


def _save_png(item: dict, path: Path) -> str:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:  # noqa: BLE001
        return "Could not save the picture: matplotlib is not installed."
    path = path.with_suffix(".png")
    fig, ax = plt.subplots(figsize=(6.4, 3.4), dpi=110)
    for s in item["series"]:
        ax.plot(s["x"], [float("nan") if v is None else v for v in s["y"]], label=s["name"])
    ax.set_xlabel("time [s]")
    ax.set_ylabel(f"{item['y']['label']} [{item['y']['unit']}]")
    ax.set_title(item["title"], fontsize=9)
    ax.grid(alpha=.3)
    if len(item["series"]) > 1:
        ax.legend(fontsize=7)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)
    return f"Picture saved to {path}."
