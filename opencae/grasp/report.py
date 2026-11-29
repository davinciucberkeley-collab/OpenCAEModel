"""Figures and the HTML report for the grasp commands. Each command saves its section (JSON + images) in the
results folder; the report collects whatever sections exist."""
from __future__ import annotations

import html
import json
import math
import time
from pathlib import Path

import numpy as np

SECTIONS = ("linkage", "scoop", "check", "sim")
TITLES = {"linkage": "Finger mechanism (linkage)", "scoop": "Scooping statics (Eq. 1-2, Fig. 6)",
          "check": "Grasp check: drive forces against the requirement", "sim": "Scooping simulation"}


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


def save_section(folder: Path, name: str, data: dict, images: list) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f"{name}.json").write_text(json.dumps(_jsonable(dict(data, images=images, saved=time.time())),
                                                    indent=1))


# ------------------------------------------------------------------------------------------------ figures
def fig_friction_cone(res: dict, path: Path) -> None:
    """Paper Fig. 6: f_f = a_s f_c + b_s + f_r against the friction cone |f_f| <= mu_f f_c."""
    plt = _plt()
    a_s, b_s, mu = res["a_s"], res["b_s"], res["case"]["mu_f"]
    fmax = max([r["fc_min_N"] or 0 for r in res["rows"]] + [1.0]) * 1.2
    fc = np.linspace(0, fmax, 200)
    fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=130)
    ax.fill_between(fc, -mu * fc, mu * fc, color="0.88", label="friction cone |f_f| <= mu_f f_c")
    styles = ["-", "--", "-.", ":"]
    for k, r in enumerate(res["rows"]):
        ax.plot(fc, a_s * fc + b_s + r["fr_N"], styles[k % 4], color="#c0392b", lw=1.4,
                label=f"f_r = {r['fr_N']:g} N")
        if r["fc_min_N"] is not None:
            ax.axvline(r["fc_min_N"], color="k", ls="--", lw=0.9)
            ax.annotate(f"{r['fc_min_N']:.2f} N", (r["fc_min_N"], 0), textcoords="offset points", xytext=(3, -12),
                        fontsize=8)
    ax.set_xlim(0, fmax)
    ax.set_xlabel("roller normal force f_c (N)")
    ax.set_ylabel("required friction f_f (N)")
    ax.set_title(f"Friction cone, a_s = {a_s:.3f}, b_s = {b_s:.3f} N")
    ax.legend(fontsize=8, loc="upper left")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_sensitivity(sweeps: list, path: Path) -> None:
    plt = _plt()
    fig, axes = plt.subplots(1, len(sweeps), figsize=(4.2 * len(sweeps), 3.6), dpi=130)
    axes = np.atleast_1d(axes)
    label = {"alpha": "angle of attack alpha (deg)", "lc": "roller contact distance l_c (mm)",
             "mu_f": "roller friction mu_f", "phi": "object tilt phi (deg)"}
    for ax, sw in zip(axes, sweeps):
        x = np.array(sw["values"], float) * (1e3 if sw["param"] in ("lc", "h", "l") else 1)
        for k, (fr, ys) in enumerate(sw["fc_min"].items()):
            ax.plot(x, ys, ["-", "--", "-.", ":"][k % 4], label=f"f_r = {float(fr):g} N")
        ax.set_xlabel(label.get(sw["param"], sw["param"]))
        ax.set_ylabel("f_c,min (N)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def _draw_parts(ax, tris_by_group: dict, colours: dict, alpha: float = 0.85, edge: bool = False):
    from matplotlib.collections import PolyCollection
    for g, tris in tris_by_group.items():
        if len(tris) == 0:
            continue
        pc = PolyCollection(tris, facecolor=colours.get(g, "#888"), edgecolor=colours.get(g, "#888") if edge
                            else "none", linewidths=0.2, alpha=alpha)
        ax.add_collection(pc)


def _moved_tris(tris: np.ndarray, centre: np.ndarray, d: np.ndarray, th: float) -> np.ndarray:
    c, s = math.cos(th), math.sin(th)
    R = np.array([[c, -s], [s, c]])
    return (tris - centre) @ R.T + centre + d


def group_tris(model: dict, outl: dict, solver, z: np.ndarray) -> dict:
    """Triangles of every part in state z, keyed by part id (rollers follow their pin, without spin)."""
    out = {}
    for g, mem in model["groups"].items():
        spin = next((s for s in model["spinners"] if s["part"] == g), None)
        if spin is not None:
            carrier = spin["carrier"]
            p_now = solver.X(z, carrier, spin["centre"])
            for m in mem:
                out[m] = outl[m] + (p_now - spin["centre"])
            continue
        if g in solver.idx:
            i = 3 * solver.idx[g]
            for m in mem:
                out[m] = _moved_tris(outl[m], model["mech"].centres[g], z[i:i + 2], z[i + 2])
        else:
            for m in mem:
                out[m] = outl[m]
    return out


def _colours(model: dict) -> dict:
    import matplotlib
    cmap = matplotlib.colormaps["tab10"]
    cols = {}
    ground = model["mech"].ground
    k = 0
    for g, mem in model["groups"].items():
        for m in mem:
            if g in ground:
                cols[m] = "#9aa5b1"
            elif any(s["part"] == m for s in model["spinners"]):
                cols[m] = "#222222"
            else:
                cols[m] = matplotlib.colors.to_hex(cmap(k % 10))
        if g not in ground:
            k += 1
    return cols


def fig_linkage(model, solver, res, outl, paths: dict, straight: dict, key: str, path: Path) -> None:
    """Mechanism at mid-stroke with the paths of the followed points; the straight part of the main path in bold
    (paper Fig. 2)."""
    plt = _plt()
    fig, ax = plt.subplots(figsize=(6.4, 5.6), dpi=130)
    cols = _colours(model)
    i0, i1 = straight["straight_from"], straight["straight_to"]
    for idx, a in ((i0, 0.18), (i1, 0.18)):
        _draw_parts(ax, group_tris(model, outl, solver, res["z"][idx]), cols, alpha=a)
    mid = (i0 + i1) // 2
    _draw_parts(ax, group_tris(model, outl, solver, res["z"][mid]), cols, alpha=0.85)
    for name, P in paths.items():
        ax.plot(P[:, 0], P[:, 1], "--", lw=0.8, color="k" if name == key else "0.5")
    P = paths[key]
    ax.plot(P[i0:i1 + 1, 0], P[i0:i1 + 1, 1], "-", lw=2.4, color="#d35400",
            label=f"{key}: straight within {straight['tolerance']:.3g} over {straight['straight_length']:.1f}")
    ax.set_aspect("equal")
    ax.autoscale()
    ax.legend(fontsize=8, loc="best")
    ax.set_title("Finger mechanism: mid-stroke (solid), ends of the straight part (light)")
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_linkage_curves(rep: dict, path: Path, unit: str) -> None:
    plt = _plt()
    q = np.degrees(np.array(rep["q"]))
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.4), dpi=130)
    if rep.get("gap") is not None:
        axes[0].plot(q, rep["gap"], color="#2c3e50")
        axes[0].set_ylabel(f"opening (jaw gap), {unit}")
    axes[0].set_xlabel("input angle (deg)")
    axes[1].plot(q, rep["finger_angle_deg"], color="#8e44ad")
    axes[1].set_xlabel("input angle (deg)")
    axes[1].set_ylabel("finger rotation (deg)")
    if rep.get("force_per_torque") is not None:
        y = np.array(rep["force_per_torque"], float)
        axes[2].plot(q, y, color="#16a085")
        axes[2].set_ylabel("finger force per input torque (N per N m)")
        finite = y[np.isfinite(y)]
        if finite.size:
            axes[2].set_ylim(0, np.percentile(finite, 95) * 1.2)
    axes[2].set_xlabel("input angle (deg)")
    s0, s1 = rep["straight"]["straight_from"], rep["straight"]["straight_to"]
    for ax in axes:
        ax.axvspan(q[s0], q[s1], color="#f39c12", alpha=0.12)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def gif_linkage(model, solver, res, outl, paths, key, path: Path, frames: int = 36) -> None:
    plt = _plt()
    from PIL import Image
    cols = _colours(model)
    idx = np.linspace(0, len(res["z"]) - 1, frames).astype(int)
    allp = np.concatenate([t.reshape(-1, 2) for t in outl.values() if len(t)])
    span = np.ptp(allp, axis=0).max()
    lo = allp.min(0) - 0.6 * span
    hi = allp.max(0) + 0.6 * span
    imgs = []
    for i in idx:
        fig, ax = plt.subplots(figsize=(5, 4.6), dpi=80)
        _draw_parts(ax, group_tris(model, outl, solver, res["z"][i]), cols)
        P = paths[key]
        ax.plot(P[:, 0], P[:, 1], "--", lw=0.8, color="k")
        ax.plot(P[i, 0], P[i, 1], "o", color="#d35400")
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect("equal")
        ax.set_title(f"input {math.degrees(res['q'][i]):.0f} deg")
        ax.axis("off")
        fig.canvas.draw()
        imgs.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
        plt.close(fig)
    imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=90, loop=0)


def fig_sim(runs: list, path: Path) -> None:
    plt = _plt()
    fig, ax = plt.subplots(figsize=(6.4, 3.8), dpi=130)
    for r in runs:
        if not r.get("ok"):
            continue
        ax.plot(np.array(r["t"]) - r["t"][0], np.array(r["s"]) * 1e3, label=r["label"])
    ax.axhline(0, color="k", lw=0.6)
    ax.set_xlabel("time after the settle phase (s)")
    ax.set_ylabel("object moved towards the thumb (mm)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def gif_sim(case, run: dict, path: Path) -> None:
    plt = _plt()
    from matplotlib.patches import Circle, Polygon
    from PIL import Image
    imgs = []
    a = case.alpha
    l, h = case.l, case.h
    base = (case.pile - 1) * h
    near = np.array([l * math.cos(case.phi), base + l * math.sin(case.phi)])
    tu = np.array([math.cos(a), math.sin(a)])
    tn = np.array([-math.sin(a), math.cos(a)])
    for f in run["frames"]:
        fig, ax = plt.subplots(figsize=(5.4, 3.0), dpi=80)
        ax.axhline(0, color="k", lw=1)
        for lx, lz in f["low"]:
            ax.add_patch(Polygon([[lx - l / 2, lz - h / 2], [lx + l / 2, lz - h / 2], [lx + l / 2, lz + h / 2],
                                  [lx - l / 2, lz + h / 2]], closed=True, color="#bdc3c7"))
        cx, cz, th = f["obj"]
        R = np.array([[math.cos(-th), -math.sin(-th)], [math.sin(-th), math.cos(-th)]]).T
        R = np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]])
        corners = np.array([[-l / 2, -h / 2], [l / 2, -h / 2], [l / 2, h / 2], [-l / 2, h / 2]]) @ R.T + [cx, cz]
        ax.add_patch(Polygon(corners, closed=True, color="#2980b9"))
        t0 = near - tu * 0.002
        ax.add_patch(Polygon([t0, t0 + tu * 0.06, t0 + tu * 0.06 - tn * 0.004, t0 - tn * 0.004], closed=True,
                             color="#7f8c8d"))
        rx, rz = f["roller"]
        ax.add_patch(Circle((rx, rz), case.roller_r, color="#222"))
        ax.set_xlim(-0.01, l + 0.06)
        ax.set_ylim(-0.005, base + 0.06)
        ax.set_aspect("equal")
        ax.set_title(f"t = {f['t']:.2f} s")
        ax.axis("off")
        fig.canvas.draw()
        imgs.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
        plt.close(fig)
    if imgs:
        imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=60, loop=0)


# ------------------------------------------------------------------------------------------------ html
def _table(rows: list, head: list) -> str:
    out = "<table><tr>" + "".join(f"<th>{html.escape(h)}</th>" for h in head) + "</tr>"
    for r in rows:
        out += "<tr>" + "".join(f"<td>{html.escape(str(c))}</td>" for c in r) + "</tr>"
    return out + "</table>"


def write_html(folder: Path) -> Path:
    parts = []
    for name in SECTIONS:
        p = folder / f"{name}.json"
        if not p.exists():
            continue
        d = json.loads(p.read_text())
        body = f"<h2>{html.escape(TITLES[name])}</h2>"
        if d.get("summary"):
            body += f"<p>{html.escape(d['summary'])}</p>"
        if d.get("table"):
            body += _table(d["table"]["rows"], d["table"]["head"])
        for img in d.get("images", []):
            body += f'<figure><img src="{html.escape(img)}" alt="{html.escape(img)}"></figure>'
        for key, title in (("notes", "How it was found"), ("assumptions", "Assumptions"),
                           ("limitations", "Limitations")):
            if d.get(key):
                body += f"<h3>{title}</h3><ul>" + "".join(f"<li>{html.escape(str(x))}</li>" for x in d[key]) + "</ul>"
        parts.append(f"<section>{body}</section>")
    page = f"""<!doctype html><html><head><meta charset="utf-8"><title>Grasp analysis</title>
<style>body{{font-family:system-ui,Segoe UI,sans-serif;max-width:1050px;margin:24px auto;padding:0 16px;color:#222}}
table{{border-collapse:collapse;margin:8px 0}}td,th{{border:1px solid #ccc;padding:4px 8px;text-align:left}}
th{{background:#f3f4f6}}img{{max-width:100%}}section{{margin-bottom:28px}}
.note{{background:#fff3cd;padding:8px 12px;border-radius:6px}}</style></head><body>
<h1>Grasp analysis</h1>
<p class="note">Rigid-link, quasi-static and rigid-contact models. A passing check plans a test; it does not prove
the grasp. Every assumption is listed with its section.</p>
{''.join(parts) or '<p>No grasp results yet.</p>'}
</body></html>"""
    out = folder / "report.html"
    out.write_text(page)
    return out
