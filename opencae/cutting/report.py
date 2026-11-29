"""Results of a cutting run: saved data, plots, an animation and an HTML report."""
from __future__ import annotations

import html
import json
import math
from pathlib import Path

import numpy as np


def stress_profile(r: dict, frame: int = -1) -> dict:
    """Von Mises stress and plastic strain against depth directly below the tool edge (the workpiece stress at
    contact), from the given frame. Depth is measured from the cut line downwards (mm)."""
    s = r["setup"]
    f = r["frames"][frame]
    elems = r["elems"]
    xy = f["x"][elems].mean(1)
    tool = f["tool"]
    x_tip = float(tool[:, 0].min())
    yc = s.height - s.depth
    # one element per original row: the one whose centre is now closest to the edge in x, below the cut line
    y0 = r["nodes0"][elems].mean(1)[:, 1]
    rows = np.unique(np.round(y0[y0 < yc], 12))
    pick = []
    for yr in rows[::-1]:
        cand = np.nonzero(f["alive"] & (np.abs(y0 - yr) < 1e-12))[0]
        if len(cand):
            pick.append(cand[np.argmin(np.abs(xy[cand, 0] - x_tip))])
    pick = np.array(pick, int)
    depth = (yc - xy[pick, 1]) * 1e3 if len(pick) else np.zeros(0)
    o = np.argsort(depth)
    pick = pick[o] if len(pick) else pick
    return {"depth_mm": depth[o], "vm_MPa": f["vm"][pick] / 1e6, "ep": f["ep"][pick], "T_C": f["T"][pick],
            "x_tip_mm": x_tip * 1e3}


def save(r: dict, folder: Path) -> Path:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    fr = r["frames"]
    np.savez_compressed(folder / "cutting.npz", nodes0=r["nodes0"].astype(np.float32), elems=r["elems"],
                        t=np.array([f["t"] for f in fr]), x=np.stack([f["x"] for f in fr]),
                        alive=np.stack([f["alive"] for f in fr]), vm=np.stack([f["vm"] for f in fr]),
                        ep=np.stack([f["ep"] for f in fr]).astype(np.float16), T=np.stack([f["T"] for f in fr]),
                        tool=np.stack([f["tool"] for f in fr]),
                        **{"hist_" + k: v for k, v in r["hist"].items()})
    meta = {"summary": r["summary"], "setup": {k: v for k, v in vars(r["setup"]).items()},
            "material": r["material"].to_dict()}
    (folder / "cutting.json").write_text(json.dumps(meta, indent=1, default=float))
    return folder


def _field_ax(ax, f, elems, key, label, cmap, vmin=None, vmax=None, window=None):
    from matplotlib.collections import PolyCollection
    a = f["alive"]
    vals = f[key][a] / (1e6 if key == "vm" else 1.0)
    pc = PolyCollection(f["x"][elems[a]] * 1e3, array=vals, cmap=cmap, edgecolors="face", linewidths=0.05)
    if vmin is not None:
        pc.set_clim(vmin, vmax)
    ax.add_collection(pc)
    ax.fill(f["tool"][:, 0] * 1e3, f["tool"][:, 1] * 1e3, color="#9a9a9a", ec="#555", lw=0.6)
    if window:
        ax.set_xlim(*window[0]); ax.set_ylim(*window[1])
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
    return pc


def plots(r: dict, folder: Path) -> dict:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    folder = Path(folder)
    s = r["setup"]
    m = r["summary"]
    elems = r["elems"]
    out = {}
    f = r["frames"][-1]
    xt = float(f["tool"][:, 0].min()) * 1e3
    H = s.height * 1e3
    win = ((xt - 6 * s.depth * 1e3 - 0.1, xt + 3 * s.depth * 1e3 + 0.1),
           (H - 6 * s.depth * 1e3, H + 5 * s.depth * 1e3))
    vmax = max(float(np.max([fr["vm"].max() for fr in r["frames"]])) / 1e6, 1.0)
    # fields at the end of the cut
    fig, axs = plt.subplots(1, 3, figsize=(16, 4.6))
    for ax, key, lab, cm, lo, hi in ((axs[0], "vm", "von Mises stress (MPa)", "jet", 0, vmax),
                                     (axs[1], "ep", "equivalent plastic strain (-)", "viridis", None, None),
                                     (axs[2], "T", "temperature (deg C)", "inferno", None, None)):
        pc = _field_ax(ax, f, elems, key, lab, cm, lo, hi, win)
        fig.colorbar(pc, ax=ax, shrink=0.85, label=lab)
    fig.suptitle(f"Chip formation, {r['material'].name}: d = {s.depth * 1e3:g} mm, rake {s.rake_deg:g} deg, "
                 f"V = {s.speed:g} m/s, tool travel {m['tool_travel_mm']:.2f} mm")
    fig.tight_layout()
    fig.savefig(folder / "fields.png", dpi=120)
    plt.close(fig)
    out["fields"] = folder / "fields.png"
    # forces
    h = r["hist"]
    travel = (s.length + 0.2 * s.depth - h["x_tool"]) * 1e3
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(travel, h["Fc"], label="cutting force Fc", lw=1)
    ax.plot(travel, h["Ft"], label="thrust force Ft", lw=1)
    if m["cutting_force_N"] == m["cutting_force_N"]:
        ax.axhline(m["cutting_force_N"], color="C0", ls="--", lw=0.8)
        ax.axhline(m["thrust_force_N"], color="C1", ls="--", lw=0.8)
    ax.set_xlabel("tool travel (mm)"); ax.set_ylabel(f"force (N) for width {s.width * 1e3:g} mm")
    ax.grid(alpha=0.3); ax.legend()
    fig.tight_layout(); fig.savefig(folder / "forces.png", dpi=120); plt.close(fig)
    out["forces"] = folder / "forces.png"
    # stress under the tool
    pr = stress_profile(r)
    if len(pr["depth_mm"]):
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.plot(pr["vm_MPa"], pr["depth_mm"], "o-", ms=3, label="von Mises")
        ax.axvline(r["material"].A / 1e6, color="r", ls="--", lw=0.8, label="initial yield A")
        ax.invert_yaxis(); ax.set_xlabel("stress (MPa)"); ax.set_ylabel("depth below the cut line (mm)")
        ax.set_title("Workpiece stress directly below the tool edge\n(the top point is the layer on the cut line)",
                     fontsize=10); ax.grid(alpha=0.3); ax.legend()
        fig.tight_layout(); fig.savefig(folder / "stress_below_tool.png", dpi=120); plt.close(fig)
        out["profile"] = folder / "stress_below_tool.png"
    # animation
    try:
        from matplotlib.animation import FuncAnimation, PillowWriter
        fig, ax = plt.subplots(figsize=(8, 4.5))
        Hm = s.height * 1e3
        win2 = ((max(0.0, s.length * 1e3 - (s.cut_length * 1e3 + 12 * s.depth * 1e3)), s.length * 1e3 + 0.3),
                (Hm - 6 * s.depth * 1e3, Hm + 6 * s.depth * 1e3))

        def draw(i):
            ax.clear()
            _field_ax(ax, r["frames"][i], elems, "vm", "", "jet", 0, vmax, win2)
            ax.set_title(f"von Mises stress (0-{vmax:.0f} MPa), t = {r['frames'][i]['t'] * 1e6:.1f} us")
        anim = FuncAnimation(fig, draw, frames=len(r["frames"]), interval=120)
        anim.save(folder / "chip.gif", writer=PillowWriter(fps=8))
        plt.close(fig)
        out["animation"] = folder / "chip.gif"
    except Exception:  # noqa: BLE001 - the animation is optional
        pass
    return out


def write_html(r: dict, merchant: dict | None, folder: Path, imgs: dict) -> Path:
    s, m, mat = r["setup"], r["summary"], r["material"]
    rows = [
        ("Cutting force Fc", m["cutting_force_N"], "N", merchant and merchant["Fc_N"]),
        ("Thrust force Ft", m["thrust_force_N"], "N", merchant and merchant["Ft_N"]),
        ("Specific cutting energy", m["specific_cutting_energy_N_mm2"], "N/mm2",
         merchant and merchant["specific_cutting_energy_N_mm2"]),
        ("Chip thickness", m["chip_thickness_mm"], "mm", merchant and merchant["chip_thickness_mm"]),
        ("Shear angle", m["shear_angle_deg"], "deg", merchant and merchant["shear_angle_deg"]),
        ("Max temperature", m["max_temperature_C"], "deg C", merchant and merchant["shear_plane_temperature_C"]),
        ("Max plastic strain", m["max_plastic_strain"], "-", merchant and merchant["equivalent_strain"]),
        ("Max von Mises (anywhere)", m["max_von_mises_MPa"], "MPa", None),
        ("Max von Mises below the cut line", m["max_von_mises_below_cut_MPa"], "MPa", None),
        ("Plastic layer under the machined surface (eps_p > 0.2 %)", m["plastic_layer_depth_mm"], "mm", None),
    ]
    fmt = lambda v: "-" if v is None or (isinstance(v, float) and v != v) else f"{v:.4g}"  # noqa: E731
    trs = "".join(f"<tr><td>{html.escape(a)}</td><td>{fmt(b)}</td><td>{c}</td><td>{fmt(d)}</td></tr>"
                  for a, b, c, d in rows)
    lim = "".join(f"<li>{html.escape(x)}</li>" for x in m["limitations"])
    ass = "".join(f"<li>{html.escape(x)}</li>" for x in (merchant or {}).get("assumptions", []))
    im = "".join(f'<figure><img src="{Path(p).name}" style="max-width:100%"></figure>' for p in imgs.values())
    run = (f"{m['elements']} elements of {m['element_size_um']:.1f} um in the cut zone, {m['steps']} steps, "
           f"mass scaling x{m['mass_scaling']:.3g} (kinetic/plastic energy {m['kinetic_to_plastic_energy']:.3f}), "
           f"{m['mass_scaled_elements']} squeezed elements given extra mass (+{m['added_mass_fraction']:.1%}), "
           f"{m['deleted_on_cut_line']} separated on the cut line, {m['deleted_distorted']} removed as inverted; "
           f"{m['runtime_s']:.0f} s; status {m['status']}.")
    doc = f"""<!doctype html><meta charset="utf-8"><title>Orthogonal cutting</title>
<style>body{{font:14px system-ui;margin:24px;max-width:1100px}}td,th{{padding:4px 10px;border-bottom:1px solid #ddd}}
th{{text-align:left}}.note{{color:#555}}</style>
<h1>Orthogonal cutting: {html.escape(mat.name)}</h1>
<p style="background:#fff3cd;padding:8px 12px;border-radius:6px"><b>Indicative result.</b> This is a 2-D explicit
model without remeshing; across mesh and mass-scaling settings the cutting force moved -35 % to +15 % in our AISI 1045
check. Use it to see how the chip forms and where the stress and heat are, and the forces as an estimate to compare with
the hand calculation and a measurement - not as a verified value.
{"<br>Checks of this run: " + html.escape("; ".join(m["reliability"]["issues"])) if m["reliability"]["issues"] else ""}</p>
<p>Uncut chip thickness {s.depth * 1e3:g} mm, width {s.width * 1e3:g} mm, rake {s.rake_deg:g} deg, clearance
{s.clearance_deg:g} deg, edge radius {s.edge_radius * 1e3:g} mm, cutting speed {s.speed:g} m/s, friction
{s.mu:g}. Material data: {html.escape(mat.source)} ({mat.status}).</p>
<table><tr><th>Result</th><th>Simulation (2-D explicit FE)</th><th>Unit</th><th>Hand estimate (Merchant)</th></tr>
{trs}</table>
<p class="note">{html.escape(run)}</p>{im}
<h2>Limits of this simulation</h2><ul>{lim}</ul>
<h2>Hand estimate assumptions</h2><ul>{ass}</ul>
<p class="note">A simulation of cutting is a model; check forces against a measurement (dynamometer) before relying
on them.</p>"""
    p = Path(folder) / "report.html"
    p.write_text(doc, encoding="utf-8")
    return p
