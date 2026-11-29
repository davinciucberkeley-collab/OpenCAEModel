"""2-D orthogonal cutting: explicit dynamic finite elements, plane strain, Lagrangian.

What it models
- Workpiece: 4-node quadrilaterals, 2x2 Gauss points with B-bar (selective reduced integration of the volumetric
  part: no hourglass modes, no volumetric locking in plastic flow), updated Lagrangian with the Jaumann stress rate,
  linear + quadratic bulk viscosity.
- Material: J2 plasticity with Johnson–Cook flow stress (strain hardening, strain-rate hardening, thermal softening),
  radial return; adiabatic heating from plastic work (Taylor–Quinney factor).
- Separation: a thin sacrificial row of elements on the cut line (the classic "parting line" model): an element of that
  row is deleted when its equivalent plastic strain reaches the separation strain. The chip separates from the
  workpiece there and nowhere else. (Elements that turn inside out anywhere are deleted too and counted.)
- Tool: rigid, moving at the cutting speed; rake face with the rake angle, flank with the clearance angle, edge
  radius; kinematic node-to-surface contact with Coulomb friction. The force on the tool is the momentum the
  contact takes out of the workpiece.
- Supports: workpiece bottom fixed, left (far) end held in the cutting direction, unless set otherwise
  (``CutSetup.supports``: bottom / left each "fixed", "x", "y" or "none").
- Mass scaling (optional, reported): density is multiplied so the stable time step is larger; the run reports the
  kinetic-to-internal energy ratio so you can see the result stayed quasi-static.

What it does not model (stated in every result): heat conduction (adiabatic), tool wear and tool deformation,
chip self-contact and curl onto the workpiece, residual stress after unloading, 3-D effects (side flow, burrs).

Units: SI internally (m, kg, s, Pa, deg C). Forces are reported per unit width and for the given width b.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from .materials import JCMaterial

SQ32 = math.sqrt(1.5)
# Mass scaling per quality. Measured on AISI 1045 (d = 0.1 mm, 2 m/s, rake 5 deg) with the setups below, the cutting
# force was 172 N (4 elements per depth, scaling 400), 150 N (6, 400), 134 N (4, 100) and 99 N (6, 100): lower
# scaling and finer meshes crush the layer along the rake face (the secondary shear zone is thinner than an element),
# so more elements are removed and the chip thins. Without remeshing the result is therefore INDICATIVE; the
# setting with the least element removal and the most complete energy account (4 / 400) is the default.
SENSITIVITY_NOTE = ("indicative: in the AISI 1045 check the cutting force ranged 99-172 N (-35 % to +15 % of 150 N) "
                    "across mesh and mass-scaling settings; this solver has no remeshing, so the secondary shear zone "
                    "on the rake face is not resolved")
QUALITY_MASS_SCALING = {"quick": 400.0, "standard": 400.0, "accurate": 400.0}
ADDED_MASS_CAP = 0.05
SMS_LIMIT = 100.0


@dataclass
class CutSetup:
    length: float = 3e-3          # workpiece length (x), m
    height: float = 1e-3          # workpiece height (y), m
    depth: float = 0.1e-3         # uncut chip thickness d, m
    width: float = 1e-3           # cutting width b (out of plane), m
    rake_deg: float = 5.0         # rake angle (positive: face leans away from the chip)
    clearance_deg: float = 5.0    # clearance (flank) angle
    edge_radius: float = 0.02e-3  # m
    speed: float = 2.0            # cutting speed, m/s
    mu: float = 0.3               # Coulomb friction on the tool
    cut_length: float = 0.6e-3    # how far the tool travels while cutting, m
    elements_per_depth: int = 4   # element size in the cut zone = depth / this
    separation_strain: float = 1.0
    taylor_quinney: float = 0.9
    mass_scaling: float = 0.0     # 0 = automatic: the largest allowed by the quality, 1 = none
    quality: str = "standard"     # kept for the command interface; see QUALITY_MASS_SCALING
    max_steps: int = 0            # 0 = no limit; otherwise the mass scaling rises to keep the steps below it
    frames: int = 60
    cfl: float = 0.5
    T0: float = 20.0
    supports: dict = field(default_factory=lambda: {"bottom": "fixed", "left": "x"})
    notes: list = field(default_factory=list)


# ------------------------------------------------------------------------------------------------ mesh

def make_mesh(s: CutSetup):
    """Structured quad mesh. Columns of the cut-zone size along x; rows: fine (cut-zone size) from the top down to
    3 depths below the cut, then growing by 1.3 to the bottom. One thin sacrificial row (half the cut-zone size)
    is centred on the cut line y = H - d."""
    h = s.depth / s.elements_per_depth
    H, L = s.height, s.length
    yc = H - s.depth
    hs = 0.5 * h
    ys = [H]
    y = H
    while y - h > yc + hs / 2 + 1e-12 * H:       # chip layer rows above the sacrificial row
        y -= h
        ys.append(y)
    ys[-1] = yc + hs / 2                           # snap the last chip row to the sacrificial row's top
    ys.append(yc - hs / 2)                         # sacrificial row bottom
    y = yc - hs / 2
    fine_bottom = max(yc - 3 * s.depth, 0.0)
    while y - h > fine_bottom + 1e-12 * H:
        y -= h
        ys.append(y)
    step = h
    while y > 1e-12 * H:
        step *= 1.3
        y = max(y - step, 0.0)
        if y < 0.5 * step:
            y = 0.0
        ys.append(y)
    ys = np.array(sorted(set(np.round(ys, 12))))
    nx = max(int(round(L / h)), 4)
    xs = np.linspace(0.0, L, nx + 1)
    X, Y = np.meshgrid(xs, ys)                     # (ny+1, nx+1)
    nodes = np.column_stack([X.ravel(), Y.ravel()])
    nxn = nx + 1
    ny = len(ys) - 1
    i, j = np.meshgrid(np.arange(nx), np.arange(ny))
    n0 = (j * nxn + i).ravel()
    elems = np.column_stack([n0, n0 + 1, n0 + 1 + nxn, n0 + nxn])   # counter-clockwise
    row = j.ravel()
    sac_row = int(np.argmin(np.abs((ys[:-1] + ys[1:]) / 2 - yc)))
    sacrificial = row == sac_row
    return nodes, elems, sacrificial, h, ys


# ------------------------------------------------------------------------------------------------ tool

def tool_polygon(s: CutSetup, n_arc: int = 10) -> np.ndarray:
    """Convex tool outline (CCW) with its edge-radius centre at the origin offset so that the lowest point of the
    edge is at (0, 0) when placed. Rake face goes up and leans +x by the rake angle; the flank goes +x and up by the
    clearance angle."""
    a = math.radians(s.rake_deg)
    c = math.radians(s.clearance_deg)
    r = max(s.edge_radius, 1e-9)
    # outward normals of the rake face (pointing -x, tilted) and flank (pointing -y, tilted)
    n_rake = np.array([-math.cos(a), math.sin(a)])
    n_flank = np.array([math.sin(c), -math.cos(c)])
    # the edge arc runs from the rake-face normal to the flank normal through the bottom-left (counter-clockwise)
    t0 = math.atan2(n_rake[1], n_rake[0])
    t1 = math.atan2(n_flank[1], n_flank[0])
    if t1 < t0:
        t1 += 2 * math.pi
    ts = np.linspace(t0, t1, n_arc)
    arc = np.column_stack([r * np.cos(ts), r * np.sin(ts)])
    # far points: up the rake face and along the flank, then the back of the tool
    up = np.array([math.sin(a), math.cos(a)])
    along = np.array([math.cos(c), math.sin(c)])
    Lr = max(8 * s.depth, 0.9e-3)
    Lf = max(6 * s.depth, 0.7e-3)
    p_rake = arc[0] + up * Lr
    p_flank = arc[-1] + along * Lf
    back = np.array([p_flank[0], p_rake[1]])
    # CCW order: rake top -> down the rake face -> arc -> along the flank -> back corner
    poly = np.vstack([p_rake, arc, p_flank, back])
    poly[:, 1] -= poly[:, 1].min()               # lowest point of the edge at y = 0
    poly[:, 0] -= arc[:, 0].min()                # leftmost point of the edge at x = 0
    # make it counter-clockwise
    area = 0.5 * np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1])
    if area < 0:
        poly = poly[::-1].copy()
    return poly


def _edges(poly):
    p0 = poly
    p1 = np.roll(poly, -1, axis=0)
    d = p1 - p0
    lens = np.linalg.norm(d, axis=1)
    keep = lens > 1e-15
    p0, d, lens = p0[keep], d[keep], lens[keep]
    t = d / lens[:, None]
    n = np.column_stack([t[:, 1], -t[:, 0]])     # outward normal of a CCW polygon
    return p0, n


# ------------------------------------------------------------------------------------------------ solver

def run(mat: JCMaterial, s: CutSetup, progress=None, cancelled=None) -> dict:
    t_start = time.time()
    nodes0, elems, sac, h, ys = make_mesh(s)
    N, E = len(nodes0), len(elems)
    x = nodes0.copy()
    v = np.zeros_like(x)
    rho = mat.rho
    G, K = mat.G, mat.K
    lam = K - 2.0 * G / 3.0
    c_wave = math.sqrt((K + 4.0 * G / 3.0) / rho)

    # step size and mass scaling
    h_crit = 0.5 * h                                     # sacrificial row is h/2 thick
    dt0 = s.cfl * h_crit / c_wave
    travel_time = (s.cut_length + 2 * s.edge_radius + 0.3 * s.depth) / s.speed
    ms = s.mass_scaling
    if ms <= 0:
        ms_max = QUALITY_MASS_SCALING.get(s.quality, 25.0)
        ms = max(1.0, (travel_time / dt0 / s.max_steps) ** 2 * 1.05) if s.max_steps else ms_max
        ms = min(ms, ms_max) if not s.max_steps else ms
    dt = dt0 * math.sqrt(ms)
    n_steps = int(math.ceil(travel_time / dt))

    # element geometry: 2x2 Gauss points, B-bar (selective reduced integration of the volumetric part)
    g = 1.0 / math.sqrt(3.0)
    GP = [(-g, -g), (g, -g), (g, g), (-g, g)]
    dNdxi = np.array([[0.25 * np.array([-(1 - et), (1 - et), (1 + et), -(1 + et)]),
                       0.25 * np.array([-(1 - xi), -(1 + xi), (1 + xi), (1 - xi)])] for xi, et in GP])  # (4,2,4)

    def geom(xx):
        """Per element and Gauss point: shape-function gradients bx, by (E,4gp,4n), weights J (E,4gp), area A (E),
        and the volume-averaged gradients bbx, bby (E,4n) for the B-bar volumetric part."""
        xe = xx[elems]                                                   # (E,4,2)
        J11 = np.einsum("gn,en->eg", dNdxi[:, 0], xe[:, :, 0]); J12 = np.einsum("gn,en->eg", dNdxi[:, 0], xe[:, :, 1])
        J21 = np.einsum("gn,en->eg", dNdxi[:, 1], xe[:, :, 0]); J22 = np.einsum("gn,en->eg", dNdxi[:, 1], xe[:, :, 1])
        det = J11 * J22 - J12 * J21
        ds = np.where(np.abs(det) > 1e-40, det, 1e-40)
        bx = (J22[:, :, None] * dNdxi[None, :, 0, :] - J12[:, :, None] * dNdxi[None, :, 1, :]) / ds[:, :, None]
        by = (-J21[:, :, None] * dNdxi[None, :, 0, :] + J11[:, :, None] * dNdxi[None, :, 1, :]) / ds[:, :, None]
        A = det.sum(1)                                                   # Gauss weights are 1
        As = np.where(np.abs(A) > 1e-40, A, 1e-40)
        bbx = (bx * det[:, :, None]).sum(1) / As[:, None]
        bby = (by * det[:, :, None]).sum(1) / As[:, None]
        return xe, det, A, bx, by, bbx, bby

    _, _, A0, _, _, _, _ = geom(x)
    mass = np.zeros(N)
    np.add.at(mass, elems.ravel(), np.repeat(rho * ms * A0 / 4.0, 4))
    mass_physical = float(rho * A0.sum())                 # per metre of width, without any scaling
    elem_sms = np.ones(E)                                  # selective mass scaling factor per element (>= 1)
    mass0_total = float(mass.sum())
    added = [0.0]
    SMS_MAX = SMS_LIMIT

    # state per element and Gauss point
    sxx = np.zeros((E, 4)); syy = np.zeros((E, 4)); sxy = np.zeros((E, 4)); szz = np.zeros((E, 4))
    ep = np.zeros((E, 4)); rate = np.zeros((E, 4)); T = np.full((E, 4), s.T0)
    alive = np.ones(E, bool)
    deleted_distorted = 0

    # supports
    bottom = nodes0[:, 1] < 1e-12 * s.height + 1e-15
    left = nodes0[:, 0] < 1e-12 * s.length + 1e-15
    sup = dict({"bottom": "fixed", "left": "x"}, **(s.supports or {}))
    for side, kind in sup.items():
        if side not in ("bottom", "left") or kind not in ("fixed", "x", "y", "none"):
            raise ValueError(f"support {side}={kind}: bottom/left may be fixed, x, y or none")
    if sup["bottom"] == "none" and sup["left"] == "none":
        raise ValueError("the workpiece has no support: fix its bottom or its far end")
    fix_x = np.zeros(len(nodes0), bool)
    fix_y = np.zeros(len(nodes0), bool)
    for mask, kind in ((bottom, sup["bottom"]), (left, sup["left"])):
        if kind in ("fixed", "x"):
            fix_x |= mask
        if kind in ("fixed", "y"):
            fix_y |= mask

    # tool: its lowest edge point at the cut line, starting just right of the workpiece end
    poly0 = tool_polygon(s)
    yc = s.height - s.depth
    tool_x0 = s.length + 0.2 * s.depth
    poly0 = poly0 + np.array([tool_x0, yc])
    V_tool = np.array([-s.speed, 0.0])
    e_p0, e_n = _edges(poly0)
    pmin0, pmax0 = poly0.min(axis=0), poly0.max(axis=0)

    frame_every = max(1, n_steps // max(s.frames, 1))
    frames = []
    hist = {"t": [], "x_tool": [], "Fc": [], "Ft": [], "KE": [], "IE": [], "W_ext": []}
    W_ext = 0.0
    W_plastic = 0.0
    W_fric = 0.0
    ce = elems
    vol0 = A0.copy()

    def node_active():
        act = np.zeros(N, bool)
        act[elems[alive].ravel()] = True
        return act

    def vm_of(sxx, syy, sxy, szz):
        p = (sxx + syy + szz) / 3.0
        return SQ32 * np.sqrt((sxx - p) ** 2 + (syy - p) ** 2 + (szz - p) ** 2 + 2 * sxy ** 2)

    act_nodes = node_active()
    last_report = 0.0
    status = "finished"
    shift1 = np.zeros(2)
    for step in range(n_steps + 1):
        t = step * dt
        # --- kinematics at x
        xe, det, A, bx, by, bbx, bby = geom(x)
        # an element crushed so thin that its own stable time step is below the step used is removed (counted):
        # it would otherwise make the whole run unstable
        d13 = np.linalg.norm(xe[:, 2] - xe[:, 0], axis=1); d24 = np.linalg.norm(xe[:, 3] - xe[:, 1], axis=1)
        thick = np.abs(A) / np.maximum(np.maximum(d13, d24), 1e-30)
        # selective mass scaling: an element squeezed thinner than the step allows gets extra mass (its nodes), so its
        # own stable step matches; only when that would need more than SMS_MAX times its mass is it removed
        need = (1.15 * s.cfl * h_crit / np.maximum(thick, 1e-30)) ** 2
        grow = alive & (need > elem_sms) & (need <= SMS_MAX)
        too_much = np.zeros(E, bool)
        if grow.any():
            add = rho * ms * vol0 / 4.0 * (need * 1.2 - elem_sms)
            # keep the added mass below 5 % of the workpiece: past that an element is removed instead (counted),
            # because a heavy chip changes the result more than a missing element does
            gi = np.nonzero(grow)[0]
            room = ADDED_MASS_CAP * mass0_total - added[0]
            ok = gi[np.cumsum(4 * add[gi]) <= room]
            too_much[gi[~np.isin(gi, ok)]] = True
            if len(ok):
                np.add.at(mass, elems[ok].ravel(), np.repeat(add[ok], 4))
                added[0] += float(4 * add[ok].sum())
                elem_sms[ok] = need[ok] * 1.2
        bad = alive & ((A <= 0.02 * vol0) | (det.min(1) <= 0) | (need > SMS_MAX) | too_much)
        if bad.any():
            deleted_distorted += int(bad.sum())
            alive &= ~bad
            act_nodes = node_active()
        ve = v[elems]                                                    # (E,4n,2)
        vx, vy = ve[:, None, :, 0], ve[:, None, :, 1]                    # (E,1,4)
        Lxx = (vx * bx).sum(2); Lxy = (vx * by).sum(2)
        Lyx = (vy * bx).sum(2); Lyy = (vy * by).sum(2)
        trbar = (ve[:, :, 0] * bbx).sum(1) + (ve[:, :, 1] * bby).sum(1)  # element volumetric rate (B-bar)
        corr = 0.5 * (trbar[:, None] - (Lxx + Lyy))
        dxx, dyy, dxy = Lxx + corr, Lyy + corr, 0.5 * (Lxy + Lyx)
        w = 0.5 * (Lxy - Lyx)
        trD = dxx + dyy
        # --- stress update (Jaumann rate, hypo-elastic trial, radial return)
        r_xx = 2 * w * sxy; r_yy = -2 * w * sxy; r_xy = w * (syy - sxx)
        sxx = sxx + dt * (r_xx + lam * trD + 2 * G * dxx)
        syy = syy + dt * (r_yy + lam * trD + 2 * G * dyy)
        sxy = sxy + dt * (r_xy + 2 * G * dxy)
        szz = szz + dt * (lam * trD)
        p = (sxx + syy + szz) / 3.0
        dvx, dvy, dvz = sxx - p, syy - p, szz - p
        q = SQ32 * np.sqrt(dvx * dvx + dvy * dvy + dvz * dvz + 2 * sxy * sxy)
        sy = mat.flow_stress(ep, np.maximum(rate, mat.rate0), T)
        yl = alive[:, None] & (q > sy)
        dep = np.zeros((E, 4))
        if yl.any():
            qi, syi, epi, Ti = q[yl], sy[yl], ep[yl], T[yl]
            de = np.maximum((qi - syi) / (3 * G + mat.hardening_slope(epi)), 0.0)
            for _ in range(3):                                           # Newton on q - 3G de = sy(ep + de)
                s_new = mat.flow_stress(epi + de, np.maximum(de / dt, mat.rate0), Ti)
                fres = qi - 3 * G * de - s_new
                de = np.maximum(de + fres / (3 * G + mat.hardening_slope(epi + de)), 0.0)
            s_new = mat.flow_stress(epi + de, np.maximum(de / dt, mat.rate0), Ti)
            scale = s_new / np.maximum(qi, 1e-30)
            dvx[yl] *= scale; dvy[yl] *= scale; dvz[yl] *= scale; sxy[yl] *= scale
            dep[yl] = de
            T[yl] = np.minimum(T[yl] + s.taylor_quinney * s_new * de / (rho * mat.cp), mat.T_melt)
            W_plastic += float((s_new * de * det[yl]).sum()) * s.width
        ep += dep
        rate = dep / dt
        sxx, syy, szz = dvx + p, dvy + p, dvz + p
        # separation on the cut line (element average plastic strain)
        sep = alive & sac & (ep.mean(1) >= s.separation_strain)
        if sep.any():
            alive &= ~sep
            act_nodes = node_active()
        dead = ~alive
        sxx[dead] = syy[dead] = sxy[dead] = szz[dead] = 0.0
        # bulk viscosity on the element volumetric rate (compression only)
        le = np.sqrt(np.abs(A))
        cv = np.where(trbar < 0, rho * ms * le * (0.06 * (c_wave / math.sqrt(ms)) * -trbar
                                                  + 1.2 * le * trbar * trbar), 0.0)
        # nodal forces: f_a = - sum_gp Bbar_a^T sigma detJ
        Sxx = (sxx - cv[:, None]) * det; Syy = (syy - cv[:, None]) * det; Sxy = sxy * det
        cbx = 0.5 * (bbx[:, None, :] - bx); cby = 0.5 * (bby[:, None, :] - by)
        fe_x = -((Sxx[:, :, None] * (bx + cbx) + Syy[:, :, None] * cbx + Sxy[:, :, None] * by).sum(1))
        fe_y = -((Syy[:, :, None] * (by + cby) + Sxx[:, :, None] * cby + Sxy[:, :, None] * bx).sum(1))
        fe_x[dead] = 0.0; fe_y[dead] = 0.0
        f = np.zeros_like(x)
        np.add.at(f[:, 0], ce.ravel(), fe_x.ravel())
        np.add.at(f[:, 1], ce.ravel(), fe_y.ravel())
        # --- explicit update
        acc = np.where(mass[:, None] > 0, f / np.maximum(mass, 1e-30)[:, None], 0.0)
        v_new = v + dt * acc
        v_new[~act_nodes] = 0.0
        v_new[fix_x, 0] = 0.0
        v_new[fix_y, 1] = 0.0
        x_new = x + dt * v_new
        # --- contact with the rigid tool (tool position at t + dt)
        shift1 = V_tool * (t + dt)
        lo, hi = pmin0 + shift1 - 2 * h, pmax0 + shift1 + 2 * h
        cand = np.nonzero(act_nodes & (x_new[:, 0] > lo[0]) & (x_new[:, 0] < hi[0]) &
                          (x_new[:, 1] > lo[1]) & (x_new[:, 1] < hi[1]))[0]
        Fx = Fy = 0.0
        if len(cand):
            pts = x_new[cand]
            d = ((pts[:, None, :] - (e_p0 + shift1)[None, :, :]) * e_n[None, :, :]).sum(-1)   # signed distances
            inside = (d < 0).all(axis=1)
            if inside.any():
                idx = cand[inside]
                di = d[inside]
                k = np.argmax(di, axis=1)                    # nearest face = least negative distance
                pen = -di[np.arange(len(idx)), k]
                nrm = e_n[k]
                x_corr = x_new[idx] + pen[:, None] * nrm     # back onto the tool surface
                # kinematic constraint: the node may not approach the tool; its approach velocity is removed
                # (no outward velocity is added, so nodes do not bounce off the rake face)
                vn = ((v_new[idx] - V_tool) * nrm).sum(1)
                dv_n = np.maximum(-vn, 0.0)[:, None] * nrm
                vr = v_new[idx] + dv_n - V_tool
                vt = vr - (vr * nrm).sum(1)[:, None] * nrm
                vt_mag = np.linalg.norm(vt, axis=1)
                lim = s.mu * np.linalg.norm(dv_n, axis=1)
                fac = np.where(vt_mag > 1e-30, np.minimum(1.0, lim / np.maximum(vt_mag, 1e-30)), 0.0)
                dv_t = -vt * fac[:, None]
                dv = dv_n + dv_t
                mi = mass[idx]
                x_new[idx] = x_corr + dt * dv_t
                v_new[idx] = v_new[idx] + dv
                # force on the tool = - momentum change of the workpiece nodes / dt (per metre of width)
                Ftool = -(mi[:, None] * dv).sum(0) / dt
                Fx, Fy = float(Ftool[0]), float(Ftool[1])
                W_fric += float((mi * np.linalg.norm(dv_t, axis=1) * vt_mag).sum()) * s.width
        v, x = v_new, x_new
        v[fix_x, 0] = 0.0
        v[fix_y, 1] = 0.0
        # energies and history (forces for the given width)
        Fc = Fx * s.width          # cutting force on the tool: +x, against its motion (it moves -x)
        Ft = Fy * s.width          # thrust force on the tool: +y, pushing it away from the workpiece
        W_ext += Fc * s.speed * dt
        if step % 10 == 0 or step == n_steps:
            KE = 0.5 * float((mass[act_nodes] * (v[act_nodes] ** 2).sum(1)).sum()) * s.width
            hist["t"].append(t); hist["x_tool"].append(float(tool_x0 + shift1[0]))
            hist["Fc"].append(Fc); hist["Ft"].append(Ft); hist["KE"].append(KE)
            hist["IE"].append(W_plastic); hist["W_ext"].append(W_ext)
        if step % frame_every == 0 or step == n_steps:
            vm = vm_of(sxx, syy, sxy, szz).mean(1)
            frames.append({"t": t, "x": x.astype(np.float32).copy(), "alive": alive.copy(),
                           "vm": vm.astype(np.float32), "ep": ep.mean(1).astype(np.float32),
                           "T": T.mean(1).astype(np.float32), "tool": (poly0 + shift1).astype(np.float32)})
        if progress and time.time() - last_report > 0.5:
            last_report = time.time()
            progress(step / max(n_steps, 1), f"cutting: tool travel {-shift1[0] * 1e3:.3f} mm")
        if cancelled is not None and cancelled():
            status = "cancelled"
            break
        if not np.isfinite(x).all() or np.abs(v).max() > 200 * max(s.speed, 1.0):
            status = "unstable"
            break

    out = {"nodes0": nodes0, "elems": elems, "sacrificial": sac, "frames": frames,
           "hist": {k: np.asarray(vv) for k, vv in hist.items()}, "h": h, "dt": dt, "steps": step,
           "mass_scaling": ms, "status": status, "runtime_s": time.time() - t_start,
           "deleted_separation": int((~alive & sac).sum()), "deleted_distorted": int(deleted_distorted),
           "W_plastic_J": W_plastic, "W_ext_J": W_ext, "W_friction_J": W_fric, "setup": s, "material": mat,
           "added_mass_fraction": float((mass.sum() / ms - mass_physical) / mass_physical) if ms > 0 else 0.0,
           "mass_scaled_elements": int((elem_sms > 1).sum()),
           "W_elastic_J": _elastic_energy(sxx, syy, sxy, szz, det, alive, G, K) * s.width,
           "final": {"ep": ep.mean(1), "T": T.mean(1), "alive": alive, "x": x,
                     "vm": vm_of(sxx, syy, sxy, szz).mean(1)}}
    out["summary"] = summarise(out)
    return out


def _reliability(r: dict, ke_ratio: float) -> dict:
    """Checks of this run. The verdict is never better than 'indicative' (see SENSITIVITY_NOTE)."""
    issues = []
    n_el = len(r["elems"])
    if r["deleted_distorted"] > 0.01 * n_el:
        issues.append(f"{r['deleted_distorted']} elements were removed as crushed or inverted (more than 1 % of the "
                      "mesh): the chip lost material, forces are likely low")
    if r.get("added_mass_fraction", 0) >= 0.049:
        issues.append("the added-mass limit (5 %) was reached in the crushed layer")
    share = r["W_plastic_J"] / r["W_ext_J"] if r["W_ext_J"] > 0 else 0.0
    fshare = r.get("W_friction_J", 0.0) / r["W_ext_J"] if r["W_ext_J"] > 0 else 0.0
    if share + fshare < 0.4:
        issues.append(f"only {100 * (share + fshare):.0f} % of the tool's work shows up as plastic and friction work")
    if ke_ratio == ke_ratio and ke_ratio > 0.05:
        issues.append(f"kinetic energy is {100 * ke_ratio:.0f} % of the plastic work (not quasi-static)")
    if r["status"] != "finished":
        issues.append(f"the run ended early ({r['status']})")
    return {"verdict": "indicative" if not issues else "questionable", "issues": issues}


def _elastic_energy(sxx, syy, sxy, szz, det, alive, G, K) -> float:
    p = (sxx + syy + szz) / 3.0
    j2 = ((sxx - p) ** 2 + (syy - p) ** 2 + (szz - p) ** 2) / 2.0 + sxy ** 2
    u = (j2 / (2 * G) + p * p / (2 * K)) * det
    return float(u[alive].sum())


# ------------------------------------------------------------------------------------------------ results

def summarise(r: dict) -> dict:
    s: CutSetup = r["setup"]
    mat: JCMaterial = r["material"]
    hist = r["hist"]
    xt = hist["x_tool"] - (s.length + 0.2 * s.depth)          # travel from the start (negative = into the part)
    travel = -xt
    # steady cutting: from 40 % to 90 % of the travel (after the entry transient, before the end of the window);
    # medians, so a few contact spikes do not move the result; the scatter is the spread in that window
    tmax = float(travel.max()) if len(travel) else 0.0
    steady = (travel > max(0.4 * tmax, 4 * s.depth)) & (travel < 0.9 * tmax)
    if steady.sum() < 5:
        steady = travel > 0.5 * tmax
    Fc = float(np.median(hist["Fc"][steady])) if steady.any() else float("nan")
    Ft = float(np.median(hist["Ft"][steady])) if steady.any() else float("nan")
    Fc_sd = float(np.subtract(*np.percentile(hist["Fc"][steady], [84, 16])) / 2) if steady.any() else float("nan")
    fin = r["final"]
    nodes0, elems = r["nodes0"], r["elems"]
    c0 = nodes0[elems].mean(1)
    yc = s.height - s.depth
    x_tool = float(hist["x_tool"][-1])
    # affected layer below the machined surface, behind the tool (already cut, away from the edge)
    # the machined surface already passed by the tool, away from the start (entry transient) and the tool edge
    x_from = x_tool + max(1.5 * s.depth, 4 * s.edge_radius)
    x_to = s.length + 0.2 * s.depth - max(1.0 * s.depth, 0.25 * (s.length - x_tool))
    behind = (c0[:, 0] > x_from) & (c0[:, 0] < max(x_to, x_from + s.depth)) & (c0[:, 1] < yc) & fin["alive"]
    plast = behind & (fin["ep"] > 0.002)                 # 0.2 % plastic strain: the usual onset of yield
    depth_aff = float((yc - c0[plast, 1].min()) * 1e3) if plast.any() else 0.0
    ep_surface = float(fin["ep"][behind].max()) if behind.any() else 0.0
    # peak stress in the workpiece below the cut line, over the whole run
    below = c0[:, 1] < yc - 0.25 * r["h"]
    vm_below = max((float(f["vm"][f["alive"] & below].max()) for f in r["frames"] if (f["alive"] & below).any()),
                   default=0.0)
    # chip thickness: chip elements (above the cut line) that have flowed above the original surface
    chip = fin["alive"] & (c0[:, 1] > yc)
    xe = fin["x"][elems].mean(1)
    a = math.radians(s.rake_deg)
    tip = np.array([x_tool, yc])
    up = np.array([math.sin(a), math.cos(a)])
    n_out = np.array([-math.cos(a), math.sin(a)])
    rel = xe - tip
    along = rel @ up
    off = rel @ n_out
    band = chip & (along > 1.5 * s.depth) & (along < 5 * s.depth) & (off > -0.5 * s.depth)
    t_c = float(off[band].max() * 1e3) if band.any() else float("nan")
    ratio = (s.depth * 1e3) / t_c if t_c == t_c and t_c > 0 else float("nan")
    phi = math.degrees(math.atan(ratio * math.cos(a) / (1 - ratio * math.sin(a)))) if ratio == ratio else float("nan")
    KE_ratio = float(np.max(hist["KE"][steady]) / max(np.max(hist["IE"]), 1e-30)) if steady.any() else float("nan")
    return {
        "cutting_force_N": Fc, "thrust_force_N": Ft, "cutting_force_scatter_N": Fc_sd,
        "specific_cutting_energy_N_mm2": Fc / (s.width * s.depth) / 1e6 if Fc == Fc else float("nan"),
        "chip_thickness_mm": t_c, "chip_ratio": ratio, "shear_angle_deg": phi,
        "max_plastic_strain": max((float(f["ep"][f["alive"]].max()) for f in r["frames"] if f["alive"].any()),
                                  default=0.0),
        "max_temperature_C": max((float(f["T"][f["alive"]].max()) for f in r["frames"] if f["alive"].any()),
                                 default=s.T0),
        "max_von_mises_MPa": float(np.max([f["vm"][f["alive"]].max() for f in r["frames"] if f["alive"].any()]) / 1e6),
        "plastic_layer_depth_mm": depth_aff,
        "max_plastic_strain_machined_surface": ep_surface,
        "max_von_mises_below_cut_MPa": vm_below / 1e6,
        "tool_travel_mm": float(travel.max() * 1e3),
        "kinetic_to_plastic_energy": KE_ratio,
        "plastic_work_share": float(r["W_plastic_J"] / r["W_ext_J"]) if r["W_ext_J"] > 0 else float("nan"),
        "friction_work_share": float(r["W_friction_J"] / r["W_ext_J"]) if r["W_ext_J"] > 0 else float("nan"),
        "elastic_energy_share": float(r["W_elastic_J"] / r["W_ext_J"]) if r["W_ext_J"] > 0 else float("nan"),
        "mass_scaled_elements": r["mass_scaled_elements"], "added_mass_fraction": r["added_mass_fraction"],
        "elements": int(len(elems)), "element_size_um": r["h"] * 1e6, "time_step_s": r["dt"],
        "quality": s.quality,
        "steps": int(r["steps"]), "mass_scaling": r["mass_scaling"], "runtime_s": r["runtime_s"],
        "deleted_on_cut_line": r["deleted_separation"], "deleted_distorted": r["deleted_distorted"],
        "status": r["status"],
        "reliability": _reliability(r, KE_ratio),
        "limitations": [
            "2-D plane strain: no side flow or burrs; the force is per unit width times the given width",
            "adiabatic: no heat conduction into the tool or the workpiece (temperatures are upper bounds "
            "in the shear zone)",
            "rigid tool, no wear; Coulomb friction on the whole contact",
            f"the chip separates on a predefined cut line (sacrificial row, separation at plastic strain "
            f"{s.separation_strain:g})",
            "no chip self-contact or curl onto the workpiece; no residual stress after unloading",
            f"material: {mat.name} - {mat.source}",
            f"mass scaling x{r['mass_scaling']:.3g} (kinetic/plastic energy ratio {KE_ratio:.3f})",
            "RESULT IS " + SENSITIVITY_NOTE,
        ],
    }
