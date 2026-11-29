"""Quasi-static grasp models.

Scooping (Babin & Gosselin 2018; Begey, Yigit & Gosselin, IFAC PapersOnLine 59-18 (2025) 67-72, Eq. 1-2)
------------------------------------------------------------------------------------------------------
A flat object (mass m, height h, length l) rests with its far lower corner on a hard surface; the thumb is pushed
under its near end at the angle of attack alpha; the object is tilted by phi. The finger (roller) presses on the top
face at distance l_c from the thumb end with the normal force f_c and, if the surface is active, a tangential force
f_r (paper sign: negative pulls the object onto the thumb, into the gripper). The object-surface contact is
frictionless (r_x = 0, the worst case); the thumb contact slides at the limit (mu_t f_t along the thumb).

The statics give the friction force the roller contact must supply, f_f = a_s f_c + b_s + f_r (Eq. 1), and the
grasp holds while |f_f| <= mu_f f_c (friction cone at the roller). With f_f = mu_f f_c: f_c,min = (b_s + f_r) /
(mu_f - a_s) (Eq. 2).

``scoop_fbd`` solves the same free-body diagram numerically (thumb force f_t and surface reaction r_y as well), so
the closed form is checked every time and the contact forces that must stay compressive are reported.

Pinch-lift
----------
Two opposing pads with friction mu hold an object of weight m g lifted with acceleration a: the grip force must be
N >= SF m (g + a) / (n_contacts mu).
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

G = 9.81


@dataclass
class ScoopCase:
    m: float          # kg
    h: float          # m
    l: float          # m
    lc: float         # m, roller contact measured from the thumb end of the object
    alpha: float      # rad, angle of attack of the thumb
    phi: float = 0.0  # rad, tilt of the object
    mu_t: float = 0.4  # thumb-object static friction
    mu_f: float = 0.8  # roller-object static friction

    def to_dict(self) -> dict:
        d = asdict(self)
        d["alpha_deg"], d["phi_deg"] = math.degrees(self.alpha), math.degrees(self.phi)
        return d


def coefficients(c: ScoopCase, g: float = G) -> tuple:
    """a_s and b_s of Eq. 1 (closed form as printed in the paper)."""
    s, co = math.sin, math.cos
    a, p, mt = c.alpha, c.phi, c.mu_t
    den = c.h * (s(a) + mt * co(a)) - co(p) * c.l * (co(a - p) - mt * s(a - p))
    if abs(den) < 1e-12:
        raise ValueError("the scooping statics are singular for this geometry (denominator of Eq. 1 is zero)")
    a_s = ((c.lc - c.l) * (s(a) + mt * co(a)) + s(p) * c.l * (co(a - p) - mt * s(a - p))) / den
    b_s = 0.5 * c.m * g * (s(a) + mt * co(a)) * (c.h * s(p) - c.l * co(p)) / den
    return a_s, b_s


def _cross(r, f) -> float:
    return float(r[0] * f[1] - r[1] * f[0])


def scoop_fbd(c: ScoopCase, fc: float, fr: float, g: float = G, mu_s: float = 0.0) -> dict:
    """Solve the free-body diagram: object frame origin at the far lower corner (on the surface), u along the
    object towards the thumb, v up through it. Returns the roller friction f_f (paper sign), the thumb normal force
    f_t and the surface reaction r_y. ``mu_s``: friction at the far corner opposing a slide towards the thumb
    (r_x = -mu_s r_y; the paper's model is mu_s = 0)."""
    a, p = c.alpha, c.phi
    u = np.array([math.cos(p), math.sin(p)])
    v = np.array([-math.sin(p), math.cos(p)])
    Gc = 0.5 * c.l * u + 0.5 * c.h * v
    W = np.array([0.0, -c.m * g])
    R = (c.l - c.lc) * u + c.h * v                    # roller contact on the top face
    T = c.l * u                                       # thumb under the near lower corner
    nt = np.array([-math.sin(a), math.cos(a)])        # thumb surface normal (pushes the object up and back)
    tt = -np.array([math.cos(a), math.sin(a)])        # thumb friction at the limit
    ftd = nt + c.mu_t * tt
    nc = -v                                           # roller presses on the top face
    tf = u                                            # friction f_f at the roller (paper sign)
    tr = -u                                           # roller drive force f_r (paper sign: negative pulls in)
    rd = np.array([-mu_s, 1.0])                       # surface reaction direction at the far corner (origin)
    A = np.array([[ftd[0], tf[0], rd[0]], [ftd[1], tf[1], rd[1]], [_cross(T, ftd), _cross(R, tf), 0.0]])
    ext = W + fc * nc + fr * tr
    b = -np.array([ext[0], ext[1], _cross(Gc, W) + _cross(R, fc * nc + fr * tr)])
    ft, ff, ry = np.linalg.solve(A, b)
    return {"ff": float(ff), "ft": float(ft), "ry": float(ry)}


def fbd_coefficients(c: ScoopCase, mu_s: float = 0.0, g: float = G) -> tuple:
    """a_s, b_s from the free-body solver (equal to Eq. 1 for mu_s = 0)."""
    f0 = scoop_fbd(c, 0.0, 0.0, g, mu_s)["ff"]
    return scoop_fbd(c, 1.0, 0.0, g, mu_s)["ff"] - f0, f0


def feasible_fc(a_s: float, b_s: float, fr: float, mu_f: float, fc_max: float = math.inf) -> tuple:
    """Interval [lo, hi] of roller normal force for which |a_s fc + b_s + fr| <= mu_f fc (fc >= 0); None when no
    force works."""
    lo, hi = 0.0, fc_max
    for k, cst in (((mu_f - a_s), (b_s + fr)), ((mu_f + a_s), -(b_s + fr))):   # k fc >= cst
        if abs(k) < 1e-15:
            if cst > 0:
                return None
        elif k > 0:
            lo = max(lo, cst / k)
        else:
            hi = min(hi, cst / k)
    return (lo, hi) if lo <= hi else None


def scoop(c: ScoopCase, fr_values=(0.0,), g: float = G) -> dict:
    a_s, b_s = coefficients(c, g)
    chk = scoop_fbd(c, 1.0, 0.0, g)["ff"] - scoop_fbd(c, 0.0, 0.0, g)["ff"]
    rows = []
    for fr in fr_values:
        rng = feasible_fc(a_s, b_s, fr, c.mu_f)
        fmin = (b_s + fr) / (c.mu_f - a_s) if c.mu_f != a_s else math.inf
        row = {"fr_N": fr, "fc_min_N": None, "fc_max_N": None, "feasible": rng is not None, "eq2_N": fmin}
        if rng is not None:
            row["fc_min_N"], row["fc_max_N"] = rng[0], (None if math.isinf(rng[1]) else rng[1])
            at = scoop_fbd(c, max(rng[0], 1e-9), fr, g)
            row["thumb_force_N"], row["surface_reaction_N"] = at["ft"], at["ry"]
            row["contacts_compressive"] = at["ft"] >= 0 and at["ry"] >= -1e-9
        rows.append(row)
    base = rows[0]["fc_min_N"] if rows and rows[0]["fc_min_N"] is not None else None
    for r in rows:
        r["reduction_vs_passive"] = (1 - r["fc_min_N"] / base) if (base and r["fc_min_N"] is not None) else None
    return {"case": c.to_dict(), "a_s": a_s, "b_s": b_s, "fbd_check": abs(chk - a_s), "rows": rows,
            "model": "quasi-static scooping, Eq. 1-2 of Begey, Yigit & Gosselin (2025); frictionless surface "
                     "(r_x = 0, worst case); thumb contact at the friction limit"}


def pull_window(c: ScoopCase, t_max: float, g: float = G, mu_s: float = 0.0) -> dict:
    """Finger forces for which a roller driven at a speed pulls the object in, with the thumb still.

    While the object slides onto the thumb (thumb friction at its limit, as in Eq. 1) the roller must supply the
    tangential force a_s f_c + b_s through its contact, so it needs (1) friction: mu_f f_c > a_s f_c + b_s and
    (2) drive force: t_max > a_s f_c + b_s, with t_max = roller torque / radius. Both together give a window.
    ``mu_s``: friction under the far end (an object on a pile), which the object must also overcome."""
    a_s, b_s = fbd_coefficients(c, mu_s, g)
    lo = b_s / (c.mu_f - a_s) if c.mu_f > a_s else math.inf
    hi = (t_max - b_s) / a_s if a_s > 0 else (math.inf if t_max > b_s else -math.inf)
    return {"fc_low_N": max(lo, 0.0), "fc_high_N": hi, "possible": lo < hi, "roller_force_N": t_max,
            "a_s": a_s, "b_s": b_s, "mu_s": mu_s}


def sweep(c: ScoopCase, name: str, values, fr_values=(0.0,), g: float = G) -> dict:
    """f_c,min against one parameter (alpha/phi in degrees, lc/h/l in metres, mu_t, mu_f, m)."""
    out = {fr: [] for fr in fr_values}
    for v in values:
        kw = asdict(c)
        kw[name] = math.radians(v) if name in ("alpha", "phi") else v
        cc = ScoopCase(**kw)
        try:
            a_s, b_s = coefficients(cc, g)
        except ValueError:
            for fr in fr_values:
                out[fr].append(float("nan"))
            continue
        for fr in fr_values:
            rng = feasible_fc(a_s, b_s, fr, cc.mu_f)
            out[fr].append(rng[0] if rng else float("nan"))
    return {"param": name, "values": list(values), "fc_min": out}


def pinch(m: float, mu: float, accel: float = 0.0, safety: float = 1.0, contacts: int = 2, g: float = G) -> dict:
    """Grip force for a friction (pinch) grasp holding the object against gravity and a vertical acceleration."""
    need = safety * m * (g + accel) / (contacts * mu)
    return {"grip_force_N": need, "weight_N": m * g, "model": f"N >= SF m (g + a) / ({contacts} mu)",
            "mu": mu, "accel": accel, "safety": safety}
