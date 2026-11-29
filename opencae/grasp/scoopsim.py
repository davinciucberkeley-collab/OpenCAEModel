"""Scooping with an active roller, simulated: a rigid-body contact simulation (MuJoCo) of the situation of the
statics model, so its prediction can be checked and the pulling-in seen.

Scene (x along the object towards the thumb, z up, y across):
* hard surface z = 0 (friction ``mu_s``; 0 is the statics model's worst case);
* the object, a box l x w x h of mass m, free in the plane (x, z, rotation about y); its far lower corner on the
  surface, its near lower corner on the thumb, tilted by phi;
* the thumb, fixed, its top face through the near lower corner at the angle of attack alpha;
* the roller, a cylinder (capsule) of radius r on a slide normal to the object's top face, pressed with the force
  f_c (gravity compensated, so f_c is the contact force), at l_c from the thumb end; it is either locked (a worm
  drive that cannot be back-driven, f_r = 0) or driven with the torque that gives the tangential force f_r
  (paper sign: negative pulls the object in), or driven at a speed.

Contact pairs carry exactly the given friction coefficients (object-thumb mu_t, object-roller mu_f, object-surface
mu_s). MuJoCo contacts are soft (a little penetration and creep), elliptic cones, noslip iterations on.

Outcome measured: how far the object moves along the thumb (in: positive) during the hold, and whether the roller
slips on the object.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class SimCase:
    m: float
    h: float
    l: float
    w: float
    lc: float
    alpha: float
    phi: float
    mu_t: float
    mu_f: float
    mu_s: float = 0.0
    roller_r: float = 0.009
    pile: int = 1                 # objects stacked (the top one is grasped)
    mu_oo: float = 0.3            # object-object friction in a pile
    mu_pile_surface: float = 0.4  # friction of the lowest object of a pile with the surface


def _xml(c: SimCase, mode: str, fc: float, fr: float, speed: float, torque_limit: float) -> str:
    a, p = c.alpha, c.phi
    base_z = (c.pile - 1) * c.h
    # top object: rotate by -phi about y (MuJoCo +y rotation turns x towards -z) so that the near end rises
    u = np.array([math.cos(p), 0.0, math.sin(p)])
    v = np.array([-math.sin(p), 0.0, math.cos(p)])
    O = np.array([0.0, 0.0, base_z])
    centre = O + 0.5 * c.l * u + 0.5 * c.h * v
    near = O + c.l * u
    # thumb: a slab whose top face contains the near corner, rising towards +x at alpha
    tu = np.array([math.cos(a), 0.0, math.sin(a)])
    tn = np.array([-math.sin(a), 0.0, math.cos(a)])
    th, tl = 0.004, 0.06
    tcen = near + tu * (0.5 * tl - 0.002) - tn * 0.5 * th
    rc = O + (c.l - c.lc) * u + c.h * v + v * (c.roller_r + 1e-4)
    qo = f"{math.cos(-p / 2)} 0 {math.sin(-p / 2)} 0"
    qt = f"{math.cos(-a / 2)} 0 {math.sin(-a / 2)} 0"
    rot = "" if mode == "locked" else ('<joint name="spin" type="hinge" axis="0 1 0" damping="1e-5" limited="true" '
                                       'range="-1e9 1e-9"/>')
    act = ""
    if mode == "torque":
        act = f'<motor name="drive" joint="spin" gear="1" ctrllimited="true" ctrlrange="-100 100"/>'
    elif mode == "speed":
        # gain: the torque limit is reached at 20 % speed error (a stiff speed loop that does not ring)
        w_t = max(abs(speed) / c.roller_r, 1e-3)
        act = (f'<velocity name="drive" joint="spin" kv="{max(torque_limit, 1e-4) / (0.2 * w_t):.6g}" forcelimited="true" '
               f'forcerange="{-torque_limit} {torque_limit}"/>')
    lower = ""
    pairs = (f'<pair geom1="obj" geom2="thumb" friction="{c.mu_t} {c.mu_t} 0.005 1e-4 1e-4"/>'
             f'<pair geom1="obj" geom2="roller" friction="{c.mu_f} {c.mu_f} 0.005 1e-4 1e-4"/>')
    if c.pile == 1:
        pairs += f'<pair geom1="obj" geom2="floor" friction="{max(c.mu_s, 1e-6)} {max(c.mu_s, 1e-6)} 0.005 1e-4 1e-4"/>'
    else:
        for k in range(c.pile - 1):
            zc = (k + 0.5) * c.h
            lower += (f'<body name="low{k}" pos="{0.5 * c.l} 0 {zc}"><joint type="slide" axis="1 0 0"/>'
                      f'<joint type="slide" axis="0 0 1"/><joint type="hinge" axis="0 1 0"/>'
                      f'<geom name="low{k}" type="box" size="{c.l / 2} {c.w / 2} {c.h / 2}" mass="{c.m}" '
                      f'contype="0" conaffinity="0"/></body>')
            below = "floor" if k == 0 else f"low{k - 1}"
            mu = c.mu_pile_surface if k == 0 else c.mu_oo
            pairs += f'<pair geom1="low{k}" geom2="{below}" friction="{mu} {mu} 0.005 1e-4 1e-4"/>'
        top_below = f"low{c.pile - 2}"
        pairs += f'<pair geom1="obj" geom2="{top_below}" friction="{c.mu_oo} {c.mu_oo} 0.005 1e-4 1e-4"/>'
    sv = (-v).tolist()
    return f"""<mujoco>
<option timestep="1e-4" gravity="0 0 -9.81" cone="elliptic" impratio="10" noslip_iterations="20"
        integrator="implicitfast"/>
<default><geom solref="0.002 1" solimp="0.95 0.99 0.0005"/></default>
<worldbody>
  <geom name="floor" type="plane" size="1 1 0.1" contype="0" conaffinity="0"/>
  <body name="thumb" mocap="true" pos="{tcen[0]} 0 {tcen[2]}" quat="{qt}">
    <geom name="thumb" type="box" size="{tl / 2} {c.w} {th / 2}" contype="0" conaffinity="0"/>
  </body>
  {lower}
  <body name="obj" pos="{centre[0]} 0 {centre[2]}" quat="{qo}">
    <joint name="ox" type="slide" axis="1 0 0"/><joint name="oz" type="slide" axis="0 0 1"/>
    <joint name="oth" type="hinge" axis="0 1 0"/>
    <geom name="obj" type="box" size="{c.l / 2} {c.w / 2} {c.h / 2}" mass="{c.m}" contype="0" conaffinity="0"/>
  </body>
  <body name="mount" pos="{rc[0]} 0 {rc[2]}" gravcomp="1">
    <joint name="press" type="slide" axis="{sv[0]} 0 {sv[2]}" damping="0.5"/>
    <geom type="sphere" size="0.001" mass="0.01" contype="0" conaffinity="0"/>
    <body name="roller" gravcomp="1">{rot}
      <geom name="roller" type="capsule" fromto="0 {-c.w * 0.3} 0 0 {c.w * 0.3} 0" size="{c.roller_r}" mass="0.02"
            contype="0" conaffinity="0"/>
    </body>
  </body>
</worldbody>
<contact>{pairs}</contact>
<actuator><motor name="fc" joint="press" gear="1" ctrllimited="false"/>{act}</actuator>
</mujoco>"""


def simulate(c: SimCase, fc: float, mode: str = "insert", fr: float = 0.0, speed: float = 0.0,
             torque_limit: float = 0.0, t_settle: float = 0.15, t_hold: float = 0.6, frames: int = 0,
             insert_speed: float = 0.01, worm: bool = True) -> dict:
    """mode:
    insert  the roller is locked and the thumb slides in under the object at ``insert_speed`` (m/s, along the
            surface): the passive scoop of the statics model (f_r = 0, thumb contact sliding);
    torque  the thumb is still and the roller applies the tangential force f_r (paper sign, negative pulls in);
    speed   the thumb is still and the roller turns at the surface speed ``speed`` (m/s, positive pulls in),
            torque limited to ``torque_limit`` (N m).
    ``worm``: the roller can turn only in the pulling direction (a worm drive that cannot be back-driven, as in the
    paper's gripper); without it a driven roller can also be turned backwards by the object.
    Returned ``moved_in``: travel, towards the thumb, of the object's material point that was under the roller when
    the hold started (the length of object that has passed the roller; negative: pushed out)."""
    import mujoco
    if mode not in ("insert", "torque", "speed"):
        raise ValueError(f"unknown mode {mode}")
    xml = _xml(c, "locked" if mode == "insert" else mode, fc, fr, speed, torque_limit)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    jid = {n: m.joint(n).qposadr[0] for n in ("ox", "oz", "oth")}
    u = np.array([math.cos(c.phi), math.sin(c.phi)])
    a_fc = m.actuator("fc").id
    a_dr = m.actuator("drive").id if mode in ("torque", "speed") else None
    n_settle = int(t_settle / m.opt.timestep)
    n_hold = int(t_hold / m.opt.timestep)
    hist = {"t": [], "s": [], "slip": [], "fn": [], "ft": []}
    pile_disp = []
    frames_out = []
    spin = m.joint("spin").dofadr[0] if mode in ("torque", "speed") else None
    spin_j = m.joint("spin").id if spin is not None else None
    spin_q = m.joint("spin").qposadr[0] if spin is not None else None
    if spin_j is not None and not worm:
        m.jnt_limited[spin_j] = 0
    thumb0 = d.mocap_pos[0].copy()
    q_stop = 1e-9
    obj_body = m.body("obj").id
    rol_geom = m.geom("roller").id
    obj_geom = m.geom("obj").id
    every = max(1, (n_settle + n_hold) // frames) if frames else 0
    low0 = None
    for k in range(n_settle + n_hold):
        ramp = min(1.0, k / max(1, n_settle * 0.6))
        d.ctrl[a_fc] = fc * ramp
        if spin_j is not None and worm:
            # one way: the roller may only turn towards pulling in (negative angle); the stop follows the furthest
            # angle reached, so soft-limit creep cannot ratchet it backwards
            q_stop = min(q_stop, float(d.qpos[spin_q]))
            m.jnt_range[spin_j, 1] = q_stop
        if a_dr is not None and k >= n_settle:
            if mode == "torque":
                d.ctrl[a_dr] = fr * c.roller_r * min(1.0, (k - n_settle) / (0.05 / m.opt.timestep))
            else:   # speed profile with a 0.1 s acceleration ramp (a drive in profile-velocity mode)
                d.ctrl[a_dr] = -speed / c.roller_r * min(1.0, (k - n_settle) * m.opt.timestep / 0.1)
        if mode == "insert" and k >= n_settle:
            d.mocap_pos[0] = thumb0 + np.array([-insert_speed * (k - n_settle) * m.opt.timestep, 0.0, 0.0])
        mujoco.mj_step(m, d)
        if k == n_settle:
            # the object's material point under the roller: its travel along the object is what passes the roller
            Ro = d.xmat[obj_body].reshape(3, 3).copy()
            p_c = d.xpos[m.body("roller").id] - np.array([-math.sin(c.phi), 0.0, math.cos(c.phi)]) * c.roller_r
            p_loc = Ro.T @ (p_c - d.xpos[obj_body])
            p0 = p_c.copy()
            if c.pile > 1:
                low0 = np.array([d.xpos[m.body(f"low{i}").id].copy() for i in range(c.pile - 1)])
        if k >= n_settle and (k - n_settle) % 20 == 0:
            p_now = d.xpos[obj_body] + d.xmat[obj_body].reshape(3, 3) @ p_loc
            s = float((p_now - p0)[[0, 2]] @ u)
            # roller contact force and slip
            fn = ft = 0.0
            for i in range(d.ncon):
                con = d.contact[i]
                if {con.geom1, con.geom2} == {rol_geom, obj_geom}:
                    f6 = np.zeros(6)
                    mujoco.mj_contactForce(m, d, i, f6)
                    fn += f6[0]
                    ft += math.hypot(f6[1], f6[2])
            surf = -d.qvel[spin] * c.roller_r if spin is not None else 0.0   # roller surface speed towards +u
            hist["t"].append(d.time)
            hist["s"].append(s)
            hist["slip"].append(surf)
            hist["fn"].append(fn)
            hist["ft"].append(ft)
        if every and k % every == 0:
            frames_out.append({"t": d.time, "obj": [d.xpos[obj_body][0], d.xpos[obj_body][2],
                                                    float(d.qpos[jid["oth"]])],
                               "roller": [d.xpos[m.body("roller").id][0], d.xpos[m.body("roller").id][2]],
                               "low": [[d.xpos[m.body(f"low{i}").id][0], d.xpos[m.body(f"low{i}").id][2]]
                                       for i in range(c.pile - 1)]})
        if not np.all(np.isfinite(d.qpos)):
            return {"ok": False, "error": "simulation became unstable"}
    if c.pile > 1:
        low1 = np.array([d.xpos[m.body(f"low{i}").id] for i in range(c.pile - 1)])
        pile_disp = np.linalg.norm((low1 - low0)[:, [0, 2]], axis=1).tolist()
    s = np.array(hist["s"])
    surf = np.array(hist["slip"])
    # slip at the roller: roller surface speed minus the speed of the object's material passing under it
    slip = (surf - np.gradient(s, hist["t"])) if len(s) > 2 else surf
    hist["slip"] = slip.tolist()
    roller_travel = float(np.trapezoid(surf, hist["t"])) if len(s) > 2 else 0.0
    return {"roller_travel": roller_travel, "ok": True, "fc": fc, "mode": mode, "fr": fr, "speed": speed, "t": hist["t"], "s": s.tolist(),
            "slip": hist["slip"], "fn": hist["fn"], "ft": hist["ft"], "moved_in": float(s[-1]),
            "max_out": float(-s.min()) if len(s) else 0.0, "pile_moved": pile_disp, "frames": frames_out,
            "contact_normal_mean": float(np.mean(hist["fn"][len(hist["fn"]) // 2:])) if hist["fn"] else 0.0}


def held(r: dict, tol: float) -> bool:
    """The object was not pushed out (it stayed under the roller, or moved in)."""
    return r["ok"] and r["moved_in"] > -tol


def threshold(c: SimCase, mode: str = "insert", fr: float = 0.0, lo: float = 0.0, hi: float = 50.0,
              tol_mm: float = 0.5, iters: int = 9) -> dict:
    """Smallest roller force f_c that keeps the object from being pushed out while the thumb slides in (roller
    locked), by bisection."""
    tol = tol_mm * 1e-3
    r_hi = simulate(c, hi, mode, fr)
    if not held(r_hi, tol):
        return {"found": False, "hi": hi, "note": f"not held even at {hi:g} N"}
    r_lo = simulate(c, max(lo, 1e-3), mode, fr)
    if held(r_lo, tol):
        return {"found": True, "fc": lo, "note": "held at the lowest force tried"}
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if held(simulate(c, mid, mode, fr), tol):
            hi = mid
        else:
            lo = mid
    return {"found": True, "fc": 0.5 * (lo + hi), "bracket": [lo, hi]}
