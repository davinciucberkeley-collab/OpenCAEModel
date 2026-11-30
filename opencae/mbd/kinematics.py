"""Kinematic analysis of a stored multibody result: where the moving parts go, how fast, and why the mechanism works.

    tracked_points(project, study, result) -> list[dict]     # what is followed (auto + user points)
    analyse(project, study, result, points=None) -> dict      # paths, speeds, arcs, ranges, ratios, advantage, gaps
    load(directory) -> dict | None                            # the stored analysis (``kinematics.json`` + ``.npz``)

Nothing here simulates: every number is computed from the stored ``mbd.npz`` (body poses, joint coordinates and
rates) and from the project geometry. Units: positions mm, speeds mm/s, accelerations mm/s^2, angles degrees, time s
(the result's own length unit is converted). Frames: the assembly frame; a point is given by its coordinates in the
reference configuration (all joint coordinates zero) and rides on its rigid body.

Method
------
* point position: ``x(t) = R_b(t) (p - com0_b) + c_b(t)`` from the stored body centre of mass and orientation;
* point velocity / acceleration are analytic along the joint chain from the ground (revolute: ``qd a x (x - o)``,
  prismatic: ``qd a``; the acceleration adds ``qdd``, centripetal and Coriolis terms), so they stay correct when the
  stored samples are too sparse to follow the motion (a rotor turning several times per sample);
* radius of curvature ``|v|^3 / |v x a|`` (median over the samples that move); the arc centre is the point's
  position plus that radius along the acceleration component normal to the velocity;
* mechanical advantage by virtual work: with the motor joint moving at unit rate (couplings propagate it), the point
  moves at ``dx/dtheta``; force along the motion per unit motor torque is ``1 / |dx/dtheta|`` (N per N m; a prismatic
  motor gives N per N). It assumes ideal, lossless joints and that all the motor's work is delivered at the point;
* the explanation is built only from the numbers of this report; every number it contains is listed in
  ``explanation_numbers`` with the report field it came from.
"""
from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Optional

import numpy as np

JSON_NAME = "kinematics.json"
NPZ_NAME = "kinematics.npz"
POINTS_NAME = "kinematics_points.json"
FORMAT = "opencae-kinematics"
LENGTH_MM = {"mm": 1.0, "m": 1000.0, "cm": 10.0, "in": 25.4, "ft": 304.8}
MOVE_TOL_MM = 1e-6          # a body moves when its centre travels more than this (mm) ...
MOVE_TOL_RAD = 1e-6         # ... or turns by more than this (rad)
ALIAS_TURN_RAD = 0.35       # more than this turn of a joint between two stored samples: the sampled path is not drawn
STEADY_FRACTION = 0.9       # speed counts as steady when this share of the samples is within 1 % of the peak

BASIS = ("Computed from the stored motion result by forward kinematics (rigid bodies, ideal joints); positions, "
         "velocities and accelerations of the tracked points follow the joint chain, the mechanical advantage is a "
         "virtual-work estimate that assumes lossless joints and ideal couplings.")


# ================================================================================================== small helpers
def _slug(text: str) -> str:
    out = re.sub(r"[^A-Za-z0-9]+", "_", str(text).strip()).strip("_").lower()
    return out or "x"


def _scale(meta: dict) -> float:
    return LENGTH_MM.get(meta.get("units", {}).get("length", "mm"), 1.0)


def _quat_to_R(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0], R[..., 0, 1], R[..., 0, 2] = 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)
    R[..., 1, 0], R[..., 1, 1], R[..., 1, 2] = 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)
    R[..., 2, 0], R[..., 2, 1], R[..., 2, 2] = 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)
    return R


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-15 else np.array([0.0, 0.0, 1.0])


def _py(x):
    """JSON-safe copy (numpy -> python, NaN / inf -> None)."""
    if isinstance(x, dict):
        return {str(k): _py(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_py(v) for v in x]
    if isinstance(x, np.ndarray):
        return _py(x.tolist())
    if isinstance(x, (np.floating, float)):
        return float(x) if math.isfinite(float(x)) else None
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    return x


_trapz = getattr(np, "trapezoid", None) or np.trapz


def _nan_stat(fn, a, default=None):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    return float(fn(a)) if a.size else default


# ================================================================================================== kinematic chain
class _Kin:
    """Joint chains, poses and rates of one stored result, in mm (prismatic coordinates converted)."""

    def __init__(self, result, assembly=None) -> None:
        meta = result.meta
        self.meta, self.res, self.asm = meta, result, assembly
        self.s = _scale(meta)
        self.t = np.asarray(result.t, float)
        self.n = len(self.t)
        self.joints = {j["id"]: j for j in meta["joints"]}
        self.bodies = {b["id"]: b for b in meta["bodies"]}
        self.com0 = {k: np.asarray(b["com0"], float) * self.s for k, b in self.bodies.items()}
        self.pos = {k: np.asarray(result.body_pos[k], float) * self.s for k in self.bodies}
        self.R = {k: _quat_to_R(result.body_quat[k]) for k in self.bodies}
        self.parent_joint = {j["child"]: j for j in meta["joints"]}
        self._A, self._O, self._om = {}, {}, {}
        self.qd, self.qdd, self.q = {}, {}, {}
        for jid, j in self.joints.items():
            f = self.s if j["kind"] == "prismatic" else 1.0
            if j["kind"] == "fixed":
                continue
            self.q[jid] = np.asarray(result.joint_q[jid], float) * f
            self.qd[jid] = np.asarray(result.joint_qd[jid], float) * f
            self.qdd[jid] = np.asarray(result.joint_qdd[jid], float) * f

    # ---- chain -------------------------------------------------------------
    def chain(self, body: str) -> list:
        out, seen = [], set()
        while body in self.parent_joint and body not in seen:
            seen.add(body)
            j = self.parent_joint[body]
            out.append(j)
            body = j["parent"]
        return out[::-1]

    def moving_chain(self, body: str) -> list:
        return [j for j in self.chain(body) if j["kind"] != "fixed"]

    def world(self, body: str, ref) -> np.ndarray:
        """(n, 3) positions of the point ``ref`` (reference configuration, mm) riding on ``body``."""
        return np.einsum("nij,j->ni", self.R[body], np.asarray(ref, float) - self.com0[body]) + self.pos[body]

    def A(self, j: dict) -> np.ndarray:
        """(n, 3) world axis of joint ``j`` (carried by its parent)."""
        if j["id"] not in self._A:
            a = np.asarray(j["axis"], float)
            a = a / np.linalg.norm(a)
            self._A[j["id"]] = np.tile(a, (self.n, 1)) if j["parent"] == "ground" else \
                np.einsum("nij,j->ni", self.R[j["parent"]], a)
        return self._A[j["id"]]

    def O(self, j: dict) -> np.ndarray:  # noqa: E743, N802
        """(n, 3) world origin of joint ``j`` (a point of its parent body), mm."""
        if j["id"] not in self._O:
            o = np.asarray(j["origin"], float) * self.s
            self._O[j["id"]] = np.tile(o, (self.n, 1)) if j["parent"] == "ground" else self.world(j["parent"], o)
        return self._O[j["id"]]

    def omega(self, body: str) -> np.ndarray:
        """(n, 3) angular velocity of ``body`` (rad/s, world)."""
        if body == "ground" or body not in self.parent_joint:
            return np.zeros((self.n, 3))
        if body not in self._om:
            w = np.zeros((self.n, 3))
            for j in self.moving_chain(body):
                if j["kind"] == "revolute":
                    w += self.qd[j["id"]][:, None] * self.A(j)
            self._om[body] = w
        return self._om[body]

    # ---- velocity / acceleration of a point carried by a body --------------------
    def vel(self, body: str, X: np.ndarray, rates: Optional[dict] = None) -> Optional[np.ndarray]:
        """Velocity (n, 3) mm/s of the world points ``X`` riding on ``body``. ``rates``: ``{joint id: dq/dtheta}``
        replaces the stored joint rates (a virtual unit motion); None when a moving joint has no rate."""
        v = np.zeros((self.n, 3))
        for j in self.moving_chain(body):
            if rates is None:
                qd = self.qd[j["id"]]
            else:
                if j["id"] not in rates:
                    return None
                qd = np.full(self.n, rates[j["id"]] * (self.s if j["kind"] == "prismatic" else 1.0))
            v += qd[:, None] * (np.cross(self.A(j), X - self.O(j)) if j["kind"] == "revolute" else self.A(j))
        return v

    def acc(self, body: str, X: np.ndarray, v: np.ndarray) -> np.ndarray:
        a = np.zeros((self.n, 3))
        for j in self.moving_chain(body):
            A, O = self.A(j), self.O(j)
            qd, qdd = self.qd[j["id"]][:, None], self.qdd[j["id"]][:, None]
            wp = self.omega(j["parent"])
            if j["kind"] == "revolute":
                vo = self.vel(j["parent"], O) if j["parent"] != "ground" else 0.0
                a += qdd * np.cross(A, X - O) + qd * (np.cross(np.cross(wp, A), X - O) + np.cross(A, v - vo))
            else:
                a += qdd * A + qd * np.cross(wp, A)
        return a

    def moves(self, body: str) -> bool:
        d = np.max(np.linalg.norm(self.pos[body] - self.pos[body][0], axis=1)) if self.n else 0.0
        q = np.asarray(self.res.body_quat[body], float)
        q = q / np.linalg.norm(q, axis=1, keepdims=True)
        ang = 2 * np.arccos(np.clip(np.abs(q @ q[0]), 0.0, 1.0))
        return bool(d > MOVE_TOL_MM or np.max(ang) > MOVE_TOL_RAD)

    def turn_per_sample(self, body: str) -> float:
        """Largest rotation (rad) of any revolute joint of the chain between two stored samples."""
        m = 0.0
        for j in self.moving_chain(body):
            if j["kind"] == "revolute" and self.n > 1:
                m = max(m, float(np.max(np.abs(np.diff(self.q[j["id"]])))),
                        float(np.max(np.abs(self.qd[j["id"]])) * np.max(np.diff(self.t))))
        return m


# ================================================================================================== user points
def _points_file(data_dir) -> Path:
    return Path(data_dir) / POINTS_NAME


def user_config(data_dir, study_id: str) -> dict:
    """``{"points": [{name, body, ref, unit}], "distances": [{a, b}]}`` the user added for a study (a sidecar file in
    the project's data folder; it is copied along when the project is saved elsewhere)."""
    try:
        data = json.loads(_points_file(data_dir).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        data = {}
    cfg = (data.get("studies") or {}).get(study_id) or {}
    return {"points": list(cfg.get("points", [])), "distances": list(cfg.get("distances", []))}


def _write_user(data_dir, study_id: str, cfg: dict) -> None:
    f = _points_file(data_dir)
    try:
        data = json.loads(f.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        data = {}
    data.setdefault("studies", {})[study_id] = cfg
    Path(data_dir).mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(data, indent=2), encoding="utf-8")


def add_user_point(data_dir, study_id: str, name: str, body_id: str, ref, unit: str = "mm") -> dict:
    """Remember a point ``ref`` (x, y, z in the reference configuration, project length unit) riding on a body."""
    cfg = user_config(data_dir, study_id)
    ref = [float(v) for v in ref]
    if len(ref) != 3 or not all(math.isfinite(v) for v in ref):
        raise ValueError("a point needs three finite coordinates x, y, z")
    rec = {"name": name.strip(), "body": body_id, "ref": ref, "unit": unit}
    cfg["points"] = [p for p in cfg["points"] if p["name"].lower() != rec["name"].lower()] + [rec]
    _write_user(data_dir, study_id, cfg)
    return rec


def add_user_distance(data_dir, study_id: str, a: str, b: str) -> dict:
    cfg = user_config(data_dir, study_id)
    rec = {"a": a, "b": b}
    if rec not in cfg["distances"]:
        cfg["distances"].append(rec)
    _write_user(data_dir, study_id, cfg)
    return rec


def _data_dir_of(result) -> Optional[Path]:
    p = getattr(result, "path", None)
    return Path(p).parent.parent if p else None


# ================================================================================================== tracked points
def _geometry(project, session, bodies):
    """``{feature id: Body}`` of the project geometry (the session's, else a throw-away session)."""
    if bodies is not None:
        return bodies
    if session is not None:
        return session.bodies
    from opencae.app.session import Session
    return Session(project).bodies


def _body_vertices(project, bodies: dict, rb, s: float) -> Optional[np.ndarray]:
    """Vertices (mm) of a rigid body in the reference configuration (tessellation points, else bbox corners)."""
    asm = project.assembly
    out = []
    for cid in rb.component_ids:
        c = asm.component(cid)
        gb = bodies.get(c.body_id) if c else None
        if gb is None:
            continue
        pts = None
        if gb.tessellation is not None and len(gb.tessellation.points):
            pts = np.asarray(gb.tessellation.points, float)
        else:
            lo, hi = gb.bbox
            pts = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
        P = c.placement_matrix()
        out.append((P[:3, :3] @ pts.T).T + P[:3, 3])
    return np.vstack(out) * s if out else None


def _axis_distance(V: np.ndarray, o: np.ndarray, a: np.ndarray) -> np.ndarray:
    d = V - o
    return np.linalg.norm(d - np.outer(d @ a, a), axis=1)


def _tip(V: np.ndarray, o: np.ndarray, a: Optional[np.ndarray], com: np.ndarray, toward: Optional[np.ndarray] = None):
    """(tip point, distance) of the vertices ``V``: the farthest from the joint axis (or from the COM when there is no
    axis). Ties (a flat tip face) give the centroid of the tied vertices; when that centroid is close to the axis
    (a disc rim) the first rim vertex in coordinate order is used. ``toward``: among the tied vertices keep those
    nearest this point (the inner corner of a finger tip)."""
    d = _axis_distance(V, o, a) if a is not None else np.linalg.norm(V - com, axis=1)
    tol = 1e-6 * max(float(np.ptp(V, axis=0).max()), 1e-9)
    far = V[d >= d.max() - tol]
    if toward is not None:
        e = _unit(toward - o)
        sc = far @ e
        far = far[sc >= sc.max() - tol]
    c = far.mean(axis=0)
    dc = float(_axis_distance(c[None], o, a)[0]) if a is not None else float(np.linalg.norm(c - com))
    if toward is None and dc < 0.5 * float(d.max()):
        order = np.lexsort(np.round(far, 6).T[::-1])
        c = far[order[0]]
    return c, float(d.max())


def tracked_points(project, study, result, session=None, bodies=None, user_points=None) -> list:
    """What the analysis follows. Automatic: for each moving body its centre of mass (when it moves) and its "tip",
    the point farthest from the axis of the joint that carries it; for each coupling the inner tip points of the two
    driven bodies (the gap between them). ``user_points``: ``[{name, body, ref, unit}]`` (default: the ones stored
    with ``track point``). Each entry: ``{id, name, body, body_name, kind, ref (mm, reference configuration),
    joint, show, why}``."""
    K = _Kin(result, project.assembly)
    s = K.s
    asm = project.assembly
    pts: list = []
    geo = None
    moving = [b for b in result.meta["bodies"] if not b["grounded"] and K.moves(b["id"])]
    for b in moving:
        bid, name = b["id"], b["name"]
        if np.max(np.linalg.norm(K.pos[bid] - K.pos[bid][0], axis=1)) > MOVE_TOL_MM:
            pts.append({"id": f"com_{bid}", "name": f"{name} COM", "body": bid, "body_name": name, "kind": "com",
                        "ref": (K.com0[bid]).tolist(), "joint": None, "show": True,
                        "why": "centre of mass of a moving body"})
        rb = asm.body(bid)
        if rb is None:
            continue
        geo = geo if geo is not None else _geometry(project, session, bodies)
        V = _body_vertices(project, geo, rb, s)
        if V is None:
            continue
        pj = K.parent_joint.get(bid)
        o = a = None
        if pj is not None and pj["kind"] == "revolute":
            o, a = np.asarray(pj["origin"], float) * s, _unit(pj["axis"])
        elif pj is not None:
            o = np.asarray(pj["origin"], float) * s
        tip, dist = _tip(V, o if o is not None else K.com0[bid], a, K.com0[bid])
        if dist > MOVE_TOL_MM:
            pts.append({"id": f"tip_{bid}", "name": f"{name} tip", "body": bid, "body_name": name, "kind": "tip",
                        "ref": tip.tolist(), "joint": pj["id"] if pj else None, "show": True,
                        "why": ("farthest point from the axis of " + pj["name"]) if (pj and a is not None)
                        else "farthest point from the centre of mass"})
    # coupled pairs: inner tips, for the gap between them
    mov_ids = {b["id"] for b in moving}
    for c in asm.couplings:
        jl, jf = K.joints.get(c.leader), K.joints.get(c.follower)
        if not (jl and jf and jl["child"] in mov_ids and jf["child"] in mov_ids):
            continue
        geo = geo if geo is not None else _geometry(project, session, bodies)
        pair = []
        for j, other in ((jl, jf), (jf, jl)):
            rb = asm.body(j["child"])
            V = _body_vertices(project, geo, rb, s) if rb is not None else None
            if V is None or j["kind"] != "revolute":
                break
            o, a = np.asarray(j["origin"], float) * s, _unit(j["axis"])
            tip, _ = _tip(V, o, a, K.com0[j["child"]], toward=np.asarray(other["origin"], float) * s)
            pair.append({"id": f"gap_{j['child']}", "name": f"{K.bodies[j['child']]['name']} inner tip",
                         "body": j["child"], "body_name": K.bodies[j["child"]]["name"], "kind": "gap_tip",
                         "ref": tip.tolist(), "joint": j["id"], "show": False, "coupling": c.id,
                         "why": "inner corner of the tip, nearest the other finger"})
        if len(pair) == 2:
            pts += pair
    # user points
    ud = _data_dir_of(result)
    ups = user_points if user_points is not None else (user_config(ud, study.id)["points"] if ud else [])
    for up in ups:
        bid = up["body"]
        if bid not in K.bodies:
            continue
        f = LENGTH_MM.get(up.get("unit", "mm"), 1.0)
        pts.append({"id": f"user_{_slug(up['name'])}", "name": up["name"], "body": bid,
                    "body_name": K.bodies[bid]["name"], "kind": "user",
                    "ref": (np.asarray(up["ref"], float) * f).tolist(), "joint": None, "show": True,
                    "why": "point added by the user"})
    return pts


# ================================================================================================== analysis
def _rates(K: _Kin, driver_joint: str, couplings: list) -> dict:
    """``{joint id: dq/dq_driver}`` for the driver joint and everything coupled to it (raw joint units)."""
    k = {driver_joint: 1.0}
    for _ in range(len(couplings) + 1):
        for c in couplings:
            if c.leader in k and c.follower not in k:
                k[c.follower] = float(c.ratio) * k[c.leader]
    return k


def analyse(project, study, result, points: Optional[list] = None, session=None, bodies=None,
            save: bool = True) -> dict:
    """The kinematic report of a stored multibody result (see the module doc). Saved to
    ``<results dir>/kinematics.json`` + ``kinematics.npz`` next to ``mbd.json`` when the result has a folder."""
    K = _Kin(result, project.assembly)
    meta, t, n = result.meta, K.t, K.n
    couplings = list(project.assembly.couplings)
    if points is None:
        points = tracked_points(project, study, result, session=session, bodies=bodies)
    name_of_joint = {jid: j["name"] for jid, j in K.joints.items()}

    paths, speed, accel = {}, {}, {}
    path_len, net, radius, peak = {}, {}, {}, {}
    arc, aliased, shape, swing, turn = {}, {}, {}, {}, {}
    X_of, V_of = {}, {}
    for p in points:
        pid, body = p["id"], p["body"]
        X = K.world(body, p["ref"])
        v = K.vel(body, X)
        a = K.acc(body, X, v)
        sp, ac = np.linalg.norm(v, axis=1), np.linalg.norm(a, axis=1)
        paths[pid], speed[pid], accel[pid] = X, sp, ac
        X_of[pid], V_of[pid] = X, (v, a)
        tp = K.turn_per_sample(body)
        turn[pid] = math.degrees(tp)
        aliased[pid] = bool(tp > ALIAS_TURN_RAD)
        seg = float(np.sum(np.linalg.norm(np.diff(X, axis=0), axis=1))) if n > 1 else 0.0
        path_len[pid] = float(_trapz(sp, t)) if aliased[pid] else seg
        net[pid] = float(np.linalg.norm(X[-1] - X[0]))
        i = int(np.argmax(sp))
        frac = float(np.mean(sp >= 0.99 * sp[i])) if sp[i] > 0 else 0.0
        peak[pid] = {"value": float(sp[i]), "t": float(t[i]), "steady": bool(frac >= STEADY_FRACTION and n > 2)}
        # curvature
        vmax = float(sp.max()) if n else 0.0
        ok = sp > 0.05 * vmax if vmax > 0 else np.zeros(n, bool)
        cr = np.linalg.norm(np.cross(v, a), axis=1)
        ok &= cr > 1e-12 * np.maximum(sp, 1e-300) ** 3 + 1e-300
        kap = np.zeros(n)
        kap[ok] = cr[ok] / sp[ok] ** 3
        R = np.full(n, np.nan)
        R[ok] = 1.0 / kap[ok]
        med_k = _nan_stat(np.median, kap[ok], 0.0) if ok.any() else 0.0
        if vmax <= 0 or path_len[pid] <= 0:
            shape[pid], radius[pid], arc[pid] = "point", None, None
        elif not ok.any() or med_k * path_len[pid] < 1e-3:
            shape[pid], radius[pid], arc[pid] = "line", None, None
        else:
            r_med = float(np.nanmedian(R[ok]))
            lo, hi = np.nanpercentile(R[ok], [10, 90])
            shape[pid] = "arc" if (hi - lo) <= 0.02 * r_med else "curve"
            radius[pid] = r_med
            an = a - (np.sum(a * v, axis=1) / np.maximum(sp, 1e-150) ** 2)[:, None] * v
            nh = an / np.maximum(np.linalg.norm(an, axis=1), 1e-300)[:, None]
            C = X + R[:, None] * nh
            arc[pid] = {"centre": np.nanmedian(C[ok], axis=0).tolist(), "radius_p10": float(lo),
                        "radius_p90": float(hi), "about": None, "about_id": None, "joint_swing_deg": None}
            # which joint axis passes through the arc centre?
            best = None
            for j in K.moving_chain(body):
                if j["kind"] != "revolute":
                    continue
                d = np.linalg.norm(np.cross(K.A(j), C - K.O(j)), axis=1)
                dm = float(np.median(d[ok]))
                if dm <= 0.02 * r_med and (best is None or dm < best[0]):
                    best = (dm, j)
            if best is not None:
                j = best[1]
                q = K.q[j["id"]]
                arc[pid].update({"about": j["name"], "about_id": j["id"],
                                 "joint_swing_deg": float(math.degrees(q.max() - q.min()))})

    # ---- joint ranges
    ranges = []
    for jid, j in K.joints.items():
        if j["kind"] == "fixed":
            continue
        prism = j["kind"] == "prismatic"
        f = 1.0 if prism else 180.0 / math.pi          # K.q is already mm for prismatic joints
        q = K.q[jid] * f
        lim = j.get("limits")
        lim_u = None if not lim else [lim[0] * (K.s if prism else 180.0 / math.pi),
                                      lim[1] * (K.s if prism else 180.0 / math.pi)]
        used = None
        if lim_u and lim_u[1] > lim_u[0]:
            used = float((q.max() - q.min()) / (lim_u[1] - lim_u[0]) * 100.0)
        margin = None
        at = None
        if lim_u:
            margin = float(min(q.min() - lim_u[0], lim_u[1] - q.max()))
            span = lim_u[1] - lim_u[0]
            at = bool(margin <= 1e-6 * max(span, 1e-12))
        ranges.append({"joint": j["name"], "id": jid, "kind": j["kind"], "unit": "mm" if prism else "deg",
                       "min": float(q.min()), "max": float(q.max()), "start": float(q[0]), "end": float(q[-1]),
                       "limit": lim_u, "used_pct": used, "margin_to_limit": margin, "at_limit": at})

    # ---- transmission (measured from the stored joint coordinates)
    trans = []
    for c in couplings:
        if c.leader not in K.q or c.follower not in K.q:
            continue
        ql, qf = K.q[c.leader], K.q[c.follower]
        span = float(np.ptp(ql))
        meas = None
        if span > 1e-12:
            meas = float(np.polyfit(ql, qf, 1)[0])
        trans.append({"from": name_of_joint[c.leader], "to": name_of_joint[c.follower], "ratio": meas,
                      "ratio_set": float(c.ratio), "coupling": c.name,
                      "residual": float(np.max(np.abs(qf - float(c.ratio) * ql)))
                      if span > 1e-12 else None})

    # ---- mechanical advantage by virtual work
    drivers = [d for d in meta.get("drivers", []) if d["joint"] in K.q]
    thrust_j = {tm["rotor_joint"] for tm in meta.get("thrust_models", [])}
    ma = []
    jac: dict = {}
    for p in points:
        if p["kind"] not in ("tip", "user", "com") or not p.get("show", True):
            continue
        chain = K.moving_chain(p["body"])
        if not chain:
            continue
        cand = []
        for d in drivers:
            rt = _rates(K, d["joint"], couplings)
            if any(j["id"] in rt for j in chain):
                cand.append((d, rt))
        if len(cand) != 1:
            continue
        d, rt = cand[0]
        if d["joint"] in thrust_j:
            continue
        X = X_of[p["id"]]
        J = K.vel(p["body"], X, rates=rt)
        if J is None:
            continue
        mag = np.linalg.norm(J, axis=1)
        prism_driver = K.joints[d["joint"]]["kind"] == "prismatic"
        jac[p["id"]] = (d, mag)
        with np.errstate(divide="ignore", invalid="ignore"):
            val = (1.0 if prism_driver else 1000.0) / mag
        val[mag < 1e-9] = np.nan
        ma.append({"point": p["id"], "name": p["name"], "kind": "single", "points": [p["id"]],
                   "driver": name_of_joint[d["joint"]], "driver_id": d["joint"],
                   "unit": "N per N" if prism_driver else "N per N m", "N_per_Nm": val})
    # all tips of one driver pressing equally: motor work shared
    by_driver: dict = {}
    for p in points:
        if p["id"] in jac and p["kind"] == "tip":
            by_driver.setdefault(jac[p["id"]][0]["joint"], []).append(p)
    for dj, ps in by_driver.items():
        if len(ps) < 2:
            continue
        d = jac[ps[0]["id"]][0]
        tot = sum(jac[p["id"]][1] for p in ps)
        prism_driver = K.joints[dj]["kind"] == "prismatic"
        with np.errstate(divide="ignore", invalid="ignore"):
            val = (1.0 if prism_driver else 1000.0) / tot
        val[tot < 1e-9] = np.nan
        ma.append({"point": "+".join(p["id"] for p in ps), "name": " and ".join(p["name"] for p in ps),
                   "kind": "shared", "points": [p["id"] for p in ps], "driver": name_of_joint[dj], "driver_id": dj,
                   "unit": "N per N" if prism_driver else "N per N m", "N_per_Nm": val})
    for m in ma:
        v = m["N_per_Nm"]
        m.update({"min": _nan_stat(np.min, v), "max": _nan_stat(np.max, v), "mean": _nan_stat(np.mean, v),
                  "start": float(v[0]) if np.isfinite(v[0]) else None,
                  "end": float(v[-1]) if np.isfinite(v[-1]) else None})

    # ---- distances: coupled-finger gaps, then the user's pairs
    dist = []
    by_cpl: dict = {}
    for p in points:
        if p["kind"] == "gap_tip":
            by_cpl.setdefault(p["coupling"], []).append(p)
    pairs = [(a, b, f"gap between {a['body_name']} tip and {b['body_name']} tip", "gap")
             for a, b in (v for v in by_cpl.values() if len(v) == 2)]
    ud = _data_dir_of(result)
    by_name = {p["name"].lower(): p for p in points}
    if ud:
        for dd in user_config(ud, study.id)["distances"]:
            a, b = by_name.get(str(dd["a"]).lower()), by_name.get(str(dd["b"]).lower())
            if a and b:
                pairs.append((a, b, f"distance between {a['name']} and {b['name']}", "distance"))
    for a, b, nm, kind in pairs:
        d = np.linalg.norm(paths[a["id"]] - paths[b["id"]], axis=1)
        i0, i1 = int(np.argmin(d)), int(np.argmax(d))
        dist.append({"a": a["id"], "b": b["id"], "name": nm, "kind": kind, "a_name": a["name"], "b_name": b["name"],
                     "d": d, "start": float(d[0]), "end": float(d[-1]), "min": float(d[i0]), "t_min": float(t[i0]),
                     "max": float(d[i1]), "t_max": float(t[i1])})

    # ---- events
    events = []
    jspeed = [np.abs(K.qd[jid]) for jid, j in K.joints.items() if j["kind"] != "fixed"]
    if jspeed and n > 2:
        tot = np.max(np.vstack(jspeed), axis=0)
        mv = np.nonzero(tot > 0.01 * tot.max())[0] if tot.max() > 0 else np.array([], int)
        if mv.size:
            events.append({"t": float(t[mv[0]]), "kind": "start", "text": "motion starts"})
            if mv[-1] < n - 2:
                events.append({"t": float(t[mv[-1]]), "kind": "stop", "text": "motion stops"})
    for p in points:
        if p["kind"] == "tip" and p["id"] in peak and peak[p["id"]]["value"] > 0 and not peak[p["id"]]["steady"]:
            events.append({"t": peak[p["id"]]["t"], "kind": "peak_speed", "text": f"peak speed of {p['name']}"})
    for r in ranges:
        if r["at_limit"]:
            tj = K.q[r["id"]] * (1.0 if r["unit"] == "mm" else 180.0 / math.pi)
            lim = r["limit"]
            hit = int(np.argmax(tj >= lim[1] - 1e-6 * (lim[1] - lim[0]))) if r["max"] >= lim[1] - 1e-6 * (lim[1] - lim[0]) \
                else int(np.argmax(tj <= lim[0] + 1e-6 * (lim[1] - lim[0])))
            events.append({"t": float(t[hit]), "kind": "limit", "text": f"{r['joint']} reaches its limit"})
    for d in dist:
        if d["kind"] == "gap" and abs(d["end"] - d["start"]) > 1e-9:
            events.append({"t": d["t_min"], "kind": "gap_min", "text": f"{d['name']} is smallest"})
    events.sort(key=lambda e: e["t"])

    # ---- workspace of the drawn paths
    drawn = [paths[p["id"]] for p in points if p.get("show", True) and not aliased[p["id"]]
             and path_len[p["id"]] > 0]
    ws = None
    if drawn:
        a = np.vstack(drawn)
        ws = {"min": a.min(axis=0).tolist(), "max": a.max(axis=0).tolist(), "size": np.ptp(a, axis=0).tolist(),
              "unit": "mm"}

    rep = {
        "format": FORMAT, "version": 1, "study": study.name, "study_id": study.id,
        "project": getattr(project, "name", ""), "basis": BASIS,
        "units": {"length": "mm", "speed": "mm/s", "acceleration": "mm/s^2", "angle": "deg", "time": "s"},
        "frames": "assembly frame; reference configuration = all joint coordinates zero",
        "duration_s": float(t[-1] - t[0]) if n else 0.0, "n_samples": int(n), "t": t,
        "points": points, "paths": paths, "speed": speed, "accel": accel, "path_length_mm": path_len,
        "net_displacement_mm": net, "radius_of_curvature": radius, "shape": shape, "arc": arc, "peak_speed": peak,
        "aliased": aliased, "turn_per_sample_deg": turn,
        "path_length_method": {pid: ("integral of the analytic speed (the stored samples are too sparse in angle "
                                     "to follow the path)" if aliased[pid] else "sum of the sampled path segments")
                               for pid in paths},
        "joint_ranges": ranges, "transmission": trans, "mechanical_advantage": ma, "distances": dist,
        "workspace": ws, "events": events,
        "drivers": [{"joint": name_of_joint[d["joint"]], "id": d["joint"], "mode": d["mode"],
                     "kind": d["kind"]} for d in drivers],
        "assumptions": ["Rigid bodies and ideal joints (as in the motion study).",
                        "Mechanical advantage assumes lossless joints and couplings and that all of the motor's "
                        "work is delivered at the point, along its direction of motion; with several tips pressing "
                        "equally the shared value is given."],
    }
    # sensible peak driver torque for the explanation (inverse dynamics or commanded effort)
    eff = {}
    for d in drivers:
        e = np.asarray(result.joint_effort[d["joint"]], float)
        i = int(np.argmax(np.abs(e)))
        eff[name_of_joint[d["joint"]]] = {"peak": float(abs(e[i])), "t": float(t[i]),
                                          "unit": "N" if K.joints[d["joint"]]["kind"] == "prismatic" else "N m",
                                          "mode": d["mode"]}
    rep["driver_effort"] = eff
    rep["motors"] = _motor_summary(project, result, name_of_joint)
    rep["explanation"], rep["explanation_numbers"] = explain(rep)
    if save and getattr(result, "path", None):
        save_report(rep, Path(result.path))
    return rep


def _motor_summary(project, result, name_of_joint: dict) -> list:
    """One entry per motor of the assembly that drives a joint of this result: the motor check of
    ``opencae.assembly.motors`` (torque needed against the torque-speed line), reduced to numbers."""
    out = []
    try:
        from opencae.assembly.motors import VERIFIED_STATUS, motor_check
    except Exception:  # noqa: BLE001 - motors are optional
        return out
    for m in getattr(project.assembly, "motors", []) or []:
        if m.joint not in name_of_joint or m.joint not in getattr(result, "joint_effort", {}):
            continue
        rec = {"motor": m.name, "joint": name_of_joint[m.joint], "joint_id": m.joint, "checked": False}
        try:
            c = motor_check(m, result)
            stat = m.values_status or {}
            rec.update({"checked": True, "required_peak_Nm": float(c["required_peak_Nm"]),
                        "at_time_s": float(c["at_time_s"]), "available_Nm": float(c["available_Nm"]),
                        "margin_pct": None if c.get("margin") is None else float(c["margin"]) * 100.0,
                        "ok": bool(c["ok"]),
                        "verified": all(stat.get(k) in VERIFIED_STATUS for k in ("stall_torque_Nm", "no_load_speed_rpm"))})
        except Exception as exc:  # noqa: BLE001 - say why there is no check, never hide it
            rec["error"] = str(exc)
        out.append(rec)
    return out


# ================================================================================================== explanation
def _fmt(v: float, sig: int = 3) -> str:
    """``v`` with ``sig`` significant digits, no exponent (a unicode minus for negatives)."""
    if v != 0:
        v = float(f"{v:.{sig - 1}e}")
    if v == 0:
        s = "0"
    else:
        digits = max(0, sig - 1 - int(math.floor(math.log10(abs(v)))))
        s = f"{v:.{digits}f}"
        if abs(v) >= 10 ** sig:
            s = f"{v:.0f}"
    return s.replace("-", "−")


class _Words:
    """Sentence builder that records every number it prints with the report field it came from."""

    def __init__(self, rep: dict) -> None:
        self.rep, self.numbers = rep, []

    def n(self, source: str, value: float, unit: str = "", sig: int = 3, fixed: Optional[int] = None) -> str:
        text = _fmt(value, sig) if fixed is None else f"{value:.{fixed}f}".replace("-", "−")
        self.numbers.append({"text": text, "value": float(value), "unit": unit, "source": source})
        return text


def _u(unit: str) -> str:
    """Unit as printed after a number in a sentence."""
    return {"deg": "\u00B0", "N per N m": " N per N\u00B7m", "N m": " N\u00B7m"}.get(unit, " " + unit)


def explain(rep: dict) -> tuple:
    """``(sentences, numbers)``: the plain-words explanation of the report and the register of its numbers."""
    W = _Words(rep)
    S: list = []
    T = rep["duration_s"]
    pts = {p["id"]: p for p in rep["points"]}
    pidx = {p["id"]: i for i, p in enumerate(rep["points"])}
    shown = [p for p in rep["points"] if p["kind"] in ("tip", "user") and p.get("show", True)]

    # what drives it
    for d in rep["drivers"]:
        j = next((r for r in rep["joint_ranges"] if r["id"] == d["id"]), None)
        if j is None or abs(j["end"] - j["start"]) < 1e-12 and abs(j["max"] - j["min"]) < 1e-12:
            continue
        k = rep["joint_ranges"].index(j)
        mode = "prescribed" if "prescribed" in d["kind"] else "torque-driven"
        verb = "moves" if j["unit"] == "mm" else "turns"
        S.append(f"The motion is driven at the {j['joint']} ({mode}): it {verb} from "
                 f"{W.n(f'joint_ranges.{k}.start', j['start'], j['unit'])}{_u(j['unit'])} to "
                 f"{W.n(f'joint_ranges.{k}.end', j['end'], j['unit'])}{_u(j['unit'])} within the "
                 f"{W.n('duration_s', T, 's')} s of the study (its drive sets when).")

    # path of each tip
    for p in shown:
        pid = p["id"]
        if pid not in rep["path_length_mm"] or rep["shape"][pid] == "point":
            continue
        L = rep["path_length_mm"][pid]
        sh = rep["shape"][pid]
        if rep["aliased"][pid]:
            r = rep["radius_of_curvature"][pid]
            about = (rep["arc"].get(pid) or {}).get("about")
            if sh in ("arc", "curve") and r:
                S.append(f"The {p['name']} runs on a circle of radius {W.n(f'radius_of_curvature.{pid}', r, 'mm')} mm"
                         + (f" about the {about}" if about else "") + "; the stored samples are too far apart in "
                         "angle to draw its path, so its speed is taken from the joint speed.")
            continue
        if sh == "line":
            S.append(f"The {p['name']} moves {W.n(f'path_length_mm.{pid}', L, 'mm')} mm along a straight line.")
            continue
        if sh == "arc":
            a = rep["arc"][pid]
            tail = ""
            if a.get("about"):
                tail = (f" about the {a['about']} while the joint turns "
                        f"{W.n(f'arc.{pid}.joint_swing_deg', a['joint_swing_deg'], 'deg')}°")
            S.append(f"The {p['name']} moves {W.n(f'path_length_mm.{pid}', L, 'mm')} mm along an arc of radius "
                     f"{W.n(f'radius_of_curvature.{pid}', rep['radius_of_curvature'][pid], 'mm')} mm{tail}.")
        else:
            a = rep["arc"][pid]
            S.append(f"The {p['name']} moves {W.n(f'path_length_mm.{pid}', L, 'mm')} mm along a curved path whose "
                     f"radius of curvature is between {W.n(f'arc.{pid}.radius_p10', a['radius_p10'], 'mm')} and "
                     f"{W.n(f'arc.{pid}.radius_p90', a['radius_p90'], 'mm')} mm "
                     f"(net displacement {W.n(f'net_displacement_mm.{pid}', rep['net_displacement_mm'][pid], 'mm')} mm).")

    # transmissions
    for k, tr in enumerate(rep["transmission"]):
        if tr["ratio"] is None:
            continue
        r = tr["ratio"]
        rs = W.n(f"transmission.{k}.ratio", r, "", fixed=2)
        if abs(r + 1.0) < 5e-3:
            S.append(f"The {tr['to']} mirrors the {tr['from']} through the coupling (ratio {rs}).")
        else:
            way = "in the opposite direction" if r < 0 else "in the same direction"
            S.append(f"The {tr['to']} follows the {tr['from']} through the coupling (ratio {rs}), moving {way}.")

    # gaps and distances
    for k, d in enumerate(rep["distances"]):
        s0, s1 = d["start"], d["end"]
        if abs(s1 - s0) < 1e-9 * max(abs(s0), 1.0):
            S.append(f"The {d['name']} stays at {W.n(f'distances.{k}.start', s0, 'mm')} mm.")
            continue
        verb = "closes" if s1 < s0 else "opens"
        sent = (f"The {d['name']} {verb} from {W.n(f'distances.{k}.start', s0, 'mm')} mm to "
                f"{W.n(f'distances.{k}.end', s1, 'mm')} mm in {W.n('duration_s', T, 's')} s")
        if d["kind"] == "gap" and (s1 < s0 and d["t_min"] < rep["t"][-1] - 1e-9 and d["min"] < s1 - 1e-9):
            sent += (f" (smallest {W.n(f'distances.{k}.min', d['min'], 'mm')} mm at t = "
                     f"{W.n(f'distances.{k}.t_min', d['t_min'], 's')} s)")
        S.append(sent + ".")

    # speed
    for p in shown:
        pid = p["id"]
        pk = rep["peak_speed"].get(pid)
        if not pk or pk["value"] <= 0 or rep["shape"][pid] == "point":
            continue
        if pk["steady"]:
            S.append(f"The {p['name']} moves at a steady {W.n(f'peak_speed.{pid}.value', pk['value'], 'mm/s')} mm/s.")
        else:
            S.append(f"Peak speed of the {p['name']} is {W.n(f'peak_speed.{pid}.value', pk['value'], 'mm/s')} mm/s "
                     f"at t = {W.n(f'peak_speed.{pid}.t', pk['t'], 's')} s.")

    # mechanical advantage
    for k, m in enumerate(rep["mechanical_advantage"]):
        if m["mean"] is None or m["max"] is None or any(pts[q]["kind"] == "com" for q in m["points"]):
            continue
        who = pts[m["point"]]["name"] if m["kind"] == "single" else None
        steady = m["max"] - m["min"] <= 0.01 * abs(m["mean"])
        what = (f"mechanical advantage at the {who}" if who
                else f"with {', '.join(pts[q]['name'] for q in m['points'])} pressing equally, each presses with")
        verb = "is" if who else ""
        if steady:
            val = f"{W.n(f'mechanical_advantage.{k}.mean', m['mean'], m['unit'])}{_u(m['unit'])}"
        else:
            val = (f"between {W.n(f'mechanical_advantage.{k}.min', m['min'], m['unit'])} and "
                   f"{W.n(f'mechanical_advantage.{k}.max', m['max'], m['unit'])}{_u(m['unit'])}")
        what = what[0].upper() + what[1:]
        tail = f" of {m['driver']} {'torque' if m['unit'] == 'N per N m' else 'force'}"
        if who:
            S.append(f"{what} {verb} {val}{tail} if all of the motor's work went to that point.")
        else:
            S.append(f"{what} {val}{tail}.")

    # joint ranges
    for k, r in enumerate(rep["joint_ranges"]):
        if r["limit"] is None or r["used_pct"] is None or abs(r["max"] - r["min"]) < 1e-12:
            continue
        span = r["limit"][1] - r["limit"][0]
        S.append(f"The {r['joint']} uses {W.n(f'joint_ranges.{k}.used_pct', r['used_pct'], '%')} % of its "
                 f"{W.n(f'joint_ranges.{k}.limit_span', span, r['unit'])}{_u(r['unit'])} range"
                 + ("; it reaches its limit." if r["at_limit"] else
                    f"; it stays {W.n(f'joint_ranges.{k}.margin_to_limit', r['margin_to_limit'], r['unit'])}{_u(r['unit'])} "
                    "from the nearest limit."))

    # drive effort
    for name, e in rep["driver_effort"].items():
        if e["peak"] < 1e-6:
            continue
        what = "torque" if e["unit"] == "N m" else "force"
        peak = W.n(f"driver_effort.{name}.peak", e["peak"], e["unit"])
        if e["mode"] == "effort":
            S.append(f"The {name} applies the commanded {what}, at most {peak}{_u(e['unit'])}.")
        else:
            S.append(f"The {name} needs a peak {what} of {peak}{_u(e['unit'])} at t = "
                     f"{W.n(f'driver_effort.{name}.t', e['t'], 's')} s (inverse dynamics of the prescribed motion).")
    # motors (M1): which joint a motor drives and whether it is strong enough
    for k, m in enumerate(rep.get("motors", [])):
        if not m.get("checked"):
            S.append(f"The motor {m['motor']} drives the {m['joint']}; its check could not be made"
                     + (f" ({m['error']})." if m.get("error") else "."))
            continue
        tail = ""
        if m["margin_pct"] is not None and m["ok"]:
            tail = f" (margin {W.n(f'motors.{k}.margin_pct', m['margin_pct'], '%')} %)"
        S.append(f"The motor {m['motor']} drives the {m['joint']}: the largest torque needed is "
                 f"{W.n(f'motors.{k}.required_peak_Nm', m['required_peak_Nm'], 'N m')}{_u('N m')} at t = "
                 f"{W.n(f'motors.{k}.at_time_s', m['at_time_s'], 's')} s, where it can give "
                 f"{W.n(f'motors.{k}.available_Nm', m['available_Nm'], 'N m')}{_u('N m')}{tail}; "
                 + ("it is strong enough" if m["ok"] else "it is NOT strong enough")
                 + ("." if m["verified"] else ", but its ratings are not datasheet or measured values, so this is not a "
                    "verified result."))
    return S, W.numbers


def resolve_source(rep: dict, source: str):
    """The report value a number of the explanation came from (``source`` is a dotted path; ``limit_span`` is the
    width of a joint's limit range)."""
    cur = rep
    parts = source.split(".")
    for i, part in enumerate(parts):
        if part == "limit_span":
            return cur["limit"][1] - cur["limit"][0]
        if isinstance(cur, list):
            cur = cur[int(part)]
        else:
            cur = cur[part]
    return cur


# ================================================================================================== storage
_ARRAY_KEYS = ("paths", "speed", "accel")


def save_report(rep: dict, directory: Path) -> Path:
    """Write ``kinematics.json`` (summaries, text) and ``kinematics.npz`` (paths, speeds, series) into ``directory``."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    arrays = {"t": np.asarray(rep["t"], float)}
    for key in _ARRAY_KEYS:
        for pid, a in rep[key].items():
            arrays[f"{key}__{pid}"] = np.asarray(a, float)
    for k, m in enumerate(rep["mechanical_advantage"]):
        arrays[f"ma__{k}"] = np.asarray(m["N_per_Nm"], float)
    for k, d in enumerate(rep["distances"]):
        arrays[f"dist__{k}"] = np.asarray(d["d"], float)
    np.savez_compressed(directory / NPZ_NAME, **arrays)
    js = {k: v for k, v in rep.items() if k not in _ARRAY_KEYS + ("t",)}
    js["mechanical_advantage"] = [{k: v for k, v in m.items() if k != "N_per_Nm"} for m in rep["mechanical_advantage"]]
    js["distances"] = [{k: v for k, v in d.items() if k != "d"} for d in rep["distances"]]
    (directory / JSON_NAME).write_text(json.dumps(_py(js), indent=1), encoding="utf-8")
    return directory


def load(directory: Path) -> Optional[dict]:
    """The stored analysis of a result folder (arrays restored), or None when there is none / it is unreadable."""
    directory = Path(directory)
    directory = directory.parent if directory.is_file() else directory
    try:
        js = json.loads((directory / JSON_NAME).read_text(encoding="utf-8"))
        z = np.load(directory / NPZ_NAME, allow_pickle=False)
    except (OSError, ValueError):
        return None
    if js.get("format") != FORMAT:
        return None
    rep = dict(js)
    rep["t"] = z["t"]
    for key in _ARRAY_KEYS:
        rep[key] = {p["id"]: z[f"{key}__{p['id']}"] for p in js["points"] if f"{key}__{p['id']}" in z.files}
    for k, m in enumerate(rep["mechanical_advantage"]):
        m["N_per_Nm"] = z[f"ma__{k}"]
    for k, d in enumerate(rep["distances"]):
        d["d"] = z[f"dist__{k}"]
    return rep


def is_fresh(directory: Path) -> bool:
    """True when the stored analysis is newer than the multibody result it was computed from."""
    d = Path(directory)
    try:
        return (d / JSON_NAME).stat().st_mtime_ns >= (d / "mbd.npz").stat().st_mtime_ns
    except OSError:
        return False


def load_or_analyse(project, study, result, session=None, bodies=None, save: bool = False) -> dict:
    """The stored analysis when it is fresh, else a new one (saved only when ``save``)."""
    if getattr(result, "path", None) and is_fresh(Path(result.path)):
        rep = load(Path(result.path))
        if rep is not None:
            return rep
    return analyse(project, study, result, session=session, bodies=bodies, save=save)


def find_point(rep: dict, text: str) -> list:
    """Tracked points matching ``text`` (a point name, a body name, or a part of one), best matches first."""
    import difflib
    q = text.strip().lower()
    pts = rep["points"]
    exact = [p for p in pts if p["name"].lower() == q or p["id"] == q]
    if exact:
        return exact
    body = [p for p in pts if p["body_name"].lower() == q and p.get("show", True)]
    if body:
        return sorted(body, key=lambda p: p["kind"] != "tip")
    part = [p for p in pts if q and (q in p["name"].lower() or q in p["body_name"].lower())]
    if part:
        return sorted(part, key=lambda p: (not p.get("show", True), p["kind"] != "tip"))
    names = [p["name"].lower() for p in pts]
    close = difflib.get_close_matches(q, names, n=3, cutoff=0.6)
    return [p for p in pts if p["name"].lower() in close]


# ================================================================================================== plot channels
def _vals(a, idx, nd: int = 5) -> list:
    a = np.asarray(a, float)
    a = a if idx is None else a[idx]
    return [None if not math.isfinite(v) else v for v in np.round(a, nd).tolist()]


def channels(rep: dict, idx=None) -> list:
    """Time histories as hub channels ``{name, short, quantity, unit, values, group, note}`` (``idx``: sample indices
    to keep, default all): the speed and acceleration of each followed tip / user point, the distances (gaps) and the
    mechanical advantage."""
    out = []
    for p in rep["points"]:
        if p["kind"] not in ("tip", "user") or not p.get("show", True):
            continue
        out.append({"name": f"{p['name']}: speed", "short": p["name"], "quantity": "point speed", "unit": "mm/s",
                    "values": _vals(rep["speed"][p["id"]], idx, 4), "group": "kinematics",
                    "note": "speed of the tracked point, from the joint rates (kinematic analysis)"})
        out.append({"name": f"{p['name']}: acceleration", "short": p["name"], "quantity": "point acceleration",
                    "unit": "mm/s^2", "values": _vals(rep["accel"][p["id"]], idx, 3), "group": "kinematics",
                    "note": "acceleration of the tracked point, from the joint rates and accelerations"})
    for d in rep["distances"]:
        out.append({"name": d["name"], "short": "gap" if d["kind"] == "gap" else d["name"], "quantity": "distance",
                    "unit": "mm", "values": _vals(d["d"], idx, 4), "group": "kinematics",
                    "note": "distance between the two tracked points (kinematic analysis)"})
    for m in rep["mechanical_advantage"]:
        unit = m["unit"].replace("N per N m", "N per N·m")
        out.append({"name": f"{m['name']}: mechanical advantage", "short": m["name"],
                    "quantity": "mechanical advantage", "unit": unit, "values": _vals(m["N_per_Nm"], idx, 4),
                    "group": "kinematics",
                    "note": f"force along the motion per unit of {m['driver']} drive (virtual work; lossless joints; "
                            "all of the drive's work at the point)" + ("; shared by the tips pressing equally"
                                                                     if m["kind"] == "shared" else "")})
    return out


def plot_items(rep: dict, idx=None) -> list:
    """The channels grouped by quantity into plot items (``/api/hub/plots`` shape, plus ``quantity``)."""
    t = rep["t"] if idx is None else np.asarray(rep["t"])[idx]
    groups: dict = {}
    for ch in channels(rep, idx):
        groups.setdefault((ch["quantity"], ch["unit"]), []).append(ch)
    out = []
    for i, ((qty, unit), chans) in enumerate(groups.items()):
        out.append({"id": f"kin-{i}-{_slug(qty)}", "title": f"{rep.get('study', 'Motion')}: {qty}", "quantity": qty,
                    "discipline": "mbd", "x": {"label": "time", "unit": "s"},
                    "y": {"label": qty, "unit": unit, "log": False},
                    "series": [{"name": c["short"], "x": _vals(t, None, 6), "y": c["values"]} for c in chans],
                    "note": "; ".join(dict.fromkeys(c["note"] for c in chans))})
    return out
