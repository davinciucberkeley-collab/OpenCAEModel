"""Planar closed-loop linkages: position, velocity and force-transmission analysis.

The motion solver of the Motion group builds a kinematic tree (one parent joint per body). Gripper fingers are
usually closed loops (four-bars, Hoekens/Chebyshev lambda straight-line linkages, parallelograms), so this module
solves them directly:

* every moving body has a planar pose (dx, dy, dtheta) relative to its CAD position;
* a revolute pin between bodies a and b at the CAD point P requires both bodies to carry P to the same place
  (2 equations); a pin to the ground keeps P where it is;
* one input pin is driven (relative angle of its two bodies);
* the poses follow by Gauss-Newton (least squares, so redundant but consistent constraints such as parallelograms
  are accepted) with continuation in the input angle. The sweep stops where the loop can no longer be closed
  (a dead point, or the linkage cannot assemble), and that is reported as the end of the motion.

Velocities follow from the constraint Jacobian (J_z dz = -J_q dq). For an input torque tau at the driven pin the
force a point can apply in a direction d is F = tau / (dX/dq . d) by virtual work, with friction and link
compliance neglected (stated with the result).

Everything here is 2-D in the plane normal to the pin axes. Units: whatever the points are given in (the project
length unit); angles in radians.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np


@dataclass
class Pin:
    name: str
    a: str            # body id ("" or a ground id -> ground)
    b: str
    p: np.ndarray     # 2-D reference position


@dataclass
class Mechanism:
    bodies: dict                       # id -> name
    ground: set                        # body ids fixed to the world
    pins: list                         # [Pin]
    centres: dict = field(default_factory=dict)   # id -> 2-D reference centre (rotation centre of the pose)

    def moving(self) -> list:
        return [b for b in self.bodies if b not in self.ground]


def _R(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def _dR(t: float) -> np.ndarray:
    c, s = math.cos(t), math.sin(t)
    return np.array([[-s, -c], [c, -s]])


class Solver:
    def __init__(self, mech: Mechanism, input_pin: str):
        self.m = mech
        self.mov = mech.moving()
        self.idx = {b: i for i, b in enumerate(self.mov)}
        self.n = 3 * len(self.mov)
        self.pin = next((p for p in mech.pins if p.name == input_pin), None)
        if self.pin is None:
            raise ValueError(f"no pin '{input_pin}'")
        for b in mech.bodies:
            mech.centres.setdefault(b, np.zeros(2))

    # world position of the reference point P carried by body b at state z
    def X(self, z: np.ndarray, b: str, P: np.ndarray) -> np.ndarray:
        if b not in self.idx:
            return np.asarray(P, float)
        i = 3 * self.idx[b]
        c = self.m.centres[b]
        return _R(z[i + 2]) @ (P - c) + c + z[i:i + 2]

    def theta(self, z: np.ndarray, b: str) -> float:
        return 0.0 if b not in self.idx else float(z[3 * self.idx[b] + 2])

    def _dX(self, z, b, P) -> Optional[tuple]:
        if b not in self.idx:
            return None
        i = 3 * self.idx[b]
        c = self.m.centres[b]
        return i, _dR(z[i + 2]) @ (P - c)

    def F(self, z: np.ndarray, q: Optional[float]) -> np.ndarray:
        r = []
        for p in self.m.pins:
            r.extend(self.X(z, p.a, p.p) - self.X(z, p.b, p.p))
        if q is not None:
            r.append(self.theta(z, self.pin.b) - self.theta(z, self.pin.a) - q)
        return np.array(r)

    def J(self, z: np.ndarray, with_input: bool = True) -> np.ndarray:
        rows = len(self.m.pins) * 2 + (1 if with_input else 0)
        J = np.zeros((rows, self.n))
        for k, p in enumerate(self.m.pins):
            for body, sgn in ((p.a, 1.0), (p.b, -1.0)):
                d = self._dX(z, body, p.p)
                if d is None:
                    continue
                i, dth = d
                J[2 * k:2 * k + 2, i:i + 2] += sgn * np.eye(2)
                J[2 * k:2 * k + 2, i + 2] += sgn * dth
        if with_input:
            for body, sgn in ((self.pin.b, 1.0), (self.pin.a, -1.0)):
                if body in self.idx:
                    J[-1, 3 * self.idx[body] + 2] += sgn
        return J

    def mobility(self) -> dict:
        z = np.zeros(self.n)
        Jc = self.J(z, with_input=False)
        rank = int(np.linalg.matrix_rank(Jc, tol=1e-9 * max(1.0, np.abs(Jc).max()))) if Jc.size else 0
        dof = self.n - rank
        Ji = self.J(z, with_input=True)
        rank_i = int(np.linalg.matrix_rank(Ji, tol=1e-9 * max(1.0, np.abs(Ji).max()))) if Ji.size else 0
        return {"bodies": len(self.mov), "pins": len(self.m.pins), "dof": dof,
                "redundant_constraints": 2 * len(self.m.pins) - rank,
                "dof_with_input": self.n - rank_i,
                "gruebler": 3 * len(self.mov) - 2 * len(self.m.pins)}

    def solve(self, z0: np.ndarray, q: float, tol: float, iters: int = 30) -> tuple:
        z = z0.copy()
        for _ in range(iters):
            r = self.F(z, q)
            if np.abs(r).max() < tol:
                return z, True
            J = self.J(z)
            dz = np.linalg.lstsq(J, -r, rcond=None)[0]
            z = z + dz
            if not np.all(np.isfinite(z)):
                return z0, False
        return z, bool(np.abs(self.F(z, q)).max() < tol)

    def rates(self, z: np.ndarray) -> np.ndarray:
        """dz/dq at state z (unit input rate)."""
        J = self.J(z)
        rhs = np.zeros(J.shape[0])
        rhs[-1] = 1.0
        return np.linalg.lstsq(J, rhs, rcond=None)[0]

    def sweep(self, q_lo: float, q_hi: float, step: float, scale: float) -> dict:
        """Poses from q = 0 towards q_lo and q_hi; stops where the loop cannot be closed."""
        tol = 1e-9 * scale
        z0, ok = self.solve(np.zeros(self.n), 0.0, tol)
        if not ok:
            raise ValueError("the linkage does not close in the CAD position (pins do not line up)")
        out = {}
        ends = {}
        for direction, lim in ((1.0, q_hi), (-1.0, q_lo)):
            z, q, h = z0.copy(), 0.0, step
            seq = []
            while direction * (lim - q) > 1e-12:
                qn = q + direction * min(h, abs(lim - q))
                # predictor: tangent
                zp = z + self.rates(z) * (qn - q)
                zn, ok = self.solve(zp, qn, tol)
                if ok and np.abs(zn - z)[2::3].max(initial=0.0) < 0.35:
                    z, q = zn, qn
                    seq.append((q, z.copy()))
                    h = min(step, h * 1.5)
                else:
                    h *= 0.5
                    if h < step * 1e-3:
                        ends[direction] = q
                        break
            out[direction] = seq
        qs = [q for q, _ in reversed(out[-1.0])] + [0.0] + [q for q, _ in out[1.0]]
        zs = [z for _, z in reversed(out[-1.0])] + [z0] + [z for _, z in out[1.0]]
        return {"q": np.array(qs), "z": np.array(zs), "stopped_low": ends.get(-1.0), "stopped_high": ends.get(1.0)}


# ------------------------------------------------------------------------------------------------ measures
def straightness(path: np.ndarray, tol: float) -> dict:
    """Best line through the whole path and the longest contiguous part that stays within ``tol`` of its own
    best-fit line (perpendicular deviation)."""
    P = np.asarray(path, float)
    n = len(P)

    def fit(Q):
        c = Q.mean(0)
        _, _, vt = np.linalg.svd(Q - c)
        d = vt[0]
        nrm = np.array([-d[1], d[0]])
        dev = (Q - c) @ nrm
        return c, d, float(np.abs(dev).max())
    c, d, dev_all = fit(P)
    best = (0, 0, 0.0, None)
    j = 0
    for i in range(n):           # two-pointer on the contiguous window (deviation grows with the window)
        j = max(j, i + 1)
        while j < n and fit(P[i:j + 1])[2] <= tol:
            j += 1
        L = float(np.linalg.norm(P[j - 1] - P[i]))
        if L > best[2]:
            best = (i, j - 1, L, fit(P[i:j]) if j - i >= 2 else None)
    i0, i1, L, f = best
    return {"max_deviation_whole": dev_all, "direction": d.tolist(), "stroke": float(np.ptp((P - c) @ d)),
            "straight_from": i0, "straight_to": i1, "straight_length": L, "tolerance": tol,
            "straight_deviation": f[2] if f else 0.0}


def point_paths(solver: Solver, res: dict, points: dict) -> dict:
    """points: name -> (body, 2-D reference point) -> name -> (n, 2) positions."""
    out = {}
    for name, (b, P) in points.items():
        out[name] = np.array([solver.X(z, b, np.asarray(P, float)) for z in res["z"]])
    return out


def point_rates(solver: Solver, res: dict, b: str, P) -> np.ndarray:
    """dX/dq of a body point along the sweep (length unit per radian of input)."""
    P = np.asarray(P, float)
    out = []
    for z in res["z"]:
        dz = solver.rates(z)
        d = solver._dX(z, b, P)
        if d is None:
            out.append(np.zeros(2))
            continue
        i, dth = d
        out.append(dz[i:i + 2] + dth * dz[i + 2])
    return np.array(out)
