"""Drive chains: motor torque through gear stages to an output torque, a series-elastic spring, and a roller.

A stage is written ``24`` (ratio 24:1), ``7:5`` (ratio 1.4) or ``20w`` (worm, 20:1). Efficiencies: given per stage
(``eff=0.9,0.95,0.5``) or the labelled defaults below. A worm's forward and backward efficiencies follow from its
lead angle lambda and friction angle rho (tan rho = mu):

    eta_forward  = tan(lambda) / tan(lambda + rho)
    eta_backward = tan(lambda - rho) / tan(lambda)       (<= 0: self-locking, the load cannot turn the motor)

The worm's lead angle is not in a ratio, so it is taken from ``lead=`` or assumed (single start, 4 deg).
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

DEFAULT_EFF = {"gearhead": 0.80, "spur": 0.95, "belt": 0.95}
DEFAULT_WORM_LEAD_DEG = 4.0
DEFAULT_WORM_MU = 0.10


@dataclass
class Stage:
    ratio: float
    kind: str = "spur"          # gearhead | spur | belt | worm
    eff: float | None = None    # forward efficiency (None: default / worm formula)
    eff_source: str = ""


@dataclass
class Chain:
    stages: list = field(default_factory=list)
    worm_lead_deg: float = DEFAULT_WORM_LEAD_DEG
    worm_mu: float = DEFAULT_WORM_MU
    notes: list = field(default_factory=list)

    @property
    def ratio(self) -> float:
        return math.prod(s.ratio for s in self.stages) if self.stages else 1.0

    def worm(self) -> dict | None:
        if not any(s.kind == "worm" for s in self.stages):
            return None
        lam, rho = math.radians(self.worm_lead_deg), math.atan(self.worm_mu)
        fwd = math.tan(lam) / math.tan(lam + rho)
        back = math.tan(lam - rho) / math.tan(lam)
        return {"forward": fwd, "backward": back, "self_locking": back <= 0, "lead_deg": self.worm_lead_deg,
                "mu": self.worm_mu}

    def efficiency(self) -> float:
        e = 1.0
        w = self.worm()
        for s in self.stages:
            if s.eff is not None:
                e *= s.eff
            elif s.kind == "worm":
                e *= w["forward"]
            else:
                e *= DEFAULT_EFF.get(s.kind, 0.95)
        return e

    def output_torque(self, motor_torque: float) -> float:
        return motor_torque * self.ratio * self.efficiency()

    def describe(self) -> str:
        parts = []
        w = self.worm()
        for s in self.stages:
            e = s.eff if s.eff is not None else (w["forward"] if s.kind == "worm" else DEFAULT_EFF.get(s.kind, .95))
            parts.append(f"{s.ratio:g}:1 {s.kind} (eff {e:.2f})")
        return " x ".join(parts) + f" = {self.ratio:g}:1, efficiency {self.efficiency():.2f}"


def parse_stages(text: str, effs: str | None = None, first_is_gearhead: bool = True) -> Chain:
    """'24,7:5,20w' -> Chain. 'x' or '*' also separate stages."""
    toks = [t for t in re.split(r"[,*x\s]+", str(text).strip().lower()) if t]
    if not toks:
        raise ValueError("no gear stages given (e.g. ratio=24,7:5,20w)")
    ch = Chain()
    for i, t in enumerate(toks):
        kind = "worm" if t.endswith("w") else ("belt" if t.endswith("b") else "spur")
        t = t.rstrip("wb")
        if ":" in t:
            a, b = t.split(":")
            r = float(a) / float(b)
        else:
            r = float(t)
        if r <= 0:
            raise ValueError(f"gear ratio must be positive, not {t}")
        if i == 0 and first_is_gearhead and kind == "spur" and r > 3:
            kind = "gearhead"
        ch.stages.append(Stage(r, kind))
    if effs:
        vals = [float(v) for v in re.split(r"[,\s]+", effs.strip()) if v]
        if len(vals) != len(ch.stages):
            raise ValueError(f"{len(vals)} efficiencies for {len(ch.stages)} stages")
        for s, v in zip(ch.stages, vals):
            if not 0 < v <= 1:
                raise ValueError(f"efficiency {v} is not between 0 and 1")
            s.eff, s.eff_source = v, "given"
    return ch


def finger_force(input_torque: float, ma_m_per_rad: float) -> float:
    """Force at a point whose speed is ``ma_m_per_rad`` metres per radian of input (virtual work, no friction)."""
    return input_torque / ma_m_per_rad if ma_m_per_rad > 0 else math.inf


def sea(input_torque_needed: float, k_nm_per_rad: float | None) -> dict | None:
    """Spring wind-up of a series-elastic actuator to hold a torque."""
    if not k_nm_per_rad:
        return None
    return {"deflection_deg": math.degrees(input_torque_needed / k_nm_per_rad), "k_Nm_per_rad": k_nm_per_rad}


def parse_torque(text: str) -> float:
    """'4.4mNm', '0.0044Nm', '4.4 mN m', '0.6 N*m' -> N m."""
    t = str(text).strip().replace(" ", "").replace("·", "").replace("*", "").lower()
    m = re.match(r"^([-+]?[0-9]*\.?[0-9]+(?:e[-+]?\d+)?)(mnm|nmm|nm|n\.m|ncm|)$", t)
    if not m:
        raise ValueError(f"'{text}' is not a torque; write it like 4.4mNm or 0.6Nm")
    v = float(m.group(1))
    return v * {"mnm": 1e-3, "nmm": 1e-3, "nm": 1.0, "n.m": 1.0, "ncm": 1e-2, "": 1.0}[m.group(2)]


def parse_stiffness(text: str) -> float:
    """Rotational stiffness to N m / rad: '0.5Nm/rad', '10Nmm/deg', '2mNm/deg'."""
    t = str(text).strip().replace(" ", "").lower()
    m = re.match(r"^([-+]?[0-9]*\.?[0-9]+(?:e[-+]?\d+)?)(mnm|nmm|nm)/(rad|deg)$", t)
    if not m:
        raise ValueError(f"'{text}' is not a rotational stiffness; write it like 0.5Nm/rad or 10Nmm/deg")
    v = float(m.group(1)) * {"mnm": 1e-3, "nmm": 1e-3, "nm": 1.0}[m.group(2)]
    return v / (math.pi / 180) if m.group(3) == "deg" else v
