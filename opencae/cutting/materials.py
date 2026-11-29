"""Johnson–Cook material data for metal cutting.

Flow stress (Johnson & Cook 1983):
    sigma_y = (A + B * eps_p**n) * (1 + C * ln(rate / rate0)) * (1 - T_star**m),
    T_star = (T - T_room) / (T_melt - T_room)

Every set below is a published parameter set that is widely used in cutting and impact models. They are starting
points: a cutting result is only as good as the flow-stress data at cutting strain rates (10^3–10^6 /s) and
temperatures, so the source of each set is stated and every result made with library data says so. Users give their
own set with ``define cutting material`` (or the ``A= B= n= C= m= Tm=`` options).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field


@dataclass
class JCMaterial:
    name: str
    rho: float          # kg/m3
    E: float            # Pa
    nu: float
    cp: float           # J/(kg K)
    A: float            # Pa
    B: float            # Pa
    n: float
    C: float
    m: float
    T_melt: float       # deg C
    T_room: float = 20.0
    rate0: float = 1.0  # 1/s, reference plastic strain rate
    k: float = 50.0     # W/(m K) (reported; the explicit model is adiabatic)
    source: str = ""
    status: str = "literature"   # literature | user
    notes: list = field(default_factory=list)

    @property
    def G(self) -> float:
        return self.E / (2.0 * (1.0 + self.nu))

    @property
    def K(self) -> float:
        return self.E / (3.0 * (1.0 - 2.0 * self.nu))

    def flow_stress(self, eps_p, rate=None, T=None):
        """Johnson–Cook flow stress (Pa); numpy-friendly."""
        import numpy as np
        eps_p = np.maximum(np.asarray(eps_p, float), 0.0)
        s = self.A + self.B * np.power(eps_p, self.n, where=eps_p > 0, out=np.zeros_like(eps_p))
        if rate is not None:
            r = np.maximum(np.asarray(rate, float), self.rate0)
            s = s * (1.0 + self.C * np.log(r / self.rate0))
        if T is not None:
            ts = np.clip((np.asarray(T, float) - self.T_room) / (self.T_melt - self.T_room), 0.0, 0.999)
            s = s * (1.0 - np.power(ts, self.m))
        return s

    def hardening_slope(self, eps_p):
        """d(sigma_y)/d(eps_p) of the strain term only (Pa)."""
        import numpy as np
        e = np.maximum(np.asarray(eps_p, float), 1e-6)
        return self.B * self.n * np.power(e, self.n - 1.0)

    def to_dict(self) -> dict:
        return asdict(self)


_MPA = 1e6
_GPA = 1e9

LIBRARY = {
    "aisi 1045": JCMaterial(
        "AISI 1045 steel", rho=7850, E=205 * _GPA, nu=0.29, cp=486, A=553.1 * _MPA, B=600.8 * _MPA, n=0.234,
        C=0.0134, m=1.0, T_melt=1460.0, k=50.0,
        source="Jaspers & Dautzenberg (2002), J. Mater. Process. Technol. 122 - fitted to split-Hopkinson tests "
               "for machining"),
    "aisi 4340": JCMaterial(
        "AISI 4340 steel", rho=7830, E=200 * _GPA, nu=0.29, cp=477, A=792 * _MPA, B=510 * _MPA, n=0.26,
        C=0.014, m=1.03, T_melt=1520.0, k=38.0,
        source="Johnson & Cook (1983), Proc. 7th Int. Symp. Ballistics"),
    "al 2024-t351": JCMaterial(
        "Aluminium 2024-T351", rho=2770, E=73.1 * _GPA, nu=0.33, cp=875, A=265 * _MPA, B=426 * _MPA, n=0.34,
        C=0.015, m=1.0, T_melt=502.0, k=121.0,
        source="Johnson & Cook (1983), Proc. 7th Int. Symp. Ballistics"),
    "ofhc copper": JCMaterial(
        "OFHC copper", rho=8960, E=124 * _GPA, nu=0.34, cp=383, A=90 * _MPA, B=292 * _MPA, n=0.31,
        C=0.025, m=1.09, T_melt=1083.0, k=386.0,
        source="Johnson & Cook (1983), Proc. 7th Int. Symp. Ballistics"),
}

ALIASES = {
    "1045": "aisi 1045", "steel 1045": "aisi 1045", "c45": "aisi 1045", "ck45": "aisi 1045",
    "4340": "aisi 4340", "steel 4340": "aisi 4340",
    "2024": "al 2024-t351", "aluminium 2024": "al 2024-t351", "aluminum 2024": "al 2024-t351",
    "copper": "ofhc copper", "cu": "ofhc copper",
}


def find(name: str) -> JCMaterial | None:
    key = " ".join(str(name).lower().replace("_", " ").split())
    key = ALIASES.get(key, key)
    if key in LIBRARY:
        return LIBRARY[key]
    for k, m in LIBRARY.items():
        if key and (key in k or key in m.name.lower()):
            return m
    return None


def custom(name: str, base: JCMaterial | None = None, **kw) -> JCMaterial:
    """A user set: ``base`` overridden by keyword values (SI)."""
    import copy
    m = copy.deepcopy(base) if base is not None else JCMaterial(name, 7850, 200e9, 0.3, 470, 500e6, 500e6,
                                                                0.3, 0.01, 1.0, 1450.0)
    m.name = name
    for k, v in kw.items():
        if v is not None:
            setattr(m, k, v)
    m.status = "user"
    m.source = "defined by the user" + (f" (starting from {base.name})" if base is not None else "")
    return m
