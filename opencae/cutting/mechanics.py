"""Orthogonal cutting by hand: Merchant's thin-shear-plane model with Johnson–Cook shear flow stress.

Merchant (1945): shear angle phi = 45 deg + alpha/2 - beta/2 (minimum cutting energy), friction angle beta = atan(mu).
With the shear flow stress tau_s on the shear plane:
    F_s = tau_s * b * d / sin(phi)                       (shear-plane force)
    F_c = F_s * cos(beta - alpha) / cos(phi + beta - alpha)   (cutting force, along the cutting speed)
    F_t = F_s * sin(beta - alpha) / cos(phi + beta - alpha)   (thrust force, normal to the machined surface)
    r   = sin(phi) / cos(phi - alpha) = d / t_c          (chip thickness ratio)
    gamma = cot(phi) + tan(phi - alpha)                  (shear strain)
tau_s comes from the Johnson–Cook flow stress at the shear-plane strain gamma/sqrt(3), strain rate
gamma * V_s / (shear-zone thickness) / sqrt(3), and the shear-plane temperature (adiabatic share of the shear work,
iterated), divided by sqrt(3) (von Mises).

The model is a first estimate: Merchant's shear angle is known to be too high for many materials, the edge radius and
ploughing are ignored, and the shear-zone thickness is assumed (10 % of the uncut chip thickness unless given). Every
assumption is returned with the numbers.
"""
from __future__ import annotations

import math

from .materials import JCMaterial


def merchant(mat: JCMaterial, depth_m: float, width_m: float, speed_ms: float, rake_deg: float, mu: float,
             zone_frac: float = 0.1, heat_to_chip: float = 0.9, taylor_quinney: float = 0.9,
             T0: float | None = None) -> dict:
    alpha = math.radians(rake_deg)
    beta = math.atan(mu)
    phi = math.pi / 4 + alpha / 2 - beta / 2
    if not 0.02 < phi < math.pi / 2 - 0.02:
        raise ValueError(f"Merchant's shear angle {math.degrees(phi):.1f} deg is outside its range; check the rake "
                         "angle and friction")
    r = math.sin(phi) / math.cos(phi - alpha)
    t_c = depth_m / r
    gamma = 1.0 / math.tan(phi) + math.tan(phi - alpha)
    Vs = speed_ms * math.cos(alpha) / math.cos(phi - alpha)       # shear velocity
    Vc = speed_ms * math.sin(phi) / math.cos(phi - alpha)          # chip velocity
    zone = max(zone_frac * depth_m, 1e-7)
    rate = gamma * Vs / zone / math.sqrt(3.0)
    eps = gamma / math.sqrt(3.0)
    T0 = mat.T_room if T0 is None else T0
    T = T0
    for _ in range(50):                                            # shear-plane temperature (fixed point)
        sig = float(mat.flow_stress(eps, rate, T))
        tau = sig / math.sqrt(3.0)
        Fs = tau * width_m * depth_m / math.sin(phi)
        # shear work per unit volume of removed material -> temperature rise of the chip material in the shear zone
        dT = taylor_quinney * heat_to_chip * tau * gamma / (mat.rho * mat.cp)
        Tn = T0 + dT
        if abs(Tn - T) < 0.05:
            T = Tn
            break
        T = 0.5 * (T + Tn)
    sig = float(mat.flow_stress(eps, rate, T))
    tau = sig / math.sqrt(3.0)
    Fs = tau * width_m * depth_m / math.sin(phi)
    den = math.cos(phi + beta - alpha)
    Fc = Fs * math.cos(beta - alpha) / den
    Ft = Fs * math.sin(beta - alpha) / den
    power = Fc * speed_ms
    return {
        "model": "Merchant thin shear plane + Johnson-Cook shear flow stress",
        "shear_angle_deg": math.degrees(phi), "friction_angle_deg": math.degrees(beta),
        "chip_ratio": r, "chip_thickness_mm": t_c * 1e3, "shear_strain": gamma,
        "shear_velocity_ms": Vs, "chip_velocity_ms": Vc,
        "shear_strain_rate_per_s": rate * math.sqrt(3.0), "equivalent_strain": eps,
        "shear_flow_stress_MPa": tau / 1e6, "shear_plane_temperature_C": T,
        "Fs_N": Fs, "Fc_N": Fc, "Ft_N": Ft, "specific_cutting_energy_N_mm2": Fc / (width_m * depth_m) / 1e6,
        "cutting_power_W": power,
        "assumptions": [
            f"shear angle from Merchant's minimum-energy rule (often too high; measured angles are usually lower, "
            f"which raises the forces)",
            f"Coulomb friction mu = {mu:g} on the rake face",
            f"shear-zone thickness = {zone_frac:g} x uncut chip thickness (sets the strain rate)",
            f"{heat_to_chip:.0%} of the shear heat stays in the chip material; Taylor-Quinney {taylor_quinney:g}",
            "sharp tool: the edge radius and ploughing force are not in this model",
            f"material data: {mat.name} - {mat.source}",
        ],
    }
