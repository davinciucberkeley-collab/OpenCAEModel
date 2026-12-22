"""Material database.

The built-in values are *representative textbook examples* (room temperature,
typical handbook figures) intended for demonstration only. They are flagged
``is_example=True`` and the UI warns about them; users must verify properties
against certified data for their specific alloy, temper and product form
before using results for engineering decisions.

A user library is stored as JSON in ``~/.opencae2/materials.json``.
"""
from __future__ import annotations

import json
import os
from dataclasses import asdict
from pathlib import Path

from opencae.project.model import Material
from opencae.utilities.units import UnitSystem

EXAMPLE_WARNING = (
    "Example values (typical handbook figures). Verify against certified material data "
    "for your alloy, temper and temperature before relying on results."
)


def builtin_materials() -> list[Material]:
    return [
        Material(name="Structural steel (example, S235/ASTM A36-like)", youngs_modulus=200e9,
                 poissons_ratio=0.30, density=7850.0, yield_strength=250e6, thermal_expansion=12e-6,
                 is_example=True, notes=EXAMPLE_WARNING, id="mat_steel",
                 thermal_conductivity=50.0, specific_heat=470.0),
        Material(name="Aluminium alloy (example, 6061-T6-like)", youngs_modulus=68.9e9,
                 poissons_ratio=0.33, density=2700.0, yield_strength=276e6, thermal_expansion=23.6e-6,
                 is_example=True, notes=EXAMPLE_WARNING, id="mat_al6061",
                 thermal_conductivity=167.0, specific_heat=896.0),
        Material(name="Titanium alloy (example, Ti-6Al-4V-like)", youngs_modulus=113.8e9,
                 poissons_ratio=0.342, density=4430.0, yield_strength=880e6, thermal_expansion=8.6e-6,
                 is_example=True, notes=EXAMPLE_WARNING, id="mat_ti64",
                 thermal_conductivity=6.7, specific_heat=526.3),
    ]


def drone_materials() -> list[Material]:
    """Additional example materials common in small UAV structures (typical datasheet values).
    The CFRP entry is a quasi-isotropic laminate approximation: real laminates are
    orthotropic, and only the in-plane stiffness is represented."""
    return [
        Material(name="CFRP quasi-isotropic laminate (example)", youngs_modulus=50e9, poissons_ratio=0.30,
                 density=1550.0, yield_strength=None, thermal_expansion=2e-6, is_example=True,
                 notes=EXAMPLE_WARNING + " Isotropic approximation of an orthotropic laminate (in-plane only).",
                 id="mat_cfrp_qi", thermal_conductivity=5.0, specific_heat=900.0),
        Material(name="PLA (example, 3D-printed, 100 % infill)", youngs_modulus=3.5e9, poissons_ratio=0.36,
                 density=1240.0, yield_strength=50e6, thermal_expansion=68e-6, is_example=True,
                 notes=EXAMPLE_WARNING + " Printed parts are anisotropic and weaker across layers.",
                 id="mat_pla", thermal_conductivity=0.13, specific_heat=1800.0),
        Material(name="Nylon PA12 (example)", youngs_modulus=1.7e9, poissons_ratio=0.39, density=1010.0,
                 yield_strength=48e6, thermal_expansion=100e-6, is_example=True, notes=EXAMPLE_WARNING,
                 id="mat_pa12", thermal_conductivity=0.25, specific_heat=1700.0),
    ]


def machining_materials() -> list[Material]:
    """Workpiece metals with Johnson-Cook flow-stress data (used by the cutting simulation, which finds the data by
    the material's name) and an example carbide tool grade. Elastic and thermal values are handbook figures; the
    yield strength listed is the Johnson-Cook A (initial yield at the reference strain rate)."""
    from opencae.cutting.materials import LIBRARY
    out = []
    for key, jc in LIBRARY.items():
        out.append(Material(
            name=jc.name, youngs_modulus=jc.E, poissons_ratio=jc.nu, density=jc.rho, yield_strength=jc.A,
            thermal_conductivity=jc.k, specific_heat=jc.cp, is_example=True, id="mat_jc_" + key.replace(" ", "_"),
            category="Machining (Johnson-Cook)",
            source="flow stress: " + jc.source + "; elastic and thermal values: handbook figures",
            estimated=["youngs_modulus", "poissons_ratio", "density", "thermal_conductivity", "specific_heat"],
            notes=("Johnson-Cook A={:.4g} MPa B={:.4g} MPa n={:g} C={:g} m={:g} Tm={:g} C. The yield strength listed is "
                   "A. ".format(jc.A / 1e6, jc.B / 1e6, jc.n, jc.C, jc.m, jc.T_melt) + EXAMPLE_WARNING)))
    out.append(Material(
        name="Tungsten carbide WC-Co (example, cutting tool)", youngs_modulus=630e9, poissons_ratio=0.22,
        density=14900.0, yield_strength=None, thermal_expansion=5.5e-6, thermal_conductivity=80.0,
        specific_heat=200.0, is_example=True, id="mat_wc_co", category="Cutting tool",
        source="Typical handbook values for a 6 % cobalt grade (example, not a certified source)",
        estimated=["all values (example)"],
        strengths={"transverse_rupture": 3.0e9, "compressive": 5.0e9},
        notes="Brittle: no yield; compare the maximum principal stress with the transverse rupture strength "
              "(about 3 GPa here) and the compressive stress with about 5 GPa. Values vary widely by grade; use "
              "your insert maker's data. " + EXAMPLE_WARNING))
    return out


def custom_material() -> Material:
    return Material(name="Custom material", youngs_modulus=100e9, poissons_ratio=0.3, density=5000.0,
                    yield_strength=None, thermal_expansion=None, is_example=False,
                    notes="User-defined. Enter verified properties.")


def user_library_path() -> Path:
    base = os.environ.get("OPENCAE_HOME") or str(Path.home() / ".opencae")
    return Path(base) / "materials.json"


def load_user_library() -> list[Material]:
    p = user_library_path()
    if not p.exists():
        return []
    try:
        return [Material(**d) for d in json.loads(p.read_text())]
    except (json.JSONDecodeError, TypeError):
        return []


def save_user_library(materials: list[Material]) -> None:
    p = user_library_path()
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps([asdict(m) for m in materials], indent=2))


# --------------------------------------------------------------------------- unit conversion
def material_in_units(mat: Material, us: UnitSystem) -> dict[str, float | None]:
    """Return E, nu, rho, yield, alpha in the given consistent unit system."""
    return {
        "E": mat.youngs_modulus * us.stress_from_si,
        "nu": mat.poissons_ratio,
        "rho": mat.density * us.density_from_si if mat.density is not None else None,
        "yield": mat.yield_strength * us.stress_from_si if mat.yield_strength else None,
        "alpha": mat.thermal_expansion,
    }


# Fluids for CFD (SI). Values at 1 atm from standard tables (ISA / IAPWS); verify for other conditions.
FLUIDS = {
    "Air (20 °C)": (1.204, 1.813e-5),
    "Air (ISA sea level, 15 °C)": (1.225, 1.789e-5),
    "Water (20 °C)": (998.2, 1.002e-3),
    "Water (40 °C)": (992.2, 6.53e-4),
}

# Heat-transfer properties of the same fluids (SI), for flow with an energy equation: specific heat cp J/(kg K),
# thermal conductivity k W/(m K), molar mass kg/kmol (gases: ideal gas; None = liquid, constant density) and the
# temperature (°C) the values belong to. Typical handbook values at 1 atm (air: cp 1006, k 0.0257 at 20 °C;
# water: IAPWS); verify for other conditions.
FLUID_THERMAL = {
    "Air (20 °C)": (1006.0, 0.0257, 28.96, 20.0),
    "Air (ISA sea level, 15 °C)": (1005.0, 0.0253, 28.96, 15.0),
    "Water (20 °C)": (4182.0, 0.598, None, 20.0),
    "Water (40 °C)": (4179.0, 0.631, None, 40.0),
}
