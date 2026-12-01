"""Flow physics options: pressure-/density-based solver, energy equation, viscosity or inviscid, wall temperature
(uniform or mapped from the solid), and the mapped convection used by the coupled fluid-thermal run."""
from pathlib import Path

import numpy as np
import pytest

from opencae.cfd.openfoam import case as C
from opencae.cfd.openfoam.study import flow_physics
from opencae.engine.cmd_run import _viscosity, analysis_word
from opencae.engine.core import CommandError
from opencae.project.model import AnalysisSettings


def _a(**kw):
    a = AnalysisSettings(analysis_type="cfd_incompressible")
    for k, v in kw.items():
        setattr(a, k, v)
    return a


def test_default_is_incompressible_simplefoam():
    phys, errs = flow_physics(_a())
    assert not errs and phys["solver"] == "simpleFoam" and not phys["inviscid"]


def test_energy_uses_pressure_based_rhosimplefoam_with_air_properties():
    phys, errs = flow_physics(_a(flow_energy=True, fluid_temperature=30.0, wall_temperature=80.0))
    assert not errs
    assert phys["solver"] == "rhoSimpleFoam"
    assert phys["T_inf"] == pytest.approx(303.15) and phys["wall_T"] == pytest.approx(353.15)
    assert phys["cp"] == pytest.approx(1006.0) and phys["molar_mass"] == pytest.approx(28.96)
    assert phys["Pr"] == pytest.approx(1.813e-5 * 1006.0 / 0.0257)


def test_density_based_is_rhocentralfoam_and_gas_only():
    phys, errs = flow_physics(_a(flow_solver="density"))
    assert not errs and phys["solver"] == "rhoCentralFoam"
    _, errs = flow_physics(_a(flow_solver="density", fluid_name="Water (20 °C)", fluid_density=998.2,
                              fluid_viscosity=1.002e-3))
    assert any("liquids" in e for e in errs)


def test_inviscid_has_no_viscosity_and_rejects_wall_temperature():
    phys, errs = flow_physics(_a(flow_inviscid=True, flow_energy=True))
    assert not errs and phys["mu"] == 0.0 and phys["inviscid"]
    _, errs = flow_physics(_a(flow_inviscid=True, flow_energy=True, wall_temperature=50.0))
    assert errs


def test_viscosity_option_parsing():
    assert _viscosity("1.8e-5") == pytest.approx(1.8e-5)
    assert _viscosity("1.8e-5Pa.s") == pytest.approx(1.8e-5)
    assert _viscosity("1cP") == pytest.approx(1e-3)
    assert _viscosity("inviscid") is None and _viscosity("0") is None
    with pytest.raises(CommandError):
        _viscosity("fast")


def test_coupled_words():
    assert analysis_word("coupled") == "coupled" and analysis_word("cht") == "coupled"


def _setup(**kw):
    P = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], float)
    patches = [C.Patch("inlet", "inlet", [], velocity=[10.0, 0, 0]), C.Patch("outlet", "outlet", []),
               C.Patch("walls", "wall", []), C.Patch("sides", "slip", [])]
    s = C.FoamSetup(scale=1.0, background_size=0.1, patches=patches, location_in_mesh=[0.5, 0.5, 0.5],
                    bbox=(np.zeros(3), np.ones(3)), nu=1.5e-5, rho=1.204, model="laminar", **kw)
    return s, {n: (P, np.array([[0, 1, 2]])) for n in ("inlet", "outlet", "walls", "sides")}


def test_case_rhosimplefoam_files(tmp_path: Path):
    s, surf = _setup(solver="rhoSimpleFoam", mu=1.813e-5, cp=1006.0, Pr=0.71, T_inf=293.15, wall_T=353.15)
    C.write_case(tmp_path, s, surf)
    thermo = (tmp_path / "constant" / "thermophysicalProperties").read_text()
    assert "perfectGas" in thermo and "sensibleEnthalpy" in thermo and "Cp 1006" in thermo
    assert not (tmp_path / "constant" / "transportProperties").exists()
    T = (tmp_path / "0" / "T").read_text()
    assert "uniform 353.15" in T and "uniform 293.15" in T
    p = (tmp_path / "0" / "p").read_text()
    assert "[1 -1 -2 0 0 0 0]" in p and "101325" in p
    cd = (tmp_path / "system" / "controlDict").read_text()
    assert "application     rhoSimpleFoam;" in cd and "wallHeatFlux" in cd


def test_case_density_based_inviscid(tmp_path: Path):
    s, surf = _setup(solver="rhoCentralFoam", mu=0.0, inviscid=True, end_time=0.01)
    C.write_case(tmp_path, s, surf)
    assert "sensibleInternalEnergy" in (tmp_path / "constant" / "thermophysicalProperties").read_text()
    assert "mu 0;" in (tmp_path / "constant" / "thermophysicalProperties").read_text()
    U = (tmp_path / "0" / "U").read_text()
    walls = U[U.index("    walls"):]
    assert "slip" in walls[:80]                       # Euler: slip walls
    assert "internalField uniform (10 0 0)" in U      # starts from the free stream
    assert "Kurganov" in (tmp_path / "system" / "fvSchemes").read_text()
    assert "wallHeatFlux" not in (tmp_path / "system" / "controlDict").read_text()


def test_case_mapped_wall_temperature(tmp_path: Path):
    pts = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 1]], float)
    s, surf = _setup(solver="rhoSimpleFoam", mu=1.813e-5, wall_T_points=(pts, np.array([300.0, 310.0, 320.0])))
    C.write_case(tmp_path, s, surf)
    assert "timeVaryingMappedFixedValue" in (tmp_path / "0" / "T").read_text()
    bd = tmp_path / "constant" / "boundaryData" / "walls"
    assert "(1 0 0)" in (bd / "points").read_text() and "320" in (bd / "0" / "T").read_text()


def test_incompressible_case_unchanged(tmp_path: Path):
    s, surf = _setup()
    C.write_case(tmp_path, s, surf)
    assert (tmp_path / "constant" / "transportProperties").exists()
    assert not (tmp_path / "0" / "T").exists()
    assert "application     simpleFoam;" in (tmp_path / "system" / "controlDict").read_text()


def test_restart_keeps_new_boundaries_and_old_internal_field(tmp_path: Path):
    from opencae.cfd.openfoam.backend import save_restart, start_from
    old = tmp_path / "job" / "800"
    old.mkdir(parents=True)
    (old / "T").write_text("FoamFile{}\ndimensions [0 0 0 1 0 0 0];\ninternalField nonuniform List<scalar> 2(300 310);\n"
                           "boundaryField\n{\n    walls { type fixedValue; value uniform 303.15; }\n}\n")
    assert save_restart(tmp_path / "job", tmp_path / "restart") == ["T"]
    zero = tmp_path / "new0"
    zero.mkdir()
    (zero / "T").write_text("FoamFile{}\ndimensions [0 0 0 1 0 0 0];\ninternalField uniform 293.15;\n"
                            "boundaryField\n{\n    walls { type timeVaryingMappedFixedValue; }\n}\n")
    assert start_from(zero, tmp_path / "restart") == ["T"]
    txt = (zero / "T").read_text()
    assert "nonuniform List<scalar> 2(300 310)" in txt and "timeVaryingMappedFixedValue" in txt
    assert "303.15" not in txt


def test_default_flow_box_is_medium():
    from opencae.engine.cmd_run import DEFAULT_DOMAIN, DOMAIN_PRESETS
    assert DOMAIN_PRESETS[DEFAULT_DOMAIN] == (1.5, 4.0, 1.25)
