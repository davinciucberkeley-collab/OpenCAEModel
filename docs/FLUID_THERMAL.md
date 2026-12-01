# Fluid, thermal and coupled fluid–thermal runs (console)

All of this is typed in the Studio command console (or put in a `.ocmd` file and run with `script <file>`).
OpenFOAM must be installed once (`setup openfoam`, check with `doctor`); CalculiX is used for the solid parts.

## Flow options (`run fluid …` and `run coupled …`)

| option | meaning |
|---|---|
| `speed=50m/s dir=+x` | inlet speed and flow direction (along an axis) |
| `fluid=air` / `fluid=water` | fluid from the table (density, viscosity, cp, conductivity) |
| `solver=pressure` | pressure-based (SIMPLE): `simpleFoam` without energy, `rhoSimpleFoam` with energy (default) |
| `solver=density` | density-based (`rhoCentralFoam`, Kurganov central-upwind fluxes, marched in time to a steady state); compressible gas only, meant for high-speed flow (Mach > ~0.3), slow at low speed |
| `viscosity=1.8e-5` | dynamic viscosity in Pa·s (also `1.8e-5Pa.s`, `1cP`) |
| `viscosity=inviscid` or `inviscid=yes` | Euler flow: no viscosity, no heat conduction, slip walls |
| `model=laminar|sst|sa` | turbulence model (assumed from the Reynolds number when not given) |
| `energy=on` | solve the energy equation (temperature field, wall heat flux) |
| `temperature=20C` | inlet / free-stream temperature (turns the energy equation on) |
| `pressure=101325Pa` | operating (absolute) pressure at the outlet |
| `wall_temperature=80C` | temperature of the part surfaces (`adiabatic` = insulated, the default) |
| `cp=1006 k=0.0257` | fluid specific heat J/(kg K) and conductivity W/(m K) (defaults from the fluid table) |
| `time=0.01s` | density-based: physical time marched (default: 3 flow-throughs of the box) |
| `flow_iterations=800` | pressure-based: maximum iterations (default 2000) |
| `domain=compact|medium|standard|large` | flow box: 1/2/0.75, **1.5/4/1.25 (default)**, 3/6/2 or 5/10/3 times the largest part dimension upstream / downstream / to the sides; or `upstream= downstream= lateral=`; `symmetry=+y` for a half model |
| `mesh=coarse|medium|fine|<size>` | background cell size of the flow box |
| `wall_size=5mm` | cell size at the part surfaces (default: from the part thickness) |
| `adapt=3 tol=2%` | adaptive meshing: refine and solve again until the result changes less than tol |

Results: `show velocity`, `show pressure` (gauge, Pa), `show temperature` (fluid, with energy), `show mach`,
`show density`, `report`.

## Coupled fluid–thermal (`run coupled on <part|assembly> …`)

The parts get their heat the usual way (`heat <part> 500W`, `heat <part> face <face> 200W`, `temperature …`), and
their materials (`assign material …`). Parts that touch are joined with `bond assembly` so heat flows between them.
Then

```
run coupled on assembly speed=50m/s dir=+x fluid=air temperature=20C iterations=4
```

does, pass after pass (partitioned conjugate heat transfer, Dirichlet–Robin):

1. the flow with the energy equation and the walls at the parts' surface temperature (first pass: inlet + 10 K);
2. from the wall heat flux q of each wall face a film coefficient h = q / (T_wall − T_inlet);
3. the parts (CalculiX, bonded groups together) with that h on every face the flow touches (`convection_field`,
   sink temperature = inlet temperature);
4. the new surface temperature goes back to the flow (mapped onto its walls), relaxed with Aitken's method from the
   third pass on (`relax=` sets the second pass's factor).

It stops when the surface temperature changes less than `tol` (°C, default 0.5) between passes, the heat leaving
the heated parts through the flow matches their heat input within 5 %, and the flow's wall heat has settled (a
flow solve whose wall heat still changes by more than 2 % over its last 10 % of iterations is continued, up to 3
times) - or after `iterations` passes (default 4). `mesh=` sets the flow box cells; the parts keep the mesh given
with `assign mesh` (or `solid_mesh=`). Passes after the first start from the previous flow and run
`restart_iterations` iterations (default a third of the first, at least 300). The reply lists every pass: median
and maximum h, heat into the flow, heat input, the hottest part temperature, the change. In a converged run the
heat into the flow equals the heat input. Parts without a heat input that are not bonded to a heated part keep the
inlet temperature on their surface.

Not modelled: radiation between parts, combustion, rotating parts (the fan stands still), natural convection
(no gravity in the flow).

## Checks made (2026-12-01)

| case | result | reference |
|---|---|---|
| laminar channel, walls 60 °C, rhoSimpleFoam | developed Nu = 7.57 | 7.54 (parallel plates, constant wall temperature) |
| mapped wall temperature (linear 40–80 °C) | max error 0.33 K | half the sample spacing |
| heated aluminium cylinder, 5 W, air 0.5 m/s, coupled | converged in 3 passes, heat into the flow 4.96 W for 4.90 W input, 70.6 °C | 70.2 °C from the same flow with a fixed 60 °C wall |
| density-based, inviscid, cylinder at 200 m/s (M 0.58) | stagnation 27.4 kPa gauge, 42.2 °C | isentropic 26.2 kPa, 40.0 °C |
| fluid self-test (simpleFoam channel) | unchanged | dp/dx exact within 5 % |
