# OpenCAE Studio 2.0: contract (read before building; do not change names without the conductor)

Repo: `/home/claude/OpenCAE-Studio-2.0` (a separate copy; branch `studio-2.0`; NO git remote; never push; 1.0 is
untouched). Python `/home/claude/venv/bin/python` (3.11, PySide6 6.12, VTK 9.6, pyvista, gmsh, OCP, MuJoCo 4.0.1,
CalculiX `ccx` 2.21 on PATH). Tests:
`cd /home/claude/OpenCAE-Studio-2.0 && PYTHONPATH=$PWD QT_QPA_PLATFORM=offscreen xvfb-run -a /home/claude/venv/bin/python -m pytest <files> -q -p no:cacheprovider`.
Rules (AGENTS.md): never fabricate numbers; failures visible; assumptions stated and labelled; tests first; do not
commit (the conductor commits locally); one heavy solver at a time; old projects (schema ≤ 3) keep loading; keep
unrelated refactoring out; plain words in every message the person reads.

## User request (2026-11-26 21:35, condensed; verbatim intent)

"create OpenCAE Studio 2.0 … more elaborate features for the command console … commands such as assign material,
assign mesh … run the entire structural analysis … of the component or the entire assembly, … fluid analysis of the
component or the entire assembly, … component analysis [all analyses] … motion analysis … assigning motors, such that
in case the designer gives a design which already has a built-in motor in it, then I could define a particular
component as the motor and then proceed with the motion analysis … elaborate more on the motion analysis, such as
the kinematic behavior and how the path would look like, so that you could get an estimate of why and how the object
is going to work … structure analysis of individual components [of the gripper] and the impact of the entire motor
system attached to the gripper … UI more and more user friendly … more provisions for the command console, so that the
user can control a lot of things on command rather than just clicking … in case there is limited command, there should
be a feature of taking assumptions … separate [copy], not changing 1.0 … do not push anything on github."

## Architecture

`opencae/engine/` = the headless command engine (no Qt imports at module level). Console (GUI), CLI
(`opencae do "<cmd>" [--project f.ocae] [--json] [--assume auto|ask|off]`, `opencae script file.ocmd`) and tests all
call `Engine.execute(line) -> Reply`. `opencae/engine/core.py` (written by the conductor, done) holds `Reply`,
`Table`, `CommandError`, `NeedInput`, `@command`, `REGISTRY`, pattern matching (`match_pattern`, `match_command`,
`suggest`, `literal_words`), `Target`. Read it first. Patterns: `{slot}`, `[optional words {slot}]`; a taken optional
group sets `args["<its_literal_words_joined_by_underscore>"] = True` (e.g. `with_motion_loads`). `key=value` words are
options (`opts`).

### E1 owns `opencae/engine/engine.py`, `assumptions.py`, `resolve.py`, `runner.py`, `cmd_project.py`, `cmd_model.py`, `cmd_material.py`, `cmd_mesh.py`, `cmd_loads.py`, `cmd_run.py`, `cmd_results.py`, `cmd_session.py`, CLI wiring in `opencae/cli.py`, `opencae/tests/test_engine_*.py`

```python
class Engine:
    def __init__(self, session=None, assume: str = "auto", runner=None)   # session: opencae.app.session.Session
    def execute(self, line: str) -> Reply             # never raises; errors -> Reply(kind="err")
    def execute_script(self, text: str, stop_on_error=True) -> list[Reply]   # '#' comments, one command per line
    def complete(self, prefix: str) -> list[str]      # autocomplete: commands, then slot values (components,
                                                      # materials, joints, motors, studies, analyses, fields)
    def help(self, name: str | None = None) -> Reply  # generated from REGISTRY
    history: list[str]; ledger: AssumptionLedger; session; runner
class Ctx:   # passed to handlers
    engine, session, project, ledger, runner
    def resolve(self, text: str, kinds=("component","assembly","all")) -> list[Target]
        # "assembly"/"all"/"everything" -> every analysis body; names case-insensitive, fuzzy ("left fingr");
        # ambiguous -> NeedInput with choices; unknown -> CommandError with close names as chips
    def assume(self, topic: str, target: str, value, unit: str, reason: str, choices: list | None = None) -> value
    def quantity(self, text, dimension: str, default_unit: str) -> float      # "2mm", "0.6Nm", "30deg", "300rpm"
    def save_point(self, label)   # undo snapshot (use opencae.project.undo)
```
`AssumptionLedger` (stored in the project: schema v4 adds `Project.assumptions: list[dict]`; migration 3→4 adds `[]`):
`Assumption(id "A1".., topic, target, value, unit, reason, command, time, status "assumed"|"overridden"|"confirmed")`,
`describe() -> "material of left finger = Aluminium 6061-T6 (no material was assigned; a common structural default)"`.
Commands: `assumptions`, `assume auto|ask|off`, `confirm assumption A3`, `change assumption A3 to <value>` (re-applies
through the same setter), `clear assumptions`. Any result computed with assumptions is labelled conditional
("based on N assumptions: A1, A4") in its reply and in the study notes.

Documented defaults (only through `ctx.assume`, never silent): material → `Aluminium 6061-T6` (built-in library;
structural) / `PLA` if the project unit system or name says printed; mesh → `medium` (size = bbox diagonal / 25,
quadratic tets); structural support when none → fix the largest planar face of the grounded/first component (or,
with motion loads, the joint faces as in S1); load when none → refuse with a question (a load is never assumed for a
plain structural run; with motion loads it comes from the motion); gravity on, −z; fluid: air 20 °C, inlet speed
1 m/s along +x (flagged prominently), laminar unless Re > 5e5 then SST; thermal: ambient 20 °C, convection 10 W/m²K
on outer faces, a heat input must be given (question); modal: 10 modes, free–free if no support (labelled).

Run commands (heavy, through the runner; the headless runner runs synchronously; the GUI runner uses the job registry
`opencae.ui.jobs`): `run structural|thermal|modal|fluid|motion|kinematics|all on <component|assembly>
[with motion loads] [at <peak|time>]`. "on assembly" = every analysis body: structural/thermal/modal run per component
(one study per component, named "<analysis> – <component>") unless the bodies share geometry, plus an assembly summary
table (component, max von Mises MPa, safety factor vs yield, max displacement mm, status, assumptions). `fluid on
assembly` = one flow domain around all selected bodies (existing `Session.create_flow_domain`). `all` = structural
+ modal (+ motion if the project has an assembly with joints). Each run reply: summary numbers with units, the study
name, chips (`show stress on palm`, `report`), job id.

Other E1 commands (minimum): `help [cmd]`, `new`, `open <file|example>`, `save [as file]`, `examples`, `import <file>`,
`list components|bodies|materials|studies|faces of <c>|assumptions|jobs`, `info <target>`, `rename <a> to <b>`,
`select <target>`, `hide/show <target>`, `assign material <m> to <targets>`, `define material <name> E=.. nu=..
rho=.. yield=.. [k=.. alpha=..]`, `materials [search]`, `assign mesh <coarse|medium|fine|size> [order=1|2] to
<targets>`, `mesh <targets>`, `mesh info`, `fix <target> [face <n|largest|bottom|top|-x..>]`, `load <target> [face
..] force=<F> dir=<+x..|vector>`, `pressure <target> face .. <p>`, `gravity on|off [dir=-z]`, `temperature <target>
<T>`, `heat <target> <W>`, `convection <target> h=<..> T=<..>`, `remove load|support <name>`, `loads`, `run ...`,
`status`, `stop`, `results [study]`, `show <field> [on <target>]`, `report`, `export csv [study]`, `undo`, `redo`,
`history`, `script <file>`, `record start|stop <file>`, `set <param> <value>`, `get <param>`.

### M1 owns `opencae/assembly/motors.py`, `opencae/engine/cmd_motion.py`, motor support in `opencae/mbd/build.py` + `opencae/mbd/run.py` (minimal, additive), `opencae/examples/mbd_examples.py` (new `build_gripper_motor`), `opencae/tests/test_motors.py`

```python
@dataclass
class Motor:          # schema v4: Assembly.motors: list[Motor]
    id, name; component_ids: list[str]          # the CAD component(s) that ARE the motor (housing/can)
    stator_body: str                            # rigid body the housing is fixed to (body id or "ground")
    rotor_body: str                             # body the output shaft drives
    joint: str                                  # revolute joint id it drives (created if absent)
    origin: list[3]; axis: list[3]              # project units; from geometry or given
    stall_torque_Nm: float|None; no_load_speed_rpm: float|None; rated_torque_Nm: float|None
    gear_ratio: float = 1.0; efficiency: float = 1.0; rotor_inertia_kgm2: float|None = None
    values_status: dict                         # per field: datasheet | measured | estimate | assumed | user
    note: str
def detect_motor_axis(session, component_id) -> dict   # {origin, axis, radius_mm, length_mm, confidence 0..1, why}
        # from the component's cylindrical faces (largest-area coaxial set); planar-only parts -> confidence 0 + why
def assign_motor(project, session, component_id, driven=None, joint=None, **rating) -> tuple[Motor, list[str]]
        # merges the motor component into its stator body (the body it touches / is placed on), creates the
        # revolute joint stator->driven at the detected axis if none exists, returns notes; never guesses a rating:
        # missing ratings go through ctx.assume in the command layer (estimate from motor size, labelled "assumed")
def torque_available(motor, omega_rad_s) -> float      # DC line: T = T_stall*(1-|ω|/ω0) at the output (gear, eff.)
def motor_check(motor, result) -> dict                 # {required_peak_Nm, at_time_s, speed_at_peak_rpm,
        # available_Nm, margin, ok, points: [(t, required, available)], verdict text}
```
MBD: a torque-driven joint with a motor applies `clip(command, ±torque_available(ω))`; a prescribed joint records
the required torque and `motor_check` compares. Motor mass/inertia belong to the stator body (CAD mass props);
rotor inertia (if given) reflected `J·N²` onto the driven joint (documented).
Commands: `assign motor <component> [drives <body>] [about <joint>] [stall=.. noload=.. rated=.. gear=.. eff=..
inertia=..]`, `motors`, `motor info <m>`, `remove motor <m>`, `add joint revolute|prismatic|fixed between <a> and <b>
[axis=x|y|z|auto|vector] [at=x,y,z]`, `joints`, `ground <component>`, `couple <joint> to <joint> ratio=<r>`, `drive
<motor|joint> angle <a0> to <a1> in <t>` / `drive <..> speed <rpm>` / `drive <..> torque <T>`, `motion settings
duration=.. dt=.. gravity=..`, `check motor <m>` (sufficiency after a motion run).
Example `build_gripper_motor(dir) -> Path`: palm, a cylindrical motor body mounted on the palm whose axis is the
left-finger pivot, two fingers coupled (ratio −1), the motor component assigned as the motor; studies "A – motor
closing (prescribed)", "B – motor torque-driven (stall-limited)", "C – static hold with fingertip load".

### K1 owns `opencae/mbd/kinematics.py`, `opencae/engine/cmd_kinematics.py`, kinematics in the hub (`opencae/hub/motion.py`, `opencae/web/hub/motion.js` — path traces + panel), `opencae/tests/test_kinematics.py`

```python
def tracked_points(project, study, result) -> list[dict]   # auto: each moving body's COM and its farthest point
        # from its joint axis ("tip"); user points via `track point <name> on <body> at x,y,z`
def analyse(project, study, result, points=None) -> dict    # saved to results/<study>/kinematics.json (+ .npz)
  # {points, paths {pid: (n,3) mm}, speed/accel magnitudes (mm/s, mm/s²), path_length_mm, net_displacement_mm,
  #  radius_of_curvature (median, for arcs), joint_ranges [{joint, min, max, limit, used_pct}],
  #  transmission [{from, to, ratio}], mechanical_advantage [{point, N_per_Nm(t)}] (virtual work: F = τ / |dx/dθ|),
  #  distances [{a, b, d(t) mm}] (gripper gap: fingertip-to-fingertip), workspace bbox, events [{t, text}],
  #  explanation: [str]}   # every sentence built from the numbers above; no number appears that is not computed
```
Commands: `run kinematics [on <study>]`, `explain motion`, `path of <point|body>`, `track point <name> on <body> at
x,y,z`, `distance between <point> and <point>`, `plot <channel>`. Hub: the motion simulator draws path traces
(polylines, colour = speed) and shows the explanation and kinematics plots.

### S1 owns `opencae/assembly/motion_loads.py`, `opencae/engine/cmd_motionloads.py` (or the motion-loads branch of `run structural ... with motion loads`, registered under its own command names), `opencae/tests/test_motion_loads.py`

```python
def load_cases(project, mbd_study, result, time="peak", components="all") -> list[dict]
  # per component (rigid body) at the chosen instant (peak = instant of max |joint reaction| on that body):
  # support = the joint toward ground (its faces: cylindrical faces coaxial with the joint axis, else the faces
  # nearest the joint origin); loads = reactions of child joints (equal and opposite), applied loads, motor reaction
  # torque on the stator body's mount faces (the motor system's effect), gravity + inertial body load (−m·a);
  # equilibrium check: support reaction from FEA vs MBD parent-joint reaction (residual reported)
def make_studies(project, session, cases) -> list   # structural studies with TransferRecord-like provenance
def assembly_report(project, session, studies) -> Table  # component, load case, max vM MPa, SF, max disp mm,
  # equilibrium residual %, status, assumptions
def motor_impact(project, session, mbd_study, result) -> dict   # same palm case with vs without the motor's mass and
  # reaction torque: delta of max stress/displacement on the stator body
```
Commands: `run structural on <component|assembly> with motion loads [at peak|<t>]` (S1 registers the handler under
command name "run structural with motion loads" with that pattern; E1's plain `run` pattern must not shadow it — the
matcher prefers the pattern with more literal words), `motion loads [at ..]` (table of the load cases), `motor
impact`.

### U1 owns the GUI side: `opencae/ui/console2/*` (new console widget on the engine), `opencae/ui/motors_panel.py`, `opencae/ui/kinematics_panel.py`, `opencae/ui/assumptions_panel.py`, help generation from `REGISTRY` (`opencae/ui/help.py` may be extended), wiring through `install(main_window)` extension modules (the conductor adds them to `MainWindow.EXTENSIONS`), `opencae/tests/test_console2_ui.py`

Console 2.0: input with ghost-text syntax hint for the matched command, autocomplete popup from `Engine.complete`
(commands, then names), Up/Down history, multi-line paste runs a script, replies rendered with tables, assumption
chips ("assumed: material of palm = Al 6061 — change"), clickable next-step chips, questions answered by clicking a
choice, heavy commands appear in the Progress Monitor as jobs; `Ctrl+K` palette uses the same registry. Assumptions
panel (dock): list with change/confirm. Motion mode: "Motors" panel (pick a component in the tree/viewport → Assign
motor dialog showing the detected axis drawn in the viewport, rating fields with evidence status), "Kinematics" tab
(path traces in the 3D viewport coloured by speed, plots, explanation text, motor check verdict). Everything a button
does maps to an engine command shown in the console (the console echoes `# did: assign material ...`), so clicks
teach commands.

## Version separation (conductor)

`opencae.__version__ = "2.0.0"`; window title "OpenCAE Studio 2.0"; `OPENCAE_HOME` defaults to `~/.opencae2`
(first start copies `settings.json` from `~/.opencae` if present; nothing in `~/.opencae` is written); launcher
`launch_opencae2.bat`; installed to `E:\Calculix\OpenCAE-Studio-2.0` (1.0 folder untouched).

## Shared files (who edits what)

- `opencae/project/model.py` + `opencae/project/io.py` (schema v4, migration 3→4, `Project.assumptions`): E1 only.
- `opencae/assembly/model.py` (`Motor`, `Assembly.motors` with default `[]`, to_dict/from_dict): M1 only.
- `opencae/mbd/build.py`, `opencae/mbd/run.py`: M1 only (K1 and S1 read results, never edit these).
- `opencae/hub/motion.py`, `opencae/web/hub/motion.js`: K1 only.
- `opencae/ui/main_window.py`, `opencae/__init__.py`, `opencae/app/main.py`, launchers: conductor only.
- Each builder registers commands only in its own `opencae/engine/cmd_*.py`; `opencae/engine/__init__.py` imports them
  (conductor; use `opencae.engine.load_commands()` which imports every `cmd_*` module that exists).
