"""Material commands: assign material, define material, materials."""
from __future__ import annotations

from opencae.engine import resolve as R
from opencae.engine.assumptions import setter
from opencae.engine.core import CommandError, Reply, Table, command

DEFAULT_MATERIAL = "mat_al6061"      # documented default: Aluminium 6061-T6 (built-in library, example values)
PRINTED_MATERIAL = "mat_pla"         # when the project says it is 3D-printed
PRINTED_WORDS = ("print", "printed", "pla", "fdm", "3d-print", "filament")


def default_material(ctx) -> tuple:
    """(material, reason) of the documented default: Aluminium 6061-T6, or PLA when the project name or
    description says the part is printed."""
    p = ctx.project
    text = f"{p.name} {p.description}".lower()
    printed = any(w in text for w in PRINTED_WORDS)
    mid = PRINTED_MATERIAL if printed else DEFAULT_MATERIAL
    mat = next((m for m in R.material_pool(ctx.session) if m.id == mid), None)
    if mat is None:
        raise CommandError("The default material is missing from the library; assign a material yourself.")
    why = ("no material was assigned; the project says the part is printed, so PLA" if printed else
           "no material was assigned; a common structural default")
    return mat, why


def assign_everywhere(ctx, body_id: str, material) -> None:
    """Give the component this material in every study that analyses it (and in the active study, which carries
    it over to studies made later)."""
    p = ctx.project
    mat = R.use_material(ctx.session, material)
    for st in p.studies:
        if body_id in st.analysis_body_ids() or st.id == p.active_study or any(a.body == body_id
                                                                               for a in st.assignments):
            p.assign_material(body_id, mat.id, st)


def material_line(mat, us) -> str:
    bits = [f"E = {mat.youngs_modulus / 1e9:.4g} GPa", f"ν = {mat.poissons_ratio:g}"]
    if mat.density:
        bits.append(f"density {mat.density:g} kg/m³")
    bits.append(f"yield {mat.yield_strength / 1e6:.4g} MPa" if mat.yield_strength else
                "no yield strength (a safety factor cannot be evaluated)")
    return ", ".join(bits)


@command("assign material", "assign material {material} to {targets}",
         "Give components a material (from the project or the built-in library).",
         ["assign material aluminium to palm", "assign material steel to assembly",
          "assign material PLA to left finger and right finger"], "Materials",
         aliases=["set material {material} on {targets}", "material {material} to {targets}"],
         slots={"material": "material", "targets": "component"})
def cmd_assign_material(ctx, args, opts):
    targets = ctx.resolve(args["targets"])
    mat = R.resolve_material(ctx.session, args["material"], ctx.line)
    errs = mat.validate()
    if errs:
        raise CommandError(f"{mat.name} cannot be used: {errs[0]}")
    ctx.save_point("assign material")
    for t in targets:
        assign_everywhere(ctx, t.id, mat)
    over = ctx.ledger.override("material", bodies=[t.id for t in targets])
    names = ", ".join(t.name for t in targets)
    txt = f"{names}: material = {mat.name} ({material_line(mat, ctx.units)})."
    if mat.is_example:
        txt += " These are example handbook values; check them against your own material data."
    if over:
        txt += f" This replaces the assumed material ({', '.join(over)})."
    ctx.engine.emit("changed", "materials")
    return Reply(txt, chips=[f"run structural on {targets[0].name}"],
                 data={"material": mat.name, "material_id": mat.id, "targets": [t.name for t in targets],
                       "overridden": over})


@setter("material")
def _set_material(ctx, a, text: str):
    mat = R.resolve_material(ctx.session, text, ctx.line)
    for bid in a.data.get("bodies") or []:
        assign_everywhere(ctx, bid, mat)
    return mat.name


@command("define material", "define material {name}",
         "Create (or update) a material from its properties. E, nu and rho are required; nothing is guessed.",
         ["define material MyAlu E=70GPa nu=0.33 rho=2700 yield=250MPa",
          "define material Resin E=2.8e9 nu=0.38 rho=1180 k=0.2 alpha=6e-5"], "Materials",
         options={"E": "Young's modulus (Pa, or with a unit: 70GPa)", "nu": "Poisson's ratio",
                  "rho": "density in kg/m³", "yield": "yield strength (Pa or 250MPa), optional",
                  "k": "thermal conductivity W/(m·K), optional", "alpha": "thermal expansion 1/K, optional",
                  "cp": "specific heat J/(kg·K), optional"})
def cmd_define_material(ctx, args, opts):
    from opencae.project.model import Material
    name = args["name"].strip().strip("\"'")
    missing = [k for k in ("e", "nu", "rho") if k not in opts]
    if missing:
        label = {"e": "E (Young's modulus)", "nu": "nu (Poisson's ratio)", "rho": "rho (density)"}
        raise CommandError("A material needs " + ", ".join(label[k] for k in missing) + ". They are never "
                           f"guessed. Example: define material {name} E=70GPa nu=0.33 rho=2700 yield=250MPa")

    def num(key, dim=None, unit=""):
        v = str(opts[key]).replace("kg/m3", "").replace("kg/m³", "").replace("W/mK", "").replace("/K", "")
        if dim:
            return ctx.quantity(v, dim, unit)
        try:
            return float(v)
        except ValueError:
            raise CommandError(f"{key}={opts[key]} is not a number.")

    E = num("e", "pressure", "pa")
    mat = Material(name=name, youngs_modulus=E, poissons_ratio=num("nu"), density=num("rho"),
                   yield_strength=num("yield", "pressure", "pa") if "yield" in opts else None,
                   thermal_expansion=num("alpha") if "alpha" in opts else None,
                   thermal_conductivity=num("k") if "k" in opts else None,
                   specific_heat=num("cp") if "cp" in opts else None,
                   is_example=False, notes="Defined by command; values as given by the user.",
                   source="user (command console)")
    errs = mat.validate()
    if errs:
        raise CommandError(errs[0])
    ctx.save_point("define material")
    p = ctx.project
    old = next((m for m in p.materials if m.name.lower() == name.lower()), None)
    if old is not None:
        mat.id = old.id
        p.materials[p.materials.index(old)] = mat
    else:
        p.materials.append(mat)
    txt = f"{'Updated' if old is not None else 'Defined'} material {name} ({material_line(mat, ctx.units)})."
    ctx.engine.emit("changed", "materials")
    return Reply(txt, chips=[f"assign material {name} to assembly"],
                 data={"material": name, "material_id": mat.id, "E": E, "yield": mat.yield_strength})


@command("materials", "materials [{search}]", "List the materials (project and built-in library).",
         ["materials", "materials pla", "materials steel"], "Materials")
def cmd_materials(ctx, args, opts):
    own = {m.id for m in ctx.project.materials}
    words = (args.get("search") or "").lower().split()
    words = [R.MATERIAL_ALIASES.get(w, w) for w in words]
    rows = []
    for m in R.material_pool(ctx.session):
        hay = f"{m.name} {m.category} {m.id}".lower()
        if words and not all(w in hay for w in words):
            continue
        rows.append([m.name, m.youngs_modulus / 1e9, m.poissons_ratio, m.density,
                     m.yield_strength / 1e6 if m.yield_strength else None,
                     "project" if m.id in own else "library", "example values" if m.is_example else (m.source or "")[:40]])
    if not rows:
        raise CommandError(f"No material matches '{args.get('search')}'.", chips=["materials"])
    return Reply(f"{len(rows)} material{'s' if len(rows) != 1 else ''}. Library materials are added to the "
                 f"project when you assign them.", "info",
                 table=Table(["material", "E GPa", "ν", "density kg/m³", "yield MPa", "from", "data"], rows,
                             "Materials"),
                 chips=[f'assign material "{rows[0][0]}" to assembly'], data={"materials": [r[0] for r in rows]})
