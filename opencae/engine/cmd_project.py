"""Project commands: help, new, open, save, examples, import."""
from __future__ import annotations

from pathlib import Path

from opencae.engine import resolve as R
from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.engine import resolve_path
from opencae.ui.commands import grammar as G


def example_names() -> list:
    from opencae.examples.example_copy import examples_dir
    return sorted(p.stem for p in examples_dir().glob("*.ocae"))


def _after_open(ctx) -> None:
    eng = ctx.engine
    eng.undo.clear()
    eng.selection = []
    eng.view = {}
    eng.emit("changed", "project")


def describe_project(ctx) -> str:
    s = ctx.session
    comps = R.component_targets(s)
    p = s.project
    txt = f"{p.name}: {len(comps)} component{'s' if len(comps) != 1 else ''}"
    if comps:
        txt += " (" + ", ".join(t.name for t in comps[:6]) + (", …" if len(comps) > 6 else "") + ")"
    txt += f", {len(p.studies)} stud{'ies' if len(p.studies) != 1 else 'y'}, units {p.unit_system}"
    if p.assembly.joints:
        txt += f", {len(p.assembly.joints)} joint{'s' if len(p.assembly.joints) != 1 else ''}"
    if p.assumptions:
        live = [a for a in ctx.ledger.items if a.status == "assumed"]
        txt += f", {len(live)} open assumption{'s' if len(live) != 1 else ''}"
    return txt + "."


@command("help", ["help [{topic}]", "?"], "List the commands, or explain one.",
         ["help", "help assign material", "help run"], "Session")
def cmd_help(ctx, args, opts):
    return ctx.engine.help(args.get("topic"))


@command("new", "new [{name}]", "Start an empty project.", ["new", "new bracket study"], "Project",
         options={"units": "unit system: mm-N-s (default) or m-N-s"})
def cmd_new(ctx, args, opts):
    units = opts.get("units", "mm-N-s")
    from opencae.utilities.units import UNIT_SYSTEMS
    if units not in UNIT_SYSTEMS:
        raise CommandError(f"Unknown unit system '{units}'. Use one of: {', '.join(UNIT_SYSTEMS)}.")
    ctx.session.new(args.get("name") or "Untitled", units)
    _after_open(ctx)
    return Reply(f"New empty project '{ctx.project.name}' ({units}). Import geometry or open an example.",
                 chips=["examples", "import <file>"])


@command("open", "open {name}", "Open a project file (.ocae) or a bundled example by name.",
         ["open gripper", "open cantilever beam", "open C:/work/bracket.ocae"], "Project", slots={"name": "example"})
def cmd_open(ctx, args, opts):
    raw = ctx.rest(1) or args["name"]
    path = resolve_path(raw)
    note = ""
    if not path.exists() and path.suffix != ".ocae" and path.with_suffix(".ocae").exists():
        path = path.with_suffix(".ocae")
    if not path.exists():
        names = example_names()
        ents = [G.Entity(n.replace("_", " "), "example", n) for n in names]
        res = G.resolve(raw, ents)
        if res.entity is None:
            near = [e.id for e in (res.candidates or G.nearest(raw, ents, 4))]
            raise CommandError(f"There is no file or example called '{raw}'. Examples: {', '.join(names)}.",
                               chips=[f"open {n}" for n in near] or ["examples"])
        from opencae.examples.example_copy import copy_example
        path = copy_example(res.entity.id)
        note = f" (your own copy of the example, in {path.parent})"
    try:
        ctx.session.open(path)
    except Exception as exc:  # noqa: BLE001 - a bad file is reported in plain words
        raise CommandError(f"Could not open {path.name}: {exc}")
    _after_open(ctx)
    return Reply(f"Opened {path.name}{note}. " + describe_project(ctx),
                 chips=["list components", "list studies", "assumptions"],
                 data={"path": str(path), "project": ctx.project.name})


@command("save", "save [as {file}]", "Save the project (with its assumption ledger).",
         ["save", "save as C:/work/gripper_v2.ocae"], "Project", slots={"file": "file"})
def cmd_save(ctx, args, opts):
    target = None
    if args.get("as"):
        raw = ctx.rest(2) or args.get("file", "")
        if not raw:
            raise CommandError("Save as which file? For example: save as my_project.ocae")
        target = resolve_path(raw)
    try:
        path = ctx.session.save(target)
    except ValueError:
        raise CommandError("This project has no file yet. Use: save as <file>", chips=["save as project.ocae"])
    except OSError as exc:
        raise CommandError(f"Could not save: {exc}")
    return Reply(f"Saved {path}.", data={"path": str(path)})


@command("examples", "examples", "List the bundled example projects.", ["examples"], "Project")
def cmd_examples(ctx, args, opts):
    names = example_names()
    return Reply(f"{len(names)} bundled examples. Opening one makes your own copy; the shipped file is not "
                 f"changed.", "info", table=Table(["example", "open it with"], [[n, f"open {n}"] for n in names]),
                 chips=[f"open {n}" for n in names], data={"examples": names})


@command("import", "import {file}", "Import a CAD file (STEP, IGES, BREP, STL) as components.",
         ["import C:/cad/bracket.step", "import gripper.step split=no"], "Project", slots={"file": "file"},
         options={"split": "yes (default): one component per solid; no: one body",
                  "solid": "yes: convert an STL to a solid"})
def cmd_import(ctx, args, opts):
    raw = ctx.rest(1) or args["file"]
    raw = " ".join(w for w in raw.split() if not w.lower().startswith(("split=", "solid=")))
    path = resolve_path(raw)
    if not path.exists():
        raise CommandError(f"File not found: {path}")
    if path.suffix.lower() not in (".step", ".stp", ".iges", ".igs", ".brep", ".stl"):
        raise CommandError(f"'{path.suffix}' files cannot be imported. Use STEP, IGES, BREP or STL.")
    split = str(opts.get("split", "yes")).lower() not in ("no", "false", "0", "off")
    solid = str(opts.get("solid", "no")).lower() in ("yes", "true", "1", "on")
    ctx.save_point(f"import {path.name}")
    before = set(ctx.session.bodies)
    try:
        f = ctx.session.import_geometry(path, to_solid=solid, split=split)
    except Exception as exc:  # noqa: BLE001
        raise CommandError(f"Could not import {path.name}: {exc}")
    err = ctx.session.regen.errors.get(f.id)
    if err:
        raise CommandError(f"Could not import {path.name}: {err}")
    new = [ctx.session.bodies[b] for b in ctx.session.regen.order if b not in before]
    ctx.engine.emit("changed", "geometry")
    not_solid = [b.name for b in new if b.kind != "solid"]
    txt = f"Imported {path.name}: {len(new)} component{'s' if len(new) != 1 else ''}" + \
          (" (" + ", ".join(b.name for b in new[:8]) + ")" if new else "") + "."
    if not_solid:
        txt += (f" {', '.join(not_solid[:4])} {'is' if len(not_solid) == 1 else 'are'} a triangle surface, not an "
                f"exact solid, and cannot be meshed for analysis (import with solid=yes to convert).")
    return Reply(txt, "warn" if not_solid else "ok", chips=["list components"],
                 data={"components": [b.name for b in new], "feature": f.id})
