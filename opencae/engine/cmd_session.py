"""Session commands: the assumption ledger, undo/redo, history, scripts, recording, set/get."""
from __future__ import annotations

from opencae.engine import services
from opencae.engine.assumptions import MODES, SETTERS
from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.engine import resolve_path
from opencae.ui.commands import grammar as G


# ------------------------------------------------------------------------------------------------ assumptions
def assumptions_table(ctx) -> Table:
    rows = [[a.id, a.topic, a.target, f"{a.value}{(' ' + a.unit) if a.unit else ''}", a.status, a.reason, a.command]
            for a in ctx.ledger.items]
    return Table(["id", "what", "of", "value", "status", "why", "needed by"], rows, "Assumptions")


@command("assumptions", ["assumptions", "list assumptions"], "Everything that was assumed because it was not "
         "given, with the reason and the command that needed it.", ["assumptions"], "Assumptions")
def cmd_assumptions(ctx, args, opts):
    items = ctx.ledger.items
    live = [a for a in items if a.status == "assumed"]
    mode = ctx.engine.assume_mode
    if not items:
        return Reply(f"Nothing has been assumed. (Mode: assume {mode}.)", "info",
                     chips=["assume ask", "assume off"], data={"assumptions": [], "mode": mode})
    txt = (f"{len(items)} assumption{'s' if len(items) != 1 else ''}, {len(live)} still open "
           f"(results that use them are conditional). Mode: assume {mode}.")
    chips = [f"confirm assumption {a.id}" for a in live[:3]] + [f"change assumption {a.id} to <value>"
                                                                 for a in live[:2]]
    return Reply(txt, "info", table=assumptions_table(ctx), chips=chips,
                 data={"assumptions": [a.to_dict() for a in items], "open": [a.id for a in live], "mode": mode})


@command("assume", "assume {mode}", "How missing inputs are handled: auto (assume the documented default and "
         "list it), ask (stop with a question) or off (stop and name the missing input).",
         ["assume auto", "assume ask", "assume off"], "Assumptions", slots={"mode": "mode"})
def cmd_assume(ctx, args, opts):
    mode = args["mode"].strip().lower()
    if mode not in MODES:
        raise CommandError("Write: assume auto, assume ask or assume off.", chips=[f"assume {m}" for m in MODES])
    ctx.engine.assume_mode = mode
    what = {"auto": "missing inputs get the documented default, recorded and listed in every reply",
            "ask": "a command that lacks an input stops with a question",
            "off": "a command that lacks an input stops and names it; nothing is assumed"}[mode]
    return Reply(f"Assumptions: {mode} ({what}).", data={"mode": mode})


def _get(ctx, aid: str):
    a = ctx.ledger.get(aid)
    if a is None:
        ids = [x.id for x in ctx.ledger.items]
        raise CommandError(f"There is no assumption {aid}. " + (f"There are: {', '.join(ids)}." if ids else
                                                                 "Nothing has been assumed."),
                           chips=["assumptions"])
    return a


@command("confirm assumption", "confirm assumption {id}", "Accept an assumption as your own decision; results "
         "are then no longer conditional on it.", ["confirm assumption A1", "confirm assumption all"],
         "Assumptions", slots={"id": "assumption"})
def cmd_confirm(ctx, args, opts):
    key = args["id"].strip()
    todo = [a for a in ctx.ledger.items if a.status == "assumed"] if key.lower() == "all" else [_get(ctx, key)]
    if not todo:
        return Reply("There is no open assumption to confirm.", "info")
    ctx.save_point("confirm assumption")
    for a in todo:
        ctx.ledger.set_status(a.id, "confirmed")
    _refresh_notes(ctx)
    ctx.engine.emit("changed", "assumptions")
    return Reply("Confirmed: " + "; ".join(f"{a.id} ({a.topic} of {a.target} = {a.value})" for a in todo) + ".",
                 chips=["assumptions"], data={"confirmed": [a.id for a in todo]})


@command("change assumption", "change assumption {id} to {value}", "Replace an assumed value with yours; it is "
         "applied the same way as the command that gives that input. Affected results become out of date.",
         ["change assumption A1 to steel", "change assumption A2 to fine", "change assumption A3 to face 2"],
         "Assumptions", slots={"id": "assumption"})
def cmd_change(ctx, args, opts):
    a = _get(ctx, args["id"].strip())
    fn = SETTERS.get(a.topic)
    if fn is None:
        raise CommandError(f"{a.id} ({a.topic}) cannot be changed here; give that input with its own command.")
    ctx.save_point(f"change assumption {a.id}")
    old = a.value
    new = fn(ctx, a, args["value"].strip())
    a = ctx.ledger.get(a.id) or a
    a.value, a.status = new, "overridden"
    a.reason = (a.reason + f"; changed by you from {old}").lstrip("; ")
    ctx.ledger.update(a)
    _refresh_notes(ctx)
    ctx.engine.emit("changed", "assumptions")
    return Reply(f"{a.id}: {a.topic} of {a.target} is now {new}{(' ' + a.unit) if a.unit else ''} (was {old}). "
                 f"It is your value now, no longer an assumption. Results that used it are out of date: run again.",
                 chips=["assumptions", "results"], data={"id": a.id, "old": old, "new": new, "topic": a.topic})


@command("clear assumptions", "clear assumptions", "Empty the assumption ledger (the values stay in the model "
         "as they are; they are simply no longer marked as assumed).", ["clear assumptions"], "Assumptions")
def cmd_clear(ctx, args, opts):
    ctx.save_point("clear assumptions")
    n = ctx.ledger.clear()
    _refresh_notes(ctx)
    ctx.engine.emit("changed", "assumptions")
    return Reply(f"Removed {n} assumption record{'s' if n != 1 else ''}. The model itself is unchanged.",
                 data={"cleared": n})


def _refresh_notes(ctx) -> None:
    from opencae.engine.engine import note_conditional
    for st in ctx.project.studies:
        if st.results.completed or "Conditional result" in (st.notes or ""):
            note_conditional(st, ctx.conditional(st))


# ------------------------------------------------------------------------------------------------ undo / history
def _restore(ctx, project) -> None:
    s = ctx.session
    s.project = project
    s.reload_derived()
    ctx.engine.selection = [b for b in ctx.engine.selection if b in s.bodies]
    ctx.engine.emit("changed", "project")


@command("undo", "undo", "Take back the last change made by a command.", ["undo"], "Session")
def cmd_undo(ctx, args, opts):
    u = ctx.engine.undo
    if not u.can_undo():
        return Reply("There is nothing to undo.", "info")
    what = u.undo_text()
    _restore(ctx, u.undo(ctx.project))
    return Reply(f"Undone: {what}.", chips=["redo"], data={"undone": what})


@command("redo", "redo", "Do again what undo took back.", ["redo"], "Session")
def cmd_redo(ctx, args, opts):
    u = ctx.engine.undo
    if not u.can_redo():
        return Reply("There is nothing to redo.", "info")
    what = u.redo_text()
    _restore(ctx, u.redo(ctx.project))
    return Reply(f"Redone: {what}.", chips=["undo"], data={"redone": what})


@command("history", "history", "The commands typed in this session.", ["history"], "Session")
def cmd_history(ctx, args, opts):
    lines = [h for h in ctx.engine.history[:-1]]
    if not lines:
        return Reply("No earlier commands in this session.", "info", data={"history": []})
    return Reply(f"{len(lines)} earlier command{'s' if len(lines) != 1 else ''}.", "info",
                 table=Table(["#", "command"], [[i + 1, h] for i, h in enumerate(lines)], "History"),
                 chips=lines[-3:], data={"history": lines})


@command("script", "script {file}", "Run the commands of a text file (one per line, # starts a comment). "
         "Stops at the first error or question.", ["script C:/work/gripper_check.ocmd"], "Session",
         options={"keep_going": "yes = do not stop at errors"}, slots={"file": "file"})
def cmd_script(ctx, args, opts):
    raw = " ".join(w for w in (ctx.rest(1) or args["file"]).split() if not w.lower().startswith("keep_going="))
    path = resolve_path(raw)
    if not path.exists():
        raise CommandError(f"Script not found: {path}")
    stop = str(opts.get("keep_going", "no")).lower() not in ("yes", "true", "1")
    replies = ctx.engine.execute_script(path.read_text(encoding="utf-8"), stop_on_error=stop)
    rows = [[i + 1, r.data.get("line", ""), r.kind, r.text.splitlines()[0][:110] if r.text else ""]
            for i, r in enumerate(replies)]
    bad = [r for r in replies if not r.ok]
    made = [a for r in replies for a in r.assumptions]
    txt = f"Script {path.name}: {len(replies)} command{'s' if len(replies) != 1 else ''} run"
    txt += f", stopped at line {len(replies)}: {bad[0].text}" if bad and stop else \
        (f", {len(bad)} with problems" if bad else ", all fine")
    rep = Reply(txt + ".", "err" if bad else "ok", table=Table(["#", "command", "result", "reply"], rows, path.name),
                data={"replies": [r.to_dict() for r in replies], "failed": len(bad)})
    rep.assumptions = made
    if bad and bad[0].kind == "question":
        rep.choices = list(bad[0].choices)
    return rep


@command("record", ["record start {file}", "record stop"], "Write the commands you type to a script file, to "
         "run them again later with: script <file>.", ["record start C:/work/session.ocmd", "record stop"],
         "Session", slots={"file": "file"})
def cmd_record(ctx, args, opts):
    eng = ctx.engine
    verb = ctx.line.split()[1].lower()
    if verb == "start":
        if eng.recording is not None:
            raise CommandError(f"Already recording to {eng.recording['file']}. Stop it first: record stop")
        path = resolve_path(ctx.rest(2) or args.get("file", ""))
        eng.recording = {"file": path, "lines": []}
        return Reply(f"Recording commands to {path}. End with: record stop", chips=["record stop"],
                     data={"file": str(path)})
    if eng.recording is None:
        return Reply("Nothing is being recorded.", "info", chips=["record start session.ocmd"])
    rec, eng.recording = eng.recording, None
    path = rec["file"]
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("# OpenCAE Studio command script\n" + "\n".join(rec["lines"]) + "\n", encoding="utf-8")
    except OSError as exc:
        raise CommandError(f"The script could not be written: {exc}")
    return Reply(f"Recorded {len(rec['lines'])} command{'s' if len(rec['lines']) != 1 else ''} to {path}.",
                 chips=[f"script {path}"], data={"file": str(path), "lines": list(rec["lines"])})


# ------------------------------------------------------------------------------------------------ set / get
SETTINGS = {"assume": "how missing inputs are handled: auto, ask, off",
            "threads": "solver threads of the active study",
            "modes": "number of modes of the active modal study",
            "mesh": "mesh density of the active study: coarse, medium, fine or a size",
            "units": "unit system of the project (read only once geometry exists)"}


def _parameter(ctx, name: str):
    ents = services.discover_parameters(ctx.session)
    res = G.resolve(name, ents)
    if res.entity is not None:
        return res.entity
    if res.ambiguous:
        raise CommandError(f"'{name}' fits several parameters: {', '.join(e.name for e in res.candidates)}.",
                           chips=[f"get {e.name}" for e in res.candidates[:4]])
    return None


def _split_param(text: str) -> tuple:
    words = text.split()
    low = [w.lower() for w in words]
    if "to" in low:
        k = len(low) - 1 - low[::-1].index("to")
        return " ".join(words[:k]), " ".join(words[k + 1:])
    if len(words) >= 3 and G.is_unit(words[-1]) and G.parse_quantity(words[-2]) is not None:
        return " ".join(words[:-2]), " ".join(words[-2:])
    return " ".join(words[:-1]), words[-1] if words else ""


@command("set", "set {rest}", "Change a setting (assume, threads, modes, mesh) or a geometry dimension "
         "(for example a thickness).", ["set finger thickness to 3 mm", "set threads 4", "set mesh coarse",
                                        "set assume ask"], "Session")
def cmd_set(ctx, args, opts):
    name, value = _split_param(args["rest"])
    if not name or not value:
        raise CommandError("Write: set <setting or dimension> <value>. See them with: get")
    key = name.lower()
    s, st = ctx.session, ctx.session.study
    if key == "assume":
        return cmd_assume(ctx, {"mode": value}, opts)
    if key == "threads":
        try:
            n = int(value)
        except ValueError:
            n = 0
        if not 1 <= n <= 64:
            raise CommandError("threads must be a whole number from 1 to 64.")
        ctx.save_point("set threads")
        for x in ctx.project.studies:
            x.analysis.threads = n
        return Reply(f"Solver threads = {n} (all studies).", data={"threads": n})
    if key == "modes":
        try:
            n = int(value)
        except ValueError:
            n = 0
        if not 1 <= n <= 200 or st.analysis.analysis_type != "modal":
            raise CommandError("modes needs a whole number from 1 to 200, and the active study must be a modal "
                               "study (or use: run modal on <component> modes=<n>).")
        ctx.save_point("set modes")
        st.analysis.n_modes = n
        ctx.ledger.override("modes", study=st.id)
        return Reply(f"{st.name}: {n} modes.", data={"modes": n})
    if key == "mesh":
        from opencae.engine.cmd_mesh import apply_mesh
        if st.analysis.analysis_type == "mbd":
            raise CommandError("The active study is a motion study and has no mesh. Use: assign mesh "
                               f"{value} to <component>")
        ctx.save_point("set mesh")
        size, level = apply_mesh(ctx, st, value)
        ctx.ledger.override("mesh", study=st.id)
        return Reply(f"{st.name}: mesh {level}, element size {size:g} {ctx.units.length}.",
                     data={"size": size, "level": level})
    if key == "units":
        raise CommandError("The unit system is chosen when the project is made: new <name> units=m-N-s")
    ent = _parameter(ctx, name)
    if ent is None:
        ents = services.discover_parameters(s)
        near = [e.name for e in G.nearest(name, ents, 4)]
        raise CommandError(f"There is no setting or dimension called '{name}'. Settings: {', '.join(SETTINGS)}."
                           + (f" Dimensions like: {', '.join(near)}." if near else ""),
                           chips=[f"get {n}" for n in near] or ["get"])
    q = G.parse_quantity(value)
    if q is None or (q.unit and q.dim != "length"):
        raise CommandError(f"'{value}' is not a length. Write it like 3mm.")
    v = q.to(ctx.units.length) if q.unit else q.value
    if v <= 0:
        raise CommandError("A dimension must be greater than zero.")
    old = float(ent.data.get("value", 0.0))
    ctx.save_point(f"set {ent.name}")
    services.set_parameter(s, ent, float(v))
    errs = list(s.regen.errors.values())
    if errs:
        services.set_parameter(s, ent, old)
        raise CommandError(f"{ent.name} = {v:g} does not give valid geometry ({errs[0]}); it was left at {old:g}.")
    n = sum(services.rebind_references(s, x) for x in ctx.project.studies)
    ctx.engine.emit("changed", "geometry")
    return Reply(f"{ent.name} = {v:g} {ctx.units.length} (was {old:g}). Meshes and results of the changed parts "
                 f"are out of date; run again." + (f" {n} support/load faces were kept on the same faces."
                                                   if n else ""),
                 chips=["results", "status"], data={"parameter": ent.name, "value": float(v), "old": old})


@command("get", "get [{param}]", "Show a setting or a geometry dimension (or all of them).",
         ["get", "get finger thickness", "get assume"], "Session")
def cmd_get(ctx, args, opts):
    s, st = ctx.session, ctx.session.study
    name = args.get("param") if isinstance(args.get("param"), str) else ""
    values = {"assume": ctx.engine.assume_mode, "threads": st.analysis.threads, "modes": st.analysis.n_modes,
              "mesh": f"{st.mesh_settings.size_max:g} {ctx.units.length}" if st.mesh_settings.size_max > 0
              else "automatic", "units": ctx.project.unit_system}
    if not name:
        rows = [[k, str(values[k]), SETTINGS[k]] for k in SETTINGS]
        rows += [[e.name, f"{e.data['value']:g} {e.data['unit']}", "geometry dimension"]
                 for e in services.discover_parameters(s)]
        return Reply(f"{len(rows)} settings and dimensions.", "info",
                     table=Table(["name", "value", "what"], rows, "Settings and dimensions"),
                     data={"values": {r[0]: r[1] for r in rows}})
    if name.lower() in values:
        return Reply(f"{name.lower()} = {values[name.lower()]} ({SETTINGS[name.lower()]}).", "info",
                     data={"name": name.lower(), "value": values[name.lower()]})
    ent = _parameter(ctx, name)
    if ent is None:
        raise CommandError(f"There is no setting or dimension called '{name}'. See all with: get", chips=["get"])
    return Reply(f"{ent.name} = {ent.data['value']:g} {ent.data['unit']}.", "info",
                 data={"name": ent.name, "value": float(ent.data["value"]), "unit": ent.data["unit"]})
