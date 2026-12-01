"""The headless command engine: ``Engine.execute("assign material aluminium to palm") -> Reply``.

The console (GUI), ``opencae do`` / ``opencae script`` (CLI), command scripts and the tests all call this one class,
so a command behaves the same everywhere. No Qt imports. See ``opencae.engine.core`` for the command registry and
``plans/2026-11-27-studio-2/contract.md`` for the contract.
"""
from __future__ import annotations

import logging
import re
from pathlib import Path
from typing import Any, Callable, Optional

from opencae.engine import core, resolve as R
from opencae.engine.assumptions import MODES, AssumptionLedger, conditional_label
from opencae.engine.core import REGISTRY, CommandError, NeedInput, Reply, Table, Target
from opencae.engine.runner import HeadlessRunner, Job
from opencae.engine.services import STRUCTURAL_SUPPORTS, carry_material, find_study

log = logging.getLogger("opencae.engine")

ANALYSIS_TYPE = {"structural": "linear_static", "thermal": "thermal_steady", "modal": "modal",
                 "fluid": "cfd_incompressible", "motion": "mbd"}
ANALYSIS_OF_TYPE = {"linear_static": "structural", "thermal_steady": "thermal", "thermal_transient": "thermal",
                    "modal": "modal", "cfd_incompressible": "fluid", "mbd": "motion", "buckling": "buckling",
                    "thermal_stress": "structural"}
# mesh density words: element size = bounding-box diagonal / divisions (medium is the documented default)
MESH_DIVISIONS = {"coarse": 12, "medium": 25, "fine": 50}
SLOT_KINDS = {"target": "component", "targets": "component", "component": "component", "material": "material",
              "study": "study", "analysis": "analysis", "field": "field", "level": "level", "joint": "joint",
              "motor": "motor", "id": "assumption", "mode": "mode", "name": "example", "what": "list"}
FIELDS = ("stress", "displacement", "strain", "temperature", "frequency", "velocity", "pressure", "mesh", "results")
LISTS = ("components", "bodies", "materials", "studies", "assumptions", "jobs", "joints", "motors", "examples",
         "loads")


class Ctx:
    """What a command handler gets: the engine, the session and the helpers that keep commands short."""

    def __init__(self, engine: "Engine", line: str = "", command=None):
        self.engine = engine
        self.line = line
        self.command = command
        self.made: list = []          # assumptions made by this command
        self.notes: list = []         # extra plain-word remarks for the reply

    # ---- shortcuts
    @property
    def session(self):
        return self.engine.session

    @property
    def project(self):
        return self.engine.session.project

    @property
    def ledger(self) -> AssumptionLedger:
        return self.engine.ledger

    @property
    def runner(self):
        return self.engine.runner

    @property
    def units(self):
        return self.engine.session.units

    # ---- names
    def resolve(self, text: str, kinds=("component", "assembly", "all")) -> list:
        """Targets named by ``text``. "assembly" / "all" / "everything" (or the project name) -> every analysis
        body; names are case-insensitive and fuzzy ("left fingr"); several names may be joined by "," or "and";
        an ambiguous name stops with a question (``NeedInput`` with the complete commands as choices); an unknown
        name is a ``CommandError`` with the closest names as chips."""
        return R.resolve_targets(self.session, text, kinds, self.line, self.engine.selection)

    def one(self, text: str, kinds=("component",)) -> Target:
        ts = self.resolve(text, kinds)
        if len(ts) != 1:
            raise CommandError(f"'{text}' names {len(ts)} things; this command needs exactly one.",
                               chips=[R._swap(self.line, text, t.name) for t in ts[:4]])
        return ts[0]

    def material(self, text: str):
        return R.use_material(self.session, R.resolve_material(self.session, text, self.line))

    def body(self, target: Target):
        b = self.session.bodies.get(target.id)
        if b is None:
            raise CommandError(f"The geometry of {target.name} is not available.")
        return b

    def rest(self, n_words: int) -> str:
        """The raw text of the line after its first ``n_words`` words (file paths keep their backslashes)."""
        parts = self.line.strip().split(None, n_words)
        return parts[n_words].strip().strip("\"'") if len(parts) > n_words else ""

    # ---- quantities
    def quantity(self, text, dimension: str, default_unit: str) -> float:
        """"2mm", "0.6Nm", "30deg", "300rpm" -> the value in ``default_unit`` (a bare number is in that unit)."""
        return R.quantity(text, dimension, default_unit)

    # ---- assumptions
    def assume(self, topic: str, target: str, value, unit: str, reason: str, choices: Optional[list] = None, *,
               data: Optional[dict] = None, question: str = ""):
        """A value the person did not give. ``auto``: the documented default is used, recorded in the ledger and
        listed in the reply. ``ask``: the command stops with a question (``choices`` = commands that answer it).
        ``off``: the command stops and names the missing input. An assumption that is already recorded for the same
        thing is used again (with its current value) instead of being recorded twice."""
        data = dict(data or {})
        old = self.ledger.find(topic, target, data.get("study") or "")
        if old is not None:
            return old.value
        mode = self.engine.assume_mode
        what = f"{topic} of {target}" if target else topic
        if mode != "auto":
            q = question or f"What should the {what} be? The usual default is {value}{(' ' + unit) if unit else ''}."
            exc = NeedInput(q, list(choices or []), missing=what)
            exc.kind = "assume"
            exc.default = value
            raise exc
        a = self.ledger.add(topic, target, value, unit, reason, self.line, data)
        self.made.append(a)
        return value

    def require(self, what: str, question: str, choices: Optional[list] = None):
        """An input that is never assumed (a load, a heat input): always a question."""
        exc = NeedInput(question, list(choices or []), missing=what)
        exc.kind = "required"
        raise exc

    def conditional(self, study) -> list:
        """The live assumptions a result of ``study`` depends on."""
        return self.ledger.active_for(study.id, study.analysis_body_ids())

    # ---- undo
    def save_point(self, label: str) -> None:
        """Undo snapshot of the project before a change (``undo`` restores it)."""
        self.engine.undo.push(label, self.project)

    # ---- studies
    def study_name(self, analysis: str, targets: list) -> str:
        comps = R.component_targets(self.session)
        if len(targets) == 1:
            what = targets[0].name
        elif len(targets) >= len(comps):
            what = "assembly"
        else:
            what = " + ".join(t.name for t in targets) if len(targets) <= 3 else f"{len(targets)} components"
        return f"{analysis} – {what}"

    def study_for(self, analysis: str, targets: list, create: bool = True, prefer_active: bool = False,
                  activate: bool = False):
        """The study of this analysis on these components (found, or created as "<analysis> – <component>" with
        the material and mesh settings the component already has elsewhere). Returns (study, created)."""
        s, p = self.session, self.project
        ids = [t.id for t in targets]
        atype = ANALYSIS_TYPE[analysis]
        st = find_study(p, atype, ids)
        if st is None and prefer_active and p.study.analysis.analysis_type == atype and \
                set(ids) <= set(p.study.analysis_body_ids()):
            st = p.study
        created = False
        if st is None:
            if not create:
                return None, False
            st = s.new_study(self.study_name(analysis, targets), atype, ids, activate=False)
            created = True
            carry_material(p, st, ids)
            for other in p.studies:      # same bodies elsewhere: keep the mesh density the person chose there
                if other is not st and sorted(other.analysis_body_ids()) == sorted(ids) and \
                        other.mesh_settings.size_max > 0 and not other.analysis.analysis_type.startswith("cfd"):
                    st.mesh_settings.size_max = other.mesh_settings.size_max
                    st.mesh_settings.element_order = other.mesh_settings.element_order
                    st.mesh_settings.curvature_points = other.mesh_settings.curvature_points
                    break
        if activate and p.active_study != st.id:
            s.set_active_study(st.id)
        return st, created

    def sibling(self, study, analysis: str):
        """Another study of ``analysis`` on the same bodies (e.g. the structural study whose supports a modal run
        should reuse)."""
        return find_study(self.project, ANALYSIS_TYPE[analysis], study.analysis_body_ids())

    def supports(self, study) -> list:
        return [c for c in study.constraints if not c.suppressed and c.kind in STRUCTURAL_SUPPORTS]

    # ---- heavy work
    def run(self, title: str, work: Callable[[Job], Any], finish: Callable[[Job], Reply], kind: str = "",
            study: str = "") -> Reply:
        """Start heavy work through the runner. Headless: returns ``finish(job)`` when it is done. GUI runner:
        returns a ``running`` reply now; ``finish(job)`` is delivered later through ``Engine.post``."""
        eng = self.engine
        made = self.made

        def done(job: Job) -> None:
            if state["sync"]:
                return
            try:
                rep = finish(job)
            except Exception as exc:  # noqa: BLE001
                log.exception("follow-up of %s failed", title)
                rep = Reply(f"{title} ended, but its summary failed: {exc}", "err")
            rep.job = job.to_dict()
            eng.post(rep)

        state = {"sync": True}
        job = eng.runner.submit(title, work, kind=kind, study=study, on_done=done)
        if job.finished:
            rep = finish(job)
            rep.job = job.to_dict()
            return rep
        state["sync"] = False
        return Reply(f"{title} started (job {job.id}).", "running", job=job.to_dict(), assumptions=list(made),
                     chips=["status", "stop"])


class Engine:
    def __init__(self, session=None, assume: str = "auto", runner=None):
        from opencae.engine import load_commands
        load_commands()
        if session is None:
            from opencae.app.session import Session
            session = Session()
        if assume not in MODES:
            raise ValueError(f"assume must be one of {', '.join(MODES)}")
        from opencae.project.undo import UndoStack
        self.session = session
        self.assume_mode = assume
        self.runner = runner if runner is not None else HeadlessRunner()
        self.history: list = []
        self.ledger = AssumptionLedger(lambda: self.session.project)
        self.undo = UndoStack()
        self.selection: list = []          # body ids chosen with ``select``
        self.view: dict = {}               # what ``show`` asked to display (the GUI follows it)
        self.params: dict = {}             # session values set with ``set`` that have no place in the project
        self.listeners: list = []          # callables(event: str, payload) - "executed", "reply", "changed"
        self.recording: Optional[dict] = None   # {"file": Path, "lines": [...]} while ``record start`` is active
        self._depth = 0

    # ---------------------------------------------------------------- events
    def emit(self, event: str, payload=None) -> None:
        for fn in list(self.listeners):
            try:
                fn(event, payload)
            except Exception:  # noqa: BLE001 - one broken listener never stops a command
                log.exception("engine listener failed")

    def post(self, reply: Reply) -> None:
        """Deliver a reply that arrives after its command returned (the end of a background job)."""
        self.emit("reply", reply)

    # ---------------------------------------------------------------- execute
    def execute(self, line: str) -> Reply:
        """Run one command line. Never raises: every failure is a ``Reply(kind="err")`` in plain words."""
        try:
            return self._execute(line)
        except Exception as exc:  # noqa: BLE001 - last line of defence
            log.exception("engine failure on %r", line)
            return Reply(f"The command could not be run ({type(exc).__name__}: {exc}).", "err",
                         data={"line": line})

    def _execute(self, line: str) -> Reply:
        text = (line or "").strip()
        if not text or text.startswith("#"):
            return Reply("", "info", data={"line": text, "skipped": True})
        if self._depth == 0:
            self.history.append(text)
        cmd, args, opts = core.match_command(text)
        if cmd is None:
            fix = core.correct(text)
            if fix:
                return Reply(f"I do not know '{text}'. Did you mean: {fix} ?", "err", chips=[fix, "help"],
                             data={"line": text, "suggestions": [fix]})
            near = [core.friendly(p) for p in core.suggest(text)]
            return Reply(f"I do not know the command '{text}'. Type help for the list."
                         + (" Closest: " + "; ".join(near[:3]) + "." if near else ""), "err",
                         chips=["help"], data={"line": text, "suggestions": near})
        ctx = Ctx(self, text, cmd)
        before = self.session.project.clone()
        self._depth += 1
        try:
            reply = cmd.handler(ctx, args, opts)
            if reply is None:
                reply = Reply("Done.")
        except NeedInput as q:
            self._rollback(before)
            ctx.made = []
            reply = self._question(q, text)
        except CommandError as e:
            reply = Reply(str(e), "err", chips=list(e.chips))
        except Exception as exc:  # noqa: BLE001 - reported, never hidden
            log.exception("command %r failed", text)
            reply = Reply(f"'{cmd.name}' failed: {type(exc).__name__}: {exc}", "err")
        finally:
            self._depth -= 1
        for a in ctx.made:
            if all(getattr(x, "id", None) != a.id for x in reply.assumptions):
                reply.assumptions.append(a)
        if ctx.notes:
            reply.text = (reply.text + "\n" + "\n".join(ctx.notes)).strip()
        reply.data.setdefault("command", cmd.name)
        reply.data.setdefault("line", text)
        if self._depth == 0:
            if self.recording is not None and cmd.name != "record":
                self.recording["lines"].append(text)
            self.emit("executed", {"line": text, "reply": reply})
        return reply

    def _question(self, q: NeedInput, line: str) -> Reply:
        kind = getattr(q, "kind", "ambiguous")
        data = {"missing": q.missing, "retry": line, "why": kind}
        if hasattr(q, "default"):
            data["default"] = q.default
        if self.assume_mode == "off" and kind in ("assume", "required"):
            return Reply(f"Missing input: {q.missing}. Assumptions are off, so nothing was assumed and nothing "
                         f"was run. Give it, then repeat the command.", "err", chips=list(q.choices), data=data)
        return Reply(q.question, "question", choices=list(q.choices), data=data)

    def _rollback(self, before) -> None:
        """A command that stopped with a question leaves the project as it was."""
        s = self.session
        from dataclasses import asdict
        if asdict(before) == asdict(s.project):      # nothing was changed: keep the same project object
            return
        geo_changed = before.geometry.revision_hash() != s.project.geometry.revision_hash()
        active = before.active_study
        s.project = before
        keep = {st.id for st in before.studies}
        for sid in [k for k in s._derived if k not in keep]:
            s._derived.pop(sid, None)
        if geo_changed:
            s.regenerate()
        if active not in s._derived:
            try:
                s.set_active_study(active)
            except Exception:  # noqa: BLE001
                log.exception("could not reload the active study after a rollback")

    def execute_script(self, text: str, stop_on_error: bool = True) -> list:
        """Run a script: one command per line, ``#`` starts a comment. Returns the reply of every command run.
        With ``stop_on_error`` the script stops at the first reply that is an error or a question."""
        out = []
        for raw in text.splitlines():
            line = "" if raw.lstrip().startswith("#") else re.sub(r"\s#\s.*$", "", raw).strip()
            if not line:
                continue
            rep = self.execute(line)
            out.append(rep)
            if stop_on_error and not rep.ok:
                break
        return out

    # ---------------------------------------------------------------- help
    def help(self, name: Optional[str] = None) -> Reply:
        """Help generated from the registry: every command (grouped), or one command in detail."""
        if not name:
            rows = sorted(((c.group, core.friendly(c.syntax), c.summary) for c in REGISTRY.values()),
                          key=lambda r: (_GROUP_ORDER.get(r[0], 99), r[0], r[1]))
            return Reply(f"{len(rows)} commands. Type help <command> for the details and examples. Anything "
                         f"missing is assumed (see: assumptions) unless you turn that off (assume off).", "info",
                         table=Table(["group", "command", "what it does"], [list(r) for r in rows], "Commands"),
                         chips=["examples", "assumptions"], data={"commands": sorted(REGISTRY)})
        key = " ".join(name.lower().split())
        cmd = REGISTRY.get(key)
        if cmd is None:
            hits = [c for c in REGISTRY.values() if c.name.startswith(key) or key in c.name
                    or key == core.literal_words(c.syntax)[0]]
            if len(hits) > 1:
                return Reply(f"{len(hits)} commands match '{name}'.", "info",
                             table=Table(["command", "what it does"], [[core.friendly(c.syntax), c.summary]
                                                                        for c in hits]),
                             chips=[f"help {c.name}" for c in hits[:6]])
            cmd = hits[0] if hits else None
        if cmd is None:
            near = core.suggest(name)
            return Reply(f"There is no command '{name}'.", "err", chips=["help"] + [f"help {n}" for n in near[:3]])
        lines = [core.friendly(cmd.syntax), cmd.summary]
        if len(cmd.patterns) > 1:
            lines.append("Also: " + " | ".join(core.friendly(p) for p in cmd.patterns[1:]))
        if cmd.options:
            lines.append("Options: " + "; ".join(f"{k}=… {v}" for k, v in cmd.options.items()))
        if cmd.examples:
            lines.append("Examples: " + " | ".join(cmd.examples))
        if cmd.heavy:
            lines.append("This starts a mesher or solver (it runs as a job).")
        return Reply("\n".join(lines), "info", chips=list(cmd.examples[:3]),
                     data={"name": cmd.name, "syntax": cmd.syntax, "examples": list(cmd.examples),
                           "options": dict(cmd.options), "group": cmd.group})

    # ---------------------------------------------------------------- autocomplete
    def slot_values(self, kind: str) -> list:
        s = self.session
        try:
            if kind == "component":
                return [t.name for t in R.component_targets(s)] + ["assembly"]
            if kind == "material":
                return [m.name for m in R.material_pool(s)]
            if kind == "study":
                return [st.name for st in s.project.studies]
            if kind == "joint":
                return [t.name for t in R.joint_targets(s)]
            if kind == "motor":
                return [t.name for t in R.motor_targets(s)]
            if kind == "analysis":
                return list(R.ANALYSES)
            if kind == "field":
                return list(FIELDS)
            if kind == "level":
                return list(MESH_DIVISIONS)
            if kind == "assumption":
                return [a.id for a in self.ledger.items]
            if kind == "mode":
                return list(MODES)
            if kind == "list":
                return list(LISTS)
            if kind == "example":
                from opencae.examples.example_copy import examples_dir
                return sorted(p.stem for p in examples_dir().glob("*.ocae"))
        except Exception:  # noqa: BLE001 - autocomplete never fails a keystroke
            log.exception("autocomplete values for %s", kind)
        return []

    def complete(self, prefix: str, limit: int = 12) -> list:
        """Completions of a partly typed line: command phrases first, then the values of the slot being typed
        (components, materials, joints, motors, studies, analyses, fields)."""
        text = prefix.lstrip()
        low = text.lower()
        typing_word = bool(text) and not text.endswith(" ")
        words = text.split()
        out: list = []

        def add(s: str) -> None:
            if s and s not in out and s.lower() != low.strip():
                out.append(s)

        for cmd in REGISTRY.values():                       # 1. command phrases
            for pat in cmd.patterns:
                lead = []
                for tok in core.parse_pattern(pat):
                    if tok[0] != "lit":
                        break
                    lead.append(tok[1])
                phrase = " ".join(lead)
                if phrase and phrase.startswith(low) and phrase != low.strip():
                    add(phrase)
        out.sort(key=lambda s: (len(s.split()), s))
        vals: list = []
        for cmd in REGISTRY.values():                       # 2. slot values
            for pat in cmd.patterns:
                for v in self._complete_pattern(cmd, _flatten(core.parse_pattern(pat)), words, typing_word, text):
                    if v not in vals and v not in out and v.lower() != low.strip():
                        vals.append(v)
        return (out + vals)[:limit]

    def _complete_pattern(self, cmd, toks: list, words: list, typing_word: bool, text: str) -> list:
        lw = [w.lower() for w in words]
        wi = 0
        for i, tok in enumerate(toks):
            if tok[0] == "lit":
                if wi < len(words) - (1 if typing_word else 0) and lw[wi] == tok[1]:
                    wi += 1
                    continue
                if wi == len(words) - 1 and typing_word and tok[1].startswith(lw[wi]) and wi > 0:
                    return [" ".join(words[:wi] + [tok[1]])]
                return []
            nxt = next((t[1] for t in toks[i + 1:] if t[0] == "lit"), None)
            if nxt is not None and nxt in lw[wi + 1:]:
                wi = lw.index(nxt, wi + 1)
                continue
            if wi == 0:
                return []
            partial = " ".join(words[wi:]).lower()
            kind = cmd.slots.get(tok[1]) or SLOT_KINDS.get(tok[1])
            if not kind:
                return []
            head = " ".join(words[:wi])
            hits = []
            for v in self.slot_values(kind):
                vl = v.lower()
                if not partial or vl.startswith(partial) or any(w.startswith(partial) for w in vl.split()):
                    hits.append(f"{head} {v}")
            return hits
        return []


_GROUP_ORDER = {"Project": 0, "Model": 1, "Materials": 2, "Mesh": 3, "Loads": 4, "Run": 5, "Motion": 6,
                "Results": 7, "Assumptions": 8, "Session": 9}


def _flatten(toks: list) -> list:
    out = []
    for t in toks:
        if t[0] == "opt":
            out += _flatten(t[1])
        else:
            out.append(t)
    return out


def summarise_assumptions(assumptions: list) -> str:
    return conditional_label(assumptions)


def note_conditional(study, assumptions: list) -> None:
    """Write (or remove) the conditional line in the study notes, so reports carry it too."""
    lines = [ln for ln in (study.notes or "").splitlines() if not ln.startswith("Conditional result")]
    if assumptions:
        lines.append("Conditional result, " + conditional_label(assumptions) + " ("
                     + "; ".join(a.describe() for a in assumptions) + ").")
    study.notes = "\n".join(lines)


def safe_name(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "_", text).strip("_") or "study"


def resolve_path(text: str) -> Path:
    return Path(text.strip().strip("\"'")).expanduser()
