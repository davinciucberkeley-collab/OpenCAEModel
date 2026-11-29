"""OpenCAE Studio 2.0 command engine: one headless command language for the console, the CLI and agents.

A command is registered once with ``@command(...)``: its phrase patterns, a one-line summary, examples and a
handler. The console (GUI), ``opencae do "<command>"`` (CLI) and command scripts all go through ``Engine.execute``,
so every feature reachable by command behaves the same everywhere, and the Help page is generated from the registry.

Pattern syntax (see ``parse_pattern``): literal words, ``{slot}`` (one or more words up to the next literal),
``{slot?}`` (optional), ``[word word]`` (optional literal words). Anything written ``key=value`` anywhere on the line
is an option (``size=2mm``, ``stall=0.6Nm``). Slot values are text; handlers resolve them with ``ctx.resolve``.

Missing information is never invented silently. A handler asks ``ctx.assume(...)`` for a value it does not have:
- mode ``auto`` (default): the documented default is used, recorded in the project's assumption ledger, and listed
  in the reply ("assumed: ..."); results that depend on it are labelled conditional;
- mode ``ask``: the command stops with a question (``Reply.kind == "question"``) and its choices;
- mode ``off``: the command stops and names the missing input.
"""
from __future__ import annotations

import re
import shlex
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

# ------------------------------------------------------------------------------------------------ replies


@dataclass
class Table:
    columns: list
    rows: list  # list of lists (display strings or numbers)
    title: str = ""

    def to_dict(self) -> dict:
        return {"columns": list(self.columns), "rows": [list(r) for r in self.rows], "title": self.title}


@dataclass
class Reply:
    """What a command returns. ``kind``: ok | info | warn | err | question | running."""
    text: str
    kind: str = "ok"
    table: Optional[Table] = None
    assumptions: list = field(default_factory=list)   # Assumption records made by THIS command
    chips: list = field(default_factory=list)         # suggested next commands (clickable in the GUI)
    choices: list = field(default_factory=list)       # for kind == "question": possible answers (commands)
    job: Optional[dict] = None                        # {"id", "title", "status"} when a run was started
    data: dict = field(default_factory=dict)          # machine-readable payload (CLI --json, tests)

    @property
    def ok(self) -> bool:
        return self.kind in ("ok", "info", "running")

    def to_dict(self) -> dict:
        return {"text": self.text, "kind": self.kind, "ok": self.ok,
                "table": self.table.to_dict() if self.table else None,
                "assumptions": [a.to_dict() if hasattr(a, "to_dict") else a for a in self.assumptions],
                "chips": list(self.chips), "choices": list(self.choices), "job": self.job, "data": self.data}

    def plain(self) -> str:
        """Plain-text rendering (CLI, logs)."""
        out = [self.text]
        if self.table is not None:
            out.append(format_table(self.table))
        for a in self.assumptions:
            out.append(f"  assumed: {a.describe() if hasattr(a, 'describe') else a}")
        if self.choices:
            out.append("  answer with one of: " + " | ".join(self.choices))
        if self.chips:
            out.append("  next: " + " | ".join(self.chips))
        return "\n".join(s for s in out if s)


def format_table(t: Table) -> str:
    cols = [str(c) for c in t.columns]
    rows = [[_cell(v) for v in r] for r in t.rows]
    w = [max([len(c)] + [len(r[i]) for r in rows if i < len(r)]) for i, c in enumerate(cols)]
    line = lambda cells: "  " + "  ".join(str(c).ljust(w[i]) for i, c in enumerate(cells))  # noqa: E731
    out = ([t.title] if t.title else []) + [line(cols), "  " + "  ".join("-" * x for x in w)]
    out += [line(r) for r in rows]
    return "\n".join(out)


def _cell(v) -> str:
    if isinstance(v, float):
        return f"{v:.4g}"
    return "" if v is None else str(v)


class CommandError(Exception):
    """A command could not run; the message is shown to the person as is (plain words)."""

    def __init__(self, message: str, chips: Optional[list] = None):
        super().__init__(message)
        self.chips = chips or []


class NeedInput(Exception):
    """Raised by ``ctx.assume`` in ``ask``/``off`` mode: the command stops and asks (or names) the missing input."""

    def __init__(self, question: str, choices: Optional[list] = None, missing: str = ""):
        super().__init__(question)
        self.question = question
        self.choices = choices or []
        self.missing = missing


# ------------------------------------------------------------------------------------------------ registry


@dataclass
class Command:
    name: str                      # canonical name, e.g. "assign material"
    patterns: list                 # phrase patterns (first one is the canonical syntax shown in Help)
    summary: str
    examples: list
    group: str                     # Help group: Project, Model, Materials, Mesh, Loads, Run, Motion, Results, ...
    handler: Callable
    heavy: bool = False            # starts a solver/mesher (the GUI runs it as a job)
    aliases: list = field(default_factory=list)
    options: dict = field(default_factory=dict)  # option name -> one-line description (Help, autocomplete)
    slots: dict = field(default_factory=dict)    # slot name -> kind (target, material, joint, motor, file, ...)

    @property
    def syntax(self) -> str:
        return self.patterns[0]


REGISTRY: dict = {}


def command(name: str, patterns, summary: str, examples, group: str, heavy: bool = False, aliases=(),
            options: Optional[dict] = None, slots: Optional[dict] = None):
    """Decorator registering ``handler(ctx, args: dict, opts: dict) -> Reply``."""
    pats = [patterns] if isinstance(patterns, str) else list(patterns)

    def deco(fn):
        REGISTRY[name] = Command(name, pats, summary, list(examples), group, fn, heavy, list(aliases),
                                 dict(options or {}), dict(slots or {}))
        return fn
    return deco


# ------------------------------------------------------------------------------------------------ parsing

_OPT_RE = re.compile(r"^([A-Za-z_][\w.]*)=(.+)$")


def split_words(line: str) -> list:
    """Words of a command line; quotes group words ("left finger")."""
    try:
        return shlex.split(line, posix=True)
    except ValueError:  # unbalanced quote: fall back to whitespace
        return line.split()


def split_options(words: list) -> tuple:
    """(remaining words, {key: value}) — ``key=value`` words become options (keys lower-case)."""
    rest, opts = [], {}
    for w in words:
        m = _OPT_RE.match(w)
        if m:
            opts[m.group(1).lower()] = m.group(2)
        else:
            rest.append(w)
    return rest, opts


def parse_pattern(pattern: str) -> list:
    """Tokens: ("lit", word) | ("opt", [tokens]) | ("slot", name, optional). ``[...]`` may hold words and slots."""
    toks = []
    for m in re.finditer(r"\[([^\]]+)\]|\{(\w+)(\?)?\}|(\S+)", pattern):
        if m.group(1):
            toks.append(("opt", parse_pattern(m.group(1))))
        elif m.group(2):
            toks.append(("slot", m.group(2), bool(m.group(3))))
        else:
            toks.append(("lit", m.group(4).lower()))
    return toks


def literal_words(pattern: str) -> list:
    """The fixed words of a pattern in order (optional groups included)."""
    out = []

    def walk(toks):
        for t in toks:
            if t[0] == "lit":
                out.append(t[1])
            elif t[0] == "opt":
                walk(t[1])
    walk(parse_pattern(pattern))
    return out


def match_pattern(pattern: str, words: list) -> Optional[dict]:
    """Slot values (str, words joined by spaces) if ``words`` match ``pattern`` completely, else None.
    Slots take the fewest words that let the rest of the pattern match, so the literal words after a slot
    ("to", "with", "drives") are honoured while names with spaces ("left finger") still work."""
    low = [w.lower() for w in words]

    def rec(toks: list, wi: int, acc: dict) -> Optional[dict]:
        if not toks:
            return acc if wi == len(words) else None
        t, rest = toks[0], toks[1:]
        if t[0] == "lit":
            if wi < len(words) and low[wi] == t[1]:
                return rec(rest, wi + 1, {**acc, "__lits": acc.get("__lits", 0) + 1})
            return None
        if t[0] == "opt":
            lits = [x[1] for x in t[1] if x[0] == "lit"]
            flag = {"_".join(lits): True} if lits else {}   # "[with motion loads]" -> args["with_motion_loads"]
            r = rec(list(t[1]) + rest, wi, {**acc, **flag})
            return r if r is not None else rec(rest, wi, acc)
        name, optional = t[1], t[2]
        for end in range(wi + 1, len(words) + 1):
            r = rec(rest, end, {**acc, name: " ".join(words[wi:end])})
            if r is not None:
                return r
        return rec(rest, wi, acc) if optional else None

    r = rec(parse_pattern(pattern), 0, {})
    if r is not None:
        r.pop("__lits", None)
    return r


def _matched_literals(pattern: str, words: list) -> int:
    """How many literal words of ``pattern`` the match actually used (a fixed word beats a slot that happens to
    take the same word: "run kinematics" beats "run {analysis}")."""
    low = [w.lower() for w in words]

    def rec(toks, wi, n):
        if not toks:
            return n if wi == len(words) else None
        t, rest = toks[0], toks[1:]
        if t[0] == "lit":
            return rec(rest, wi + 1, n + 1) if wi < len(words) and low[wi] == t[1] else None
        if t[0] == "opt":
            r = rec(list(t[1]) + rest, wi, n)
            return r if r is not None else rec(rest, wi, n)
        for end in range(wi + 1, len(words) + 1):
            r = rec(rest, end, n)
            if r is not None:
                return r
        return rec(rest, wi, n) if t[2] else None
    return rec(parse_pattern(pattern), 0, 0) or 0


def match_command(line: str) -> tuple:
    """(Command, args, opts) for the first registered pattern that matches, or (None, {}, opts)."""
    words, opts = split_options(split_words(line))
    best = None
    for cmd in REGISTRY.values():
        for pat in cmd.patterns + cmd.aliases:
            args = match_pattern(pat, words)
            if args is not None:
                score = _matched_literals(pat, words)
                if best is None or score > best[0]:
                    best = (score, cmd, args)
    if best is None:
        return None, {}, opts
    return best[1], best[2], opts


def suggest(line: str, limit: int = 5) -> list:
    """Closest command syntaxes for an unknown line (by shared leading words, then fuzzy)."""
    import difflib
    words = [w.lower() for w in split_words(line)]
    scored = []
    for cmd in REGISTRY.values():
        for pat in cmd.patterns:
            lits = literal_words(pat)
            lead = 0
            for a, b in zip(words, lits):
                if a != b:
                    break
                lead += 1
            ratio = difflib.SequenceMatcher(None, " ".join(words[:3]), " ".join(lits[:3])).ratio()
            scored.append((lead, ratio, pat))
    scored.sort(key=lambda s: (-s[0], -s[1]))
    out = []
    for _, r, pat in scored:
        if pat not in out and (r > 0.45 or _ > 0):
            out.append(pat)
        if len(out) >= limit:
            break
    return out


@dataclass
class Target:
    """Something a command names: component | body | face | assembly | all | joint | motor | study | material."""
    kind: str
    id: str
    name: str
    data: dict = field(default_factory=dict, compare=False)


def correct(line: str) -> Optional[str]:
    """A typo-corrected command line that matches a registered command ("selct left finger" -> "select left
    finger"), or None. Only the first three words are corrected, each to the closest fixed word of any command."""
    import difflib
    words = split_words(line)
    if not words:
        return None
    vocab = sorted({w for c in REGISTRY.values() for p in c.patterns + c.aliases for w in literal_words(p)})
    fixed = list(words)
    changed = False
    for i in range(min(3, len(words))):
        w = words[i].lower()
        if w in vocab or "=" in w:
            continue
        near = difflib.get_close_matches(w, vocab, n=1, cutoff=0.72)
        if near:
            fixed[i] = near[0]
            changed = True
    if not changed:
        return None
    cand = " ".join(f'"{w}"' if " " in w else w for w in fixed)
    return cand if match_command(cand)[0] is not None else None


def friendly(pattern: str) -> str:
    """Pattern as people read it: {name} -> <name>."""
    return re.sub(r"\{(\w+)\??\}", r"<\1>", pattern)
