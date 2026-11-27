"""Syntax hints for the typed line (Qt-free): which registered command the words match so far, and what is still to
type. ``hint_for("assign material alu")`` -> ``Hint(command, ghost=" to <targets>", syntax="assign material
<material> to <targets>", summary=...)``. Generated from ``opencae.engine.core.REGISTRY``; nothing here is hand-written
per command."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from opencae.engine import core


@dataclass
class Hint:
    command: str              # canonical command name ("assign material")
    syntax: str               # the matched pattern with <slots> ("assign material <material> to <targets>")
    summary: str
    ghost: str                # what is still to type, ready to show after the cursor ("" when nothing)
    score: float
    options: dict = None      # option name -> description

    @property
    def options_text(self) -> str:
        return "  ".join(f"{k}=…" for k in (self.options or {}))


def _units(tokens: list, optional: bool = False, group: int = 0, out: Optional[list] = None) -> list:
    """Flatten a parsed pattern into units: (kind, text, optional, group)."""
    out = [] if out is None else out
    for t in tokens:
        if t[0] == "lit":
            out.append(("lit", t[1], optional, group))
        elif t[0] == "slot":
            out.append(("slot", t[1], optional or t[2], group))
        else:
            _units(t[1], True, len(out) + 1000, out)
    return out


def _render(units: list) -> str:
    parts, i = [], 0
    while i < len(units):
        kind, text, opt, grp = units[i]
        if opt and grp >= 1000:
            j = i
            inner = []
            while j < len(units) and units[j][2] and units[j][3] == grp:
                inner.append(f"<{units[j][1]}>" if units[j][0] == "slot" else units[j][1])
                j += 1
            parts.append("[" + " ".join(inner) + "]")
            i = j
            continue
        parts.append(f"<{text}>" if kind == "slot" else text)
        i += 1
    return " ".join(parts)


def _align(units: list, words: list, partial: bool):
    """(literals matched, index of the first unit not yet typed, completion of a half-typed word) or None."""
    low = [w.lower() for w in words]
    wi, ui, lits, finish = 0, 0, 0.0, ""
    while ui < len(units) and wi < len(words):
        kind, text, opt, grp = units[ui]
        if kind == "lit":
            if low[wi] == text:
                wi += 1
                ui += 1
                lits += 1
                continue
            if wi == len(words) - 1 and partial and text.startswith(low[wi]):
                return lits + 0.5, ui + 1, text[len(low[wi]):]
            if opt:
                ui += 1
                continue
            return None
        nxt = next((u[1] for u in units[ui + 1:] if u[0] == "lit"), None)
        if nxt is not None and nxt in low[wi + 1:]:
            wi = low.index(nxt, wi + 1)
            ui += 1
            continue
        wi = len(words)          # the slot takes the rest of the line
        ui += 1
    if wi < len(words):
        return None              # more words than the pattern has
    return lits, ui, finish


def hint_for(text: str) -> Optional[Hint]:
    """The best matching command for the words typed so far (``None`` for an empty or unmatched line)."""
    words = [w for w in core.split_options(core.split_words(text))[0]]
    if not words:
        return None
    partial = not text.endswith(" ")
    best = None
    for cmd in core.REGISTRY.values():
        for pat in cmd.patterns:
            units = _units(core.parse_pattern(pat))
            r = _align(units, words, partial)
            if r is None or r[0] <= 0:
                continue
            lits, ui, finish = r
            rest = [u for u in units[ui:]]
            # an optional unit that the typed words skipped over is not "still to type"
            key = (lits, -len(rest), pat == cmd.patterns[0])
            if best is None or key > best[0]:
                best = (key, cmd, pat, units, ui, finish, lits)
    if best is None:
        return None
    _, cmd, pat, units, ui, finish, lits = best
    rest = units[ui:]
    ghost = finish
    tail = _render(rest)
    if tail:
        ghost += ("" if (not partial and ghost == "") and text.endswith(" ") else " ") + tail
    if ghost.startswith(" ") and text.endswith(" "):
        ghost = ghost[1:]
    syntax = _render(units)
    return Hint(cmd.name, syntax, cmd.summary, ghost, lits, dict(cmd.options))
