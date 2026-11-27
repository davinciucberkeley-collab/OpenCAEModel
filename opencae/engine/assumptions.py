"""The assumption ledger: every value the engine took because the person did not give it.

An assumption is never silent: it is recorded here (saved with the project, schema v4 ``Project.assumptions``),
listed in the reply of the command that made it, and every result that depends on it is labelled conditional
("based on 2 assumptions: A1, A4"). The person can ``confirm assumption A1`` (accept it: the result is no longer
conditional on it), ``change assumption A1 to <value>`` (the same setter is applied again with the new value) or give
the input with the normal command, which marks the assumption ``overridden``.

Statuses: ``assumed`` (active, makes results conditional), ``confirmed`` (accepted by the person), ``overridden``
(replaced by a value the person gave).
"""
from __future__ import annotations

import time
from dataclasses import asdict, dataclass, field, fields
from typing import Any, Callable, Optional

MODES = ("auto", "ask", "off")
STATUSES = ("assumed", "overridden", "confirmed")


@dataclass
class Assumption:
    id: str                       # "A1", "A2", ...
    topic: str                    # material | mesh | support | modes | modal support | inlet speed | ...
    target: str                   # what it applies to, by name ("Left finger", a study name)
    value: Any
    unit: str = ""
    reason: str = ""
    command: str = ""             # the command line that needed it
    time: str = ""
    status: str = "assumed"
    data: dict = field(default_factory=dict)   # how to re-apply it: {"study": id, "bodies": [ids], ...}

    def describe(self) -> str:
        """``material of Left finger = Aluminium ... (no material was assigned; a common structural default)``"""
        what = f"{self.topic} of {self.target}" if self.target else self.topic
        val = f"{self.value:g}" if isinstance(self.value, float) else str(self.value)
        txt = f"{what} = {val}{(' ' + self.unit) if self.unit else ''}"
        if self.reason:
            txt += f" ({self.reason})"
        if self.status != "assumed":
            txt += f" [{self.status}]"
        return txt

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> "Assumption":
        names = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in names})


class AssumptionLedger:
    """View on ``project.assumptions`` (a list of dicts), so the ledger follows new/open/undo and is saved with the
    project without any extra step."""

    def __init__(self, get_project: Callable[[], Any]):
        self._project = get_project

    # ---- storage
    @property
    def _raw(self) -> list:
        p = self._project()
        if getattr(p, "assumptions", None) is None:
            p.assumptions = []
        return p.assumptions

    @property
    def items(self) -> list:
        return [Assumption.from_dict(d) for d in self._raw]

    def __len__(self) -> int:
        return len(self._raw)

    def __iter__(self):
        return iter(self.items)

    def _next_id(self) -> str:
        nums = [int(str(d.get("id", "A0"))[1:]) for d in self._raw if str(d.get("id", ""))[1:].isdigit()]
        return f"A{max(nums, default=0) + 1}"

    # ---- edits
    def add(self, topic: str, target: str, value, unit: str = "", reason: str = "", command: str = "",
            data: Optional[dict] = None) -> Assumption:
        a = Assumption(self._next_id(), topic, target, value, unit, reason, command,
                       time.strftime("%Y-%m-%d %H:%M:%S"), "assumed", dict(data or {}))
        self._raw.append(a.to_dict())
        return a

    def get(self, aid: str) -> Optional[Assumption]:
        key = str(aid).strip().upper()
        return next((Assumption.from_dict(d) for d in self._raw if str(d.get("id", "")).upper() == key), None)

    def update(self, a: Assumption) -> None:
        for i, d in enumerate(self._raw):
            if d.get("id") == a.id:
                self._raw[i] = a.to_dict()
                return
        raise KeyError(a.id)

    def set_status(self, aid: str, status: str) -> Assumption:
        if status not in STATUSES:
            raise ValueError(status)
        a = self.get(aid)
        if a is None:
            raise KeyError(aid)
        a.status = status
        self.update(a)
        return a

    def clear(self) -> int:
        n = len(self._raw)
        del self._raw[:]
        return n

    # ---- queries
    def find(self, topic: str, target: str = "", study: str = "", statuses=("assumed", "confirmed")) -> Optional[Assumption]:
        """The latest live assumption on the same thing (so one missing input is recorded once, not per run)."""
        for a in reversed(self.items):
            if a.topic == topic and a.target == target and a.status in statuses and \
                    (a.data.get("study") or "") == (study or ""):
                return a
        return None

    def override(self, topic: str, bodies=(), study: str = "") -> list:
        """The person gave this input: live assumptions on it become ``overridden``. Returns the changed ids."""
        out = []
        for a in self.items:
            if a.topic != topic or a.status == "overridden":
                continue
            same_study = not study or not a.data.get("study") or a.data.get("study") == study
            same_body = not bodies or not a.data.get("bodies") or set(bodies) & set(a.data.get("bodies"))
            if same_study and same_body:
                a.status = "overridden"
                self.update(a)
                out.append(a.id)
        return out

    def active_for(self, study_id: str = "", bodies=()) -> list:
        """Assumptions (status ``assumed``) a result of this study on these bodies depends on."""
        out = []
        for a in self.items:
            if a.status != "assumed":
                continue
            st, bs = a.data.get("study") or "", a.data.get("bodies") or []
            if st:
                if st == study_id:
                    out.append(a)
            elif not bs or set(bs) & set(bodies):
                out.append(a)
        return out


def conditional_label(assumptions: list) -> str:
    """``based on 2 assumptions: A1, A4`` ('' when there are none)."""
    if not assumptions:
        return ""
    n = len(assumptions)
    return f"based on {n} assumption{'s' if n != 1 else ''}: " + ", ".join(a.id for a in assumptions)


# topic -> fn(ctx, assumption, new_value_text) -> the value now in force. ``change assumption A3 to <value>`` calls
# it, so a changed assumption goes through the same code as the command that gives that input directly.
SETTERS: dict = {}


def setter(topic: str):
    def deco(fn):
        SETTERS[topic] = fn
        return fn
    return deco
