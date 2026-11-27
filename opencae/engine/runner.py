"""Runners: how the engine starts heavy work (meshing, solving).

A heavy command builds a ``work(job)`` callable (it meshes, solves and returns a plain result; it may call
``job.say(text)`` for progress and must check ``job.cancelled`` between steps) and hands it to the runner:

* :class:`HeadlessRunner` (CLI, scripts, tests) runs it at once, inside the machine-wide solver lock (one heavy solver
  at a time), and returns the finished job;
* the GUI runner (U1, on the job registry ``opencae.ui.jobs``) implements the same :class:`Runner` protocol, returns
  the job while it is still ``running`` and calls ``on_done(job)`` when it ends. The engine then delivers the final
  reply through ``Engine.post`` (see ``Ctx.run``).

``work`` changes the session (mesh, results). A runner that executes it off the main thread must make sure nothing
else touches the session meanwhile.
"""
from __future__ import annotations

import time
import traceback
from dataclasses import dataclass, field
from typing import Any, Callable, Optional, Protocol, runtime_checkable

FINAL = ("done", "failed", "cancelled")


@dataclass
class Job:
    id: str
    title: str
    kind: str = ""                 # structural | modal | thermal | fluid | motion | mesh | ...
    study: str = ""                # study name(s)
    status: str = "queued"         # queued | running | done | failed | cancelled
    error: str = ""
    result: Any = None             # what ``work`` returned
    log: list = field(default_factory=list)
    started: float = 0.0
    ended: float = 0.0
    cancelled: bool = False        # set by ``stop``; ``work`` checks it between steps
    on_say: Optional[Callable[[str], None]] = field(default=None, repr=False, compare=False)

    @property
    def finished(self) -> bool:
        return self.status in FINAL

    @property
    def wall_time(self) -> float:
        return (self.ended or time.time()) - self.started if self.started else 0.0

    def say(self, text: str) -> None:
        self.log.append(str(text))
        if self.on_say is not None:
            try:
                self.on_say(str(text))
            except Exception:  # noqa: BLE001 - a broken progress sink never stops a run
                pass

    def to_dict(self) -> dict:
        return {"id": self.id, "title": self.title, "status": self.status, "kind": self.kind, "study": self.study,
                "error": self.error, "wall_time_s": round(self.wall_time, 3)}


@runtime_checkable
class Runner(Protocol):
    """What the engine needs from a runner."""

    def submit(self, title: str, work: Callable[[Job], Any], *, kind: str = "", study: str = "",
               on_done: Optional[Callable[[Job], None]] = None) -> Job:
        """Start ``work``. Synchronous runners return a finished job; asynchronous ones return it ``running`` and
        call ``on_done(job)`` later (on the thread that owns the session)."""

    def jobs(self) -> list:
        """Every job of this session, oldest first."""

    def stop(self, job_id: Optional[str] = None) -> list:
        """Ask the job (or every running job) to stop. Returns the jobs that were asked."""

    def busy(self) -> bool:
        """True while a job is running."""


class HeadlessRunner:
    """Runs the work immediately and returns when it is finished. Failures are kept on the job, never hidden."""

    def __init__(self, on_say: Optional[Callable[[str], None]] = None, lock: bool = True):
        self._jobs: list = []
        self.on_say = on_say
        self.lock = lock

    def submit(self, title: str, work: Callable[[Job], Any], *, kind: str = "", study: str = "",
               on_done: Optional[Callable[[Job], None]] = None) -> Job:
        job = Job(f"J{len(self._jobs) + 1}", title, kind, study, on_say=self.on_say)
        self._jobs.append(job)
        job.status, job.started = "running", time.time()
        try:
            if self.lock:
                from opencae.drone.runlock import solver_lock
                with solver_lock(title, on_wait=job.say):
                    job.result = work(job)
            else:
                job.result = work(job)
            job.status = "cancelled" if job.cancelled else "done"
        except KeyboardInterrupt:
            job.status, job.error, job.cancelled = "cancelled", "stopped by the user", True
        except Exception as exc:  # noqa: BLE001 - the failure is reported in the reply
            job.status = "failed"
            job.error = str(exc) or type(exc).__name__
            job.log.append(traceback.format_exc())
        job.ended = time.time()
        if on_done is not None:
            on_done(job)
        return job

    def jobs(self) -> list:
        return list(self._jobs)

    def stop(self, job_id: Optional[str] = None) -> list:
        hit = [j for j in self._jobs if not j.finished and (job_id is None or j.id == job_id)]
        for j in hit:
            j.cancelled = True
        return hit

    def busy(self) -> bool:
        return any(not j.finished for j in self._jobs)
