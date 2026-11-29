"""The GUI runner of the command engine: heavy commands run off the GUI thread as jobs of the Progress Monitor.

Implements ``opencae.engine.runner.Runner`` on the job registry (``opencae.ui.jobs``): ``submit`` returns the engine
job while it is still ``running`` and calls ``on_done(job)`` in the GUI thread when it ends (``Ctx.run`` then delivers
the final reply through ``Engine.post``). The work runs inside the machine-wide solver lock (one heavy solver at a
time). While a job runs the console refuses commands that change the model (the work owns the session), see
``Console2.dispatch``.
"""
from __future__ import annotations

import logging
import time
from typing import Any, Callable, Optional

from opencae.engine.runner import Job

log = logging.getLogger("opencae.console2")

# MuJoCo motion and kinematics runs need no CalculiX / OpenFOAM / gmsh, so they do not wait for the machine-wide solver lock
NO_LOCK_KINDS = ("motion", "kinematics")
KIND_MAP = {"kinematics": "motion", "motion loads": "structural", "impact": "structural"}


class GuiRunner:
    def __init__(self, win):
        self.win = win
        self._jobs: list = []
        self.registry_ids: dict = {}          # engine job id -> Progress Monitor job id

    # ---- protocol ---------------------------------------------------------------------------
    def _jobs_ext(self):
        return getattr(self.win, "extensions", {}).get("opencae.ui.jobs")

    def submit(self, title: str, work: Callable[[Job], Any], *, kind: str = "", study: str = "",
               on_done: Optional[Callable[[Job], None]] = None) -> Job:
        job = Job(f"J{len(self._jobs) + 1}", title, kind, study)
        self._jobs.append(job)
        job.status, job.started = "running", time.time()
        ext = self._jobs_ext()
        if ext is None:                      # no Progress Monitor (tests of the engine alone): run at once
            return self._run_here(job, work, on_done)

        from opencae.ui.jobs import track_callable
        reg_kind = KIND_MAP.get(kind, kind) or "other"

        def fn(progress, cancelled):
            def say(text: str) -> None:
                if cancelled():
                    job.cancelled = True
                try:
                    progress(None, text)
                except Exception:  # noqa: BLE001 - a broken progress sink never stops a run
                    pass
            job.on_say = say
            if cancelled():
                job.cancelled = True
                return {}
            if kind in NO_LOCK_KINDS:
                job.result = work(job)
                return self._outputs(kind, study)
            from opencae.drone.runlock import solver_lock
            with solver_lock(title, on_wait=job.say):
                if cancelled():
                    job.cancelled = True
                    return {}
                job.result = work(job)
            return {}

        def done(_res=None) -> None:
            job.status = "cancelled" if job.cancelled else "done"
            job.ended = time.time()
            self._finish(job, on_done)

        def failed(last: str = "") -> None:
            job.status = "cancelled" if job.cancelled else "failed"
            job.error = last.split(": ", 1)[-1] if ": " in last else last
            job.ended = time.time()
            self._finish(job, on_done)

        rj = track_callable(self.win, reg_kind, title, study or title, fn, source="console", retry=False,
                            allow_duplicate=True, on_done=done, on_failed=failed)
        self.registry_ids[job.id] = rj.id
        orig = rj._cb.get("cancel")

        def cancel():                        # the Monitor's Cancel button reaches the work too
            job.cancelled = True
            if orig is not None:
                orig()
        try:
            ext.reg.set_callbacks(rj, cancel=cancel)
        except Exception:  # noqa: BLE001
            log.exception("could not hook the cancel button")
        return job

    def _outputs(self, kind: str, study: str) -> dict:
        """What the Progress Monitor's "Open results" needs (the same as a run started from a button)."""
        if kind not in ("motion", "kinematics"):
            return {}
        try:
            st = next((x for x in self.win.session.project.studies if x.name == study), None)
        except Exception:  # noqa: BLE001
            st = None
        if st is None:
            return {}
        return {"study": st.name, "opener": "mbd.playback", "study_id": st.id}

    def _run_here(self, job: Job, work, on_done) -> Job:
        try:
            job.result = work(job)
            job.status = "cancelled" if job.cancelled else "done"
        except Exception as exc:  # noqa: BLE001 - kept on the job, reported in the reply
            job.status, job.error = "failed", str(exc) or type(exc).__name__
        job.ended = time.time()
        if on_done is not None:
            on_done(job)
        return job

    @staticmethod
    def _finish(job: Job, on_done) -> None:
        if on_done is not None:
            try:
                on_done(job)
            except Exception:  # noqa: BLE001
                log.exception("follow-up of job %s failed", job.id)

    def jobs(self) -> list:
        return list(self._jobs)

    def stop(self, job_id: Optional[str] = None) -> list:
        hit = [j for j in self._jobs if not j.finished and (job_id is None or j.id == job_id)]
        ext = self._jobs_ext()
        for j in hit:
            j.cancelled = True
            rid = self.registry_ids.get(j.id)
            if ext is not None and rid:
                try:
                    ext.reg.cancel(rid)
                except Exception:  # noqa: BLE001
                    log.exception("cancel of %s failed", j.id)
        return hit

    def busy(self) -> bool:
        return any(not j.finished for j in self._jobs)

    def running(self) -> list:
        return [j for j in self._jobs if not j.finished]
