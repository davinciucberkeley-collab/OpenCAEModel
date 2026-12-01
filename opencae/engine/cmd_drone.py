"""Aircraft (drone project) analyses and the Results Hub from the command console.

``drone run <folder>`` runs the drone pipeline (mass, propulsion, structure, cfd, flight: the hover flight
simulation) on a project folder that holds a drone.json, the same as ``opencae run`` on the command line.
``hub add <path>`` puts a saved .ocae project or a drone project folder on the Results Hub, and ``hub`` serves the
hub (every registered project: stress, temperature, modes, flow, motion and the drone runs with the flight) and
opens it in the browser.
"""
from __future__ import annotations

from pathlib import Path

from opencae.engine.core import CommandError, Reply, Table, command
from opencae.engine.engine import resolve_path

GROUP = "Aircraft"
ANALYSES = ("mass", "propulsion", "structure", "cfd", "flight")
_SERVERS: list = []          # Results Hub servers started by this session (kept alive while the console runs)


def _path_text(ctx, n_words: int, fallback: str = "") -> str:
    """The path written after the first ``n_words`` words, without trailing key=value options and quotes
    (Windows backslashes kept)."""
    import re
    raw = (ctx.line or "").strip().split(None, n_words)
    raw = raw[n_words] if len(raw) > n_words else ""
    while True:
        m = re.search(r'\s+[A-Za-z_][\w.]*=\S+$', raw)
        if not m:
            break
        raw = raw[:m.start()]
    raw = raw.strip().strip("\"'")
    return raw or fallback


def _project_dir(raw: str) -> Path:
    if not raw:
        raise CommandError("Which drone project? For example: drone run E:/work/my_drone")
    p = resolve_path(raw)
    if p.is_file() and p.name == "drone.json":
        p = p.parent
    if not p.is_dir():
        raise CommandError(f"Project folder not found: {p}")
    if not (p / "drone.json").is_file():
        raise CommandError(f"No drone.json in {p}: a drone project is a folder with drone.json and its CAD file.")
    return p


def _only(opts) -> list | None:
    raw = str(opts.get("only") or "").strip()
    if not raw:
        return None
    names = [s.strip() for s in raw.replace(" ", ",").split(",") if s.strip()]
    bad = [n for n in names if n not in ANALYSES]
    if bad:
        raise CommandError(f"Unknown analysis {', '.join(bad)}; use some of: {', '.join(ANALYSES)}.")
    return names


def _results_reply(proj: Path, res: dict, head: str) -> Reply:
    rows = []
    for aid, a in (res.get("analyses") or {}).items():
        rows.append([aid, a.get("status", "?"), str(a.get("summary", ""))])
    checks = res.get("checks") or []
    counts: dict = {}
    for c in checks:
        counts[c.get("status", "?")] = counts.get(c.get("status", "?"), 0) + 1
    text = (f"{head} Verdict: {res.get('verdict', 'n/a')}."
            + (" Requirement checks: " + ", ".join(f"{n} {s}" for s, n in sorted(counts.items())) + "." if counts else "")
            + " Simulation results plan the tests; they are not flight approval.")
    kind = "err" if any(a.get("status") == "error" for a in (res.get("analyses") or {}).values()) else "ok"
    return Reply(text, kind, table=Table(["analysis", "status", "summary"], rows, "Drone analyses"),
                 chips=[f'hub add "{proj}"', "hub"], data={"project": str(proj), "verdict": res.get("verdict"),
                                                         "analyses": {k: v.get("status") for k, v in
                                                                      (res.get("analyses") or {}).items()}})


@command("drone run", "drone run {folder}",
         "Run the aircraft analyses of a drone project folder (drone.json + CAD): mass, propulsion, structure, cfd "
         "and flight (the hover flight simulation)",
         ["drone run E:/work/concept-a", "drone run E:/work/concept-a only=mass,propulsion,flight"], GROUP,
         heavy=True, options={"only": "analyses to run, comma separated (default: all)",
                              "variant": "a variant name (default: baseline)",
                              "force": "yes = run again even when nothing changed"},
         slots={"folder": "file"})
def cmd_drone_run(ctx, args, opts):
    proj = _project_dir(_path_text(ctx, 2, args.get("folder", "")))
    only = _only(opts)
    variant = str(opts.get("variant") or "baseline")
    force = str(opts.get("force", "")).lower() in ("yes", "true", "1", "on")

    def work(job):
        from opencae.drone import pipeline
        return pipeline.run_project(proj, only=only, variant=variant, force=force,
                                    progress=lambda msg, frac=0.0: job.say(f"{int(100 * (frac or 0))}% {msg}"))

    def finish(job):
        if job.status != "done":
            return Reply(f"The drone analyses of {proj.name} did not finish: {job.error or job.status}.", "err")
        return _results_reply(proj, job.result, f"Drone project {proj.name} ({variant}):")

    return ctx.run(f"Drone analyses of {proj.name}", work, finish, kind="drone", study=proj.name)


@command("drone results", "drone results {folder}", "The last results of a drone project folder, without running",
         ["drone results E:/work/concept-a"], GROUP, options={"variant": "variant name (default: baseline)"},
         slots={"folder": "file"})
def cmd_drone_results(ctx, args, opts):
    import json
    proj = _project_dir(_path_text(ctx, 2, args.get("folder", "")))
    variant = str(opts.get("variant") or "baseline")
    f = proj / "results" / variant / "results.json"
    if not f.is_file():
        raise CommandError(f"{proj.name} has no results for '{variant}' yet.", chips=[f'drone run "{proj}"'])
    return _results_reply(proj, json.loads(f.read_text(encoding="utf-8")), f"Drone project {proj.name} ({variant}):")


@command("hub add", "hub add {path}", "Put a saved project (.ocae) or a drone project folder on the Results Hub",
         ["hub add E:/work/frame.ocae", "hub add E:/work/concept-a"], GROUP, slots={"path": "file"})
def cmd_hub_add(ctx, args, opts):
    raw = _path_text(ctx, 2, args.get("path", ""))
    if not raw:
        path = Path(ctx.session.path) if getattr(ctx.session, "path", None) else None
        if path is None:
            raise CommandError("Which project? Save it first (save as <file>.ocae), then: hub add <file>.ocae")
    else:
        path = resolve_path(raw)
    if not path.exists():
        raise CommandError(f"Not found: {path}")
    from opencae.hub import registry
    kind = registry.guess_kind(path)
    if kind is None:
        raise CommandError(f"{path.name} is neither a saved project (.ocae) nor a folder with drone.json.")
    row = registry.register(path, kind)
    return Reply(f"On the Results Hub: {row.get('name', path.name)} ({kind}). Open it with: hub", "ok",
                 chips=["hub"], data=dict(row))


@command("hub", ["hub", "hub list"], "Open the Results Hub (dashboard of every registered project and drone run) "
         "in the browser", ["hub", "hub list"], GROUP, options={"open": "no = only print the address"})
def cmd_hub(ctx, args, opts):
    from opencae.hub import registry
    rows = registry.projects()
    table = Table(["project", "kind", "path"], [[r.get("name", ""), r.get("kind", ""), r.get("path", "")]
                                                for r in rows], "Results Hub projects")
    if "list" in (ctx.line or "").split()[1:2]:
        return Reply(f"{len(rows)} project(s) on the Results Hub.", "info", table=table)
    from opencae.web.server import DashboardServer
    if not _SERVERS:
        srv = DashboardServer(None)
        _SERVERS.append((srv, srv.start().rstrip("/") + "/hub/"))
    url = _SERVERS[0][1]
    if str(opts.get("open", "yes")).lower() not in ("no", "false", "0", "off"):
        try:
            import webbrowser
            webbrowser.open(url)
        except Exception:  # noqa: BLE001 - no browser: the address is printed
            pass
    return Reply(f"Results Hub: {url} ({len(rows)} projects). It stays open while this console runs.", "ok",
                 table=table, data={"url": url})
