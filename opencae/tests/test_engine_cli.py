"""``opencae do`` and ``opencae script`` through a real subprocess: one JSON object on stdout, exit codes."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = ROOT / "opencae" / "examples" / "projects"
DASH = "–"


def cli(*args, cwd=None):
    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONIOENCODING="utf-8")
    out = subprocess.run([sys.executable, "-m", "opencae", *args], capture_output=True, text=True, env=env,
                         cwd=str(cwd or ROOT), timeout=600, encoding="utf-8")
    return out


@pytest.fixture
def project(tmp_path):
    dst = tmp_path / "gripper.ocae"
    shutil.copy(EXAMPLES / "gripper.ocae", dst)
    return dst


def test_do_one_command_prints_one_json_object(project):
    out = cli("do", "list components", "--project", str(project), "--json")
    assert out.returncode == 0, out.stderr[-1500:]
    obj = json.loads(out.stdout)                       # exactly one JSON object on stdout
    assert obj["ok"] is True and obj["kind"] == "info" and obj["exit"] == 0
    assert [r[0] for r in obj["table"]["rows"]] == ["Palm", "Left finger", "Right finger"]
    assert obj["data"]["command"] == "list"


def test_do_human_output_and_several_commands(project):
    out = cli("do", "select palm", "info palm", "--project", str(project))
    assert out.returncode == 0 and "Selected Palm." in out.stdout and "volume" in out.stdout
    out = cli("do", "select palm", "info palm", "--project", str(project), "--json")
    obj = json.loads(out.stdout)
    assert obj["ok"] is True and [r["kind"] for r in obj["replies"]] == ["ok", "info"]


def test_do_errors_exit_2_with_json(project, tmp_path):
    out = cli("do", "frobnicate everything", "--project", str(project), "--json")
    obj = json.loads(out.stdout)
    assert out.returncode == 2 and obj["kind"] == "err" and obj["ok"] is False and obj["exit"] == 2
    out = cli("do", "info finger", "--project", str(project), "--json")          # ambiguous: a question
    obj = json.loads(out.stdout)
    assert out.returncode == 2 and obj["kind"] == "question" and len(obj["choices"]) == 2
    out = cli("do", "help", "--project", str(tmp_path / "missing.ocae"), "--json")
    assert out.returncode == 2 and "not found" in json.loads(out.stdout)["error"]
    out = cli("do", "help", "--save", "--json")                                    # --save needs a project
    assert out.returncode == 2 and "--save" in json.loads(out.stdout)["error"]
    out = cli("do", "help", "--assume", "maybe", "--json")
    assert out.returncode == 2 and "error" in json.loads(out.stdout)


def test_do_assume_modes_and_save(project):
    out = cli("do", "fix palm", "--project", str(project), "--assume", "off", "--json")
    obj = json.loads(out.stdout)
    assert out.returncode == 2 and "Missing input: support of Palm" in obj["text"]
    out = cli("do", "fix palm", "--project", str(project), "--assume", "ask", "--json")
    obj = json.loads(out.stdout)
    assert out.returncode == 2 and obj["kind"] == "question" and "fix Palm face largest" in obj["choices"]
    assert json.loads(project.read_text())["schema_version"] == 3               # nothing was saved
    out = cli("do", "fix palm", "--project", str(project), "--save", "--json")  # auto (default)
    obj = json.loads(out.stdout)
    assert out.returncode == 0 and obj["assumptions"][0]["topic"] == "support" and obj["saved"] == str(project)
    doc = json.loads(project.read_text())
    assert doc["schema_version"] == 4 and doc["project"]["assumptions"][0]["id"] == "A1"
    out = cli("do", "assumptions", "--project", str(project), "--json")         # a new process sees the ledger
    assert json.loads(out.stdout)["data"]["open"] == ["A1"]


@pytest.mark.solver
def test_script_runs_the_gripper_flow_with_the_real_solver(project, tmp_path):
    script = tmp_path / "check.ocmd"
    script.write_text("\n".join([
        "# gripper finger check",
        "assign material aluminium to palm",
        "assign mesh coarse to left finger",
        "load left finger face tip force=5N dir=-y   # fingertip push",
        "run structural on left finger",
        "run structural on assembly",
        ""]), encoding="utf-8")
    out = cli("script", str(script), "--project", str(project), "--json", "--save")
    assert out.returncode == 0, out.stderr[-2000:]
    obj = json.loads(out.stdout)
    assert obj["ok"] is True and len(obj["replies"]) == 5 and obj["saved"] == str(project)
    assert "Solving" in out.stderr                                       # progress goes to stderr
    run = obj["replies"][3]
    assert run["kind"] == "ok" and run["job"]["status"] == "done" and run["data"]["max_von_mises"] > 0
    assert run["data"]["study"] == f"structural {DASH} Left finger" and run["data"]["conditional"] is True
    table = obj["replies"][4]["table"]
    assert [r[0] for r in table["rows"]] == ["Palm", "Left finger", "Right finger"]
    assert table["rows"][1][1] == pytest.approx(run["data"]["max_von_mises"])
    assert [a["topic"] for a in obj["assumptions"]] == ["support"]
    # the saved project holds the result and the ledger; another process reads the same numbers
    out = cli("do", "results left finger", "--project", str(project), "--json")
    res = json.loads(out.stdout)
    row = next(r for r in res["table"]["rows"] if r[0] == f"structural {DASH} Left finger")
    assert row[3] == "solved (conditional)" and row[4] == "A1"


def test_script_stops_at_the_first_error_unless_told_to_go_on(project, tmp_path):
    script = tmp_path / "bad.ocmd"
    script.write_text("select palm\ninfo thumb\ninfo palm\n", encoding="utf-8")
    out = cli("script", str(script), "--project", str(project), "--json")
    obj = json.loads(out.stdout)
    assert out.returncode == 2 and obj["ok"] is False and [r["kind"] for r in obj["replies"]] == ["ok", "err"]
    out = cli("script", str(script), "--project", str(project), "--json", "--keep-going")
    obj = json.loads(out.stdout)
    assert out.returncode == 2 and [r["kind"] for r in obj["replies"]] == ["ok", "err", "info"]
    out = cli("script", str(tmp_path / "none.ocmd"), "--json")
    assert out.returncode == 2 and "script not found" in json.loads(out.stdout)["error"]
    out = cli("script", str(script), "--project", str(project))            # human output
    assert "> select palm" in out.stdout and "Selected Palm." in out.stdout


def test_check_motor_needs_no_name_with_one_motor_and_progress_is_thinned(tmp_path, capsys):
    """Conductor's walkthrough (2026-11-27): `check motor` failed without a name on a one-motor design, and the CLI
    printed one progress line per stored instant (100 lines for a 0.1 s motion run)."""
    import shutil
    from pathlib import Path
    from opencae import cli
    from opencae.engine.core import match_command
    from opencae.engine import load_commands
    load_commands()
    cmd, args, _ = match_command("check motor")
    assert cmd is not None and cmd.name == "check motor" and not args.get("motor")
    for p in (1, 2, 3, 15, 16, 30, 99, 100):
        cli._err(f"{p} % t = {p / 1000} s")
    lines = [l for l in capsys.readouterr().err.splitlines() if "%" in l]
    assert lines == ["1 % t = 0.001 s", "15 % t = 0.015 s", "30 % t = 0.03 s", "99 % t = 0.099 s", "100 % t = 0.1 s"]
