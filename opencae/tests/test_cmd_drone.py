"""Console commands for drone projects and the Results Hub: drone run, drone results, hub add, hub list."""
import os
import shutil
from pathlib import Path

import pytest

EX = Path(__file__).resolve().parent.parent / "examples" / "drones" / "quad250"


@pytest.fixture()
def eng(tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from opencae.engine.engine import Engine
    return Engine()


def test_drone_run_mass_and_hub(eng, tmp_path):
    proj = tmp_path / "quad"
    shutil.copytree(EX, proj, ignore=shutil.ignore_patterns("results"))
    r = eng.execute(f'drone run "{proj}" only=mass')
    assert r.ok, r.text
    assert r.data["analyses"]["mass"] in ("ok", "conditional")
    assert "not flight approval" in r.text
    r = eng.execute(f'drone results "{proj}"')
    assert r.ok and r.data["analyses"]["mass"]
    r = eng.execute(f'hub add "{proj}"')
    assert r.ok and r.data["kind"] == "drone"
    r = eng.execute("hub list")
    assert any(str(proj) in row[2] for row in r.table.rows)


def test_drone_run_rejects_bad_input(eng, tmp_path):
    assert eng.execute(f'drone run "{tmp_path}"').kind == "err"                  # no drone.json
    proj = tmp_path / "quad"
    shutil.copytree(EX, proj, ignore=shutil.ignore_patterns("results"))
    assert eng.execute(f'drone run "{proj}" only=aero').kind == "err"           # unknown analysis
