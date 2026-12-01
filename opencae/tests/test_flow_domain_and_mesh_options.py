"""domain= / upstream= / lateral= / symmetry= on fluid runs, and curvature= on assign mesh."""
import pytest

from opencae.engine.cmd_run import DOMAIN_PRESETS, domain_settings
from opencae.engine.core import CommandError


def test_presets_and_overrides():
    assert domain_settings({}) == {}
    assert domain_settings({"domain": "compact"}) == dict(zip(("upstream", "downstream", "lateral"),
                                                              DOMAIN_PRESETS["compact"]))
    d = domain_settings({"domain": "compact", "lateral": "1.5", "symmetry": "+y"})
    assert d["lateral"] == 1.5 and d["upstream"] == 1.0 and d["symmetry"] == "+y"
    assert domain_settings({"symmetry": "off"}) == {"symmetry": ""}


@pytest.mark.parametrize("opts", [{"domain": "tiny"}, {"upstream": "0.1"}, {"lateral": "abc"}, {"symmetry": "sideways"}])
def test_bad_domain_options(opts):
    with pytest.raises(CommandError):
        domain_settings(opts)


import os
from opencae.tests.test_bond_and_payload import _box, _write_step


@pytest.fixture()
def eng(tmp_path, monkeypatch):
    monkeypatch.setenv("OPENCAE_HOME", str(tmp_path / "home"))
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from opencae.engine.engine import Engine
    e = Engine()
    e.execute(f'import "{_write_step(tmp_path / "block.step", {"block": _box(0, 0, 0, 100, 50, 20)})}"')
    return e


def test_flow_box_size_follows_options(eng):
    eng.execute("run fluid on block speed=5m/s dir=+x domain=compact")
    p, s = eng.session.project, eng.session
    feat = next(f for f in p.geometry.features if f.kind == "enclosure")
    assert (feat.params["upstream"], feat.params["downstream"], feat.params["lateral"]) == DOMAIN_PRESETS["compact"]
    lo, hi = s.bodies[feat.id].bbox
    assert hi[0] - lo[0] == pytest.approx(100 * (1 + 1 + 2), rel=1e-3)
    assert hi[1] - lo[1] == pytest.approx(50 + 2 * 75, rel=1e-3)
    eng.execute("run fluid on block lateral=1.5")          # resize the existing box, the study is rebuilt
    feat = next(f for f in p.geometry.features if f.kind == "enclosure")
    assert feat.params["lateral"] == 1.5
    assert sum(1 for x in p.studies if x.analysis.analysis_type.startswith("cfd")) == 1


def test_curvature_option(eng):
    eng.execute("assign mesh 5mm order=1 curvature=0 to block")
    r = eng.execute("assign mesh 5mm order=1 curvature=0 to block")
    assert r.ok, r.text
    st = next(x for x in eng.session.project.studies if x.analysis_body_ids() and not x.analysis.analysis_type.startswith("cfd"))
    assert st.mesh_settings.curvature_points == 0 and st.mesh_settings.element_order == 1
