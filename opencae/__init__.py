"""OpenCAE Studio 2.0 - unified CAD, meshing, finite element (CalculiX), flow (OpenFOAM), motion (MuJoCo) and a
command engine for the console, the CLI and agents."""
import os as _os
import shutil as _shutil
from pathlib import Path as _Path

__version__ = "2.0.0"
APP_NAME = "OpenCAE Studio 2.0"
HOME_DIRNAME = ".opencae2"      # 2.0 keeps its own settings, logs and projects; 1.0 uses ~/.opencae


def home() -> _Path:
    """The user folder of this version: ``$OPENCAE_HOME`` or ``~/.opencae2``."""
    return _Path(_os.environ.get("OPENCAE_HOME") or (_Path.home() / HOME_DIRNAME))


def _init_home() -> None:
    """2.0 runs beside 1.0 without touching it: ``OPENCAE_HOME`` defaults to ``~/.opencae2`` for every part of the
    program (app, CLI, workers). On the first start the 1.0 ``settings.json`` (solver paths) is copied once; nothing
    in ``~/.opencae`` is ever written."""
    if _os.environ.get("OPENCAE_HOME"):
        return
    h = _Path.home() / HOME_DIRNAME
    _os.environ["OPENCAE_HOME"] = str(h)
    try:
        old = _Path.home() / ".opencae" / "settings.json"
        new = h / "settings.json"
        if old.is_file() and not new.exists():
            h.mkdir(parents=True, exist_ok=True)
            _shutil.copy2(old, new)
    except OSError:
        pass


_init_home()
