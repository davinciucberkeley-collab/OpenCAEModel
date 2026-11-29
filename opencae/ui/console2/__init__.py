"""Console 2.0 of OpenCAE Studio 2.0: the command engine behind the console dock, the Assumptions dock, the Motors and
Kinematics tabs of Motion mode, the generated Help and the first-start welcome card.

``MainWindow.EXTENSIONS`` needs one new entry, placed after ``opencae.ui.jobs``, ``opencae.ui.assembly``,
``opencae.ui.console`` and ``opencae.ui.help``::

    "opencae.ui.console2"

It installs the other three modules itself (``opencae.ui.assumptions_panel``, ``opencae.ui.motors_panel``,
``opencae.ui.kinematics_panel``); each also has its own ``install(main_window)`` and is idempotent.
"""
from __future__ import annotations

import logging

KEY = "opencae.ui.console2"
log = logging.getLogger("opencae.console2")


def install(win):
    import os
    if os.environ.get("OPENCAE_CONSOLE2") == "0":   # the 1.0 console alone (troubleshooting, 1.0 console tests)
        return None
    existing = getattr(win, "extensions", {}).get(KEY) or getattr(win, "_console2", None)
    if existing is not None:
        return existing
    console = getattr(win, "extensions", {}).get("opencae.ui.console")
    if console is None:
        raise RuntimeError("Console 2.0 needs the 1.0 console (opencae.ui.console) to be installed first")
    from opencae.ui.console2.controller import Console2
    ctl = Console2(win, console)
    win._console2 = ctl
    if isinstance(getattr(win, "extensions", None), dict):
        win.extensions[KEY] = ctl
    for mod in ("opencae.ui.assumptions_panel", "opencae.ui.motors_panel", "opencae.ui.kinematics_panel"):
        try:
            import importlib
            importlib.import_module(mod).install(win)
        except Exception:  # noqa: BLE001 - a panel must never take the console down
            log.exception("%s failed to install", mod)
    from PySide6.QtCore import QTimer
    QTimer.singleShot(900, ctl.maybe_welcome)
    return ctl
