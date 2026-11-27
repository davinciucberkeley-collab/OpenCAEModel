"""Attach something to the Motion workspace once it exists (the workspace is created on first use)."""
from __future__ import annotations

import logging
from typing import Callable

log = logging.getLogger("opencae.console2")


def on_workspace(win, fn: Callable) -> bool:
    """Call ``fn(workspace)`` now (if the Motion workspace exists) or right after it is created. False when the Motion
    extension is not installed."""
    ext = getattr(win, "extensions", {}).get("opencae.ui.assembly")
    if ext is None:
        log.warning("the Motion extension is not installed: cannot attach panels to it")
        return False
    if getattr(ext, "_ws", None) is not None:
        fn(ext._ws)
        return True
    orig = ext.workspace

    def workspace():
        fresh = getattr(ext, "_ws", None) is None
        ws = orig()
        if fresh:
            try:
                fn(ws)
            except Exception:  # noqa: BLE001 - a panel must never break the workspace
                log.exception("attaching a panel to the Motion workspace failed")
        return ws
    ext.workspace = workspace
    return True


def add_ribbon_action(win, name: str, text: str, short: str, icon: str, tip: str, slot: Callable,
                      before: str = "mo_settings") -> None:
    """A button on the Motion ribbon page, placed before the action ``before``."""
    tb = getattr(win, "ribbon_bars", {}).get("Motion")
    if tb is None or name in getattr(win, "A", {}):
        return
    act = win._act(name, text, slot, icon, "", tip)
    act.setIconText(short)
    ref = next((a for a in tb.actions() if a.objectName() == before), None)
    if ref is not None:
        tb.insertAction(ref, act)
    else:
        tb.addAction(act)
