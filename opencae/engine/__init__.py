"""OpenCAE Studio 2.0 command engine (headless). See ``opencae.engine.core`` and ``plans/2026-11-27-studio-2/``."""
import importlib
import pkgutil


def load_commands() -> list:
    """Import every ``opencae.engine.cmd_*`` module (each registers its commands). Returns the module names; a module
    that fails to import is skipped and reported, so one broken command file never takes the console down."""
    loaded, failed = [], []
    for m in pkgutil.iter_modules(__path__):
        if m.name.startswith("cmd_"):
            try:
                importlib.import_module(f"{__name__}.{m.name}")
                loaded.append(m.name)
            except Exception as exc:  # noqa: BLE001
                import logging
                logging.getLogger("opencae.engine").exception("command module %s failed: %s", m.name, exc)
                failed.append(m.name)
    return loaded
