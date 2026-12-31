"""Engines. Each module has SETTINGS (names) and simulate(scene, setting) -> Run.

To add an engine, write such a module and list it in NAMES.
"""
from functools import partial
from importlib import import_module

NAMES = ("mujoco", "mujoco_warp", "drake", "newton")


def load(name):
    return import_module(f"{__name__}.{name}")


def available():
    """(label, simulate) for every setting of every installed engine."""
    for name in NAMES:
        try:
            module = load(name)
        except ModuleNotFoundError as error:
            if error.name not in ("mujoco", "mujoco_warp", "warp", "pydrake", "newton"):
                raise
            continue
        for setting in module.SETTINGS:
            yield f"{name} {setting}", partial(module.simulate, setting=setting)
