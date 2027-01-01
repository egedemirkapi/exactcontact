"""The cases. To add one, write a function returning a Case and list it in CASES.

A "hold" case asks: the load is `ratio` times the exact limit; what is the largest
ratio at which the body stays put? The exact answer is 1.
A "value" case measures one number and has its own exact answer.
"""
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from . import reference
from .scene import G, Scene

SQUARE = (0.05, 0.05, 0.025)
DISC = (0.05, 0.025)


@dataclass(frozen=True)
class Case:
    name: str
    about: str
    kind: str                  # "hold" or "value"
    scene: Callable            # hold: scene(ratio) -> Scene; value: scene() -> Scene
    exact: float = 1.0
    value: Callable = None     # value cases only: value(scene, run) -> float


def _slide(name, angle, about):
    def scene(ratio):
        s = Scene("box", SQUARE)
        f = ratio * s.mu * s.mass * G
        return Scene("box", SQUARE, force=(f * np.cos(angle), f * np.sin(angle), 0.0))
    return Case(name, about, "hold", scene)


def _twist(name, shape, size, about):
    def scene(ratio):
        s = Scene(shape, size)
        torque = ratio * s.mu * s.mass * G * reference.mean_radius(shape, size)
        return Scene(shape, size, torque=(0.0, 0.0, torque))
    return Case(name, about, "hold", scene)


def _slide_and_twist():
    arm = reference.mean_radius("box", SQUARE)
    limit = reference.load_limit("box", SQUARE, (1.0, 0.0), arm)

    def scene(ratio):
        s = Scene("box", SQUARE)
        f = ratio * limit * s.mu * s.mass * G
        return Scene("box", SQUARE, force=(f, 0.0, 0.0), torque=(0.0, 0.0, f * arm))
    return Case("slide-and-twist", "square face, force and torque together", "hold", scene)


def _tip():
    half_width, half_height = 0.03, 0.1

    def scene(ratio):
        s = Scene("box", (half_width, half_width, half_height))
        # a horizontal push at the top face: it tips about an edge before it slides
        f = ratio * s.mass * G * half_width / (2 * half_height)
        return Scene("box", s.size, force=(f, 0.0, 0.0),
                     torque=(0.0, f * half_height, 0.0))
    return Case("tip", "tall block pushed at the top, tips before it slides", "hold", scene)


def _ball():
    return Scene("sphere", (0.05,), velocity=(1.0, 0.0, 0.0), duration=0.5)


def _speed(run, time):
    return float(run.v[np.searchsorted(run.t, time - 1e-9), 0])


def _roll():
    # sliding ends at 2 v / (7 mu g) = 0.058 s
    return Case("roll", "sliding ball, speed once it rolls (at 0.1 s)", "value", _ball,
                reference.rolling_speed_ratio("sphere"),
                lambda s, run: _speed(run, 0.1) / s.velocity[0])


def _coast():
    # a rigid ball rolling on a flat floor never slows down
    return Case("coast", "rolling ball, share of its speed kept from 0.1 to 0.5 s",
                "value", _ball, 1.0, lambda s, run: _speed(run, 0.5) / _speed(run, 0.1))


def _grip_creep():
    half = (0.02, 0.02, 0.01)

    def scene():
        s = Scene("box", half, mass=0.05, squeeze=10.0)
        # both faces hold 2 mu N; pull with half of that
        pull = reference.grip_limit(s.mu, s.squeeze) / 2
        return Scene("box", half, mass=s.mass, force=(pull, 0.0, 0.0), squeeze=s.squeeze)

    def creep(s, run):
        half = len(run.t) // 2
        if np.abs(run.v[half:, 2]).max() > 0.01:
            raise RuntimeError("the gripped block is not steady (it hops or is thrown out of the jaws)")
        return 1000 * float(run.v[half:, 0].mean())
    return Case("grip-creep", "gripped block pulled with half its limit, creep in mm/s",
                "value", scene, 0.0, creep)


CASES = {c.name: c for c in [
    _slide("slide", 0.0, "square block pushed along a face axis"),
    _slide("slide-diagonal", np.pi / 4, "the same block pushed at 45 degrees"),
    _twist("twist-square", "box", SQUARE, "square face turned about its centre"),
    _twist("twist-disc", "cylinder", DISC, "disc face turned about its centre"),
    _slide_and_twist(),
    _tip(),
    _roll(),
    _coast(),
    _grip_creep(),
]}
