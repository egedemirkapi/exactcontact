"""What every engine is asked to simulate, and what it gives back.

A scene is one solid body resting on a horizontal floor (top face at z = 0) under
gravity. A force and a torque fixed in the world frame act at its centre of mass.
They rise linearly from zero over `ramp` seconds and then stay, because the exact
answers are for loads applied slowly. SI units.

With `squeeze` > 0 the body is gripped instead: there is no gravity, and a flat jaw
that can only move vertically presses it onto the floor (the other jaw) with that
force. The jaw force rises over the first `ramp` seconds, the loads over the next.
"""
from dataclasses import dataclass

import numpy as np

G = 9.81
JAW_HALF = (0.5, 0.5, 0.01)     # m; far wider than the body, so it cannot slide off
JAW_MASS = 0.1                  # kg


@dataclass(frozen=True)
class Scene:
    shape: str                      # "box", "cylinder" (axis vertical) or "sphere"
    size: tuple                     # box: half sizes; cylinder: (r, half height); sphere: (r,)
    mass: float = 0.5
    mu: float = 0.5                 # Coulomb friction between body and floor
    force: tuple = (0.0, 0.0, 0.0)
    torque: tuple = (0.0, 0.0, 0.0)
    velocity: tuple = (0.0, 0.0, 0.0)  # initial velocity of the centre of mass
    duration: float = 2.0
    ramp: float = 0.25
    squeeze: float = 0.0            # N, force of each jaw; 0: resting under gravity

    @property
    def gravity(self):
        return 0.0 if self.squeeze else G

    def _rise(self, t):
        return min(1.0, max(0.0, t / self.ramp)) if self.ramp else 1.0

    def squeeze_at(self, t):
        return self._rise(t) * self.squeeze

    def load_at(self, t):
        """(force, torque) at time t."""
        s = self._rise(t - self.ramp if self.squeeze else t)
        return [s * f for f in self.force], [s * q for q in self.torque]

    @property
    def half_height(self):
        return {"box": lambda: self.size[2], "cylinder": lambda: self.size[1],
                "sphere": lambda: self.size[0]}[self.shape]()

    @property
    def inertia(self):
        """Principal moments of the uniform solid, the same for every engine."""
        m = self.mass
        if self.shape == "box":
            x, y, z = self.size
            return (m / 3 * (y * y + z * z), m / 3 * (x * x + z * z), m / 3 * (x * x + y * y))
        if self.shape == "cylinder":
            r, h = self.size
            side = m * (3 * r * r + (2 * h) ** 2) / 12
            return (side, side, m * r * r / 2)
        r = self.size[0]
        return (0.4 * m * r * r,) * 3


@dataclass
class Run:
    """One sample per time step; world frame."""
    t: np.ndarray       # (n,)
    v: np.ndarray       # (n, 3) velocity of the centre of mass
    w: np.ndarray       # (n, 3) angular velocity
    tilt: np.ndarray    # (n,) angle between the body's z axis and vertical, rad
