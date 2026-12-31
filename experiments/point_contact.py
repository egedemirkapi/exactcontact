"""Drake's single point contact under a flat box, pushed at 3 times the friction limit.

Prints the mean contact force over the last 1.4 s of a 2 s run, for each discrete
contact approximation. Coulomb friction cannot exceed mu = 0.5 times the normal force.
"""
import numpy as np
from pydrake.multibody.plant import DiscreteContactApproximation

from exactcontact import CASES
from exactcontact.engines import drake


def mean_contact_force(approximation):
    """From momentum: m a = applied force + m g + contact force."""
    scene = CASES["slide"].scene(3.0)
    run = drake.simulate(scene, "point", approximation=approximation)
    start = np.searchsorted(run.t, 0.6)
    acceleration = (run.v[-1] - run.v[start]) / (run.t[-1] - run.t[start])
    return scene.mass * (acceleration + [0, 0, 9.81]) - np.array(scene.force)


if __name__ == "__main__":
    print("default:", DiscreteContactApproximation.kLagged.name)
    for name in ("kLagged", "kSap", "kSimilar"):
        x, y, z = mean_contact_force(name)
        print(f"{name:9s} friction {np.hypot(x, y):.2f} N, normal {z:.2f} N, "
              f"ratio {np.hypot(x, y) / z:.2f}")
