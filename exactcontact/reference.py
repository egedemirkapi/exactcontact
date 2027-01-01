"""Exact answers for a rigid body with Coulomb friction. No simulator is used here.

Flat faces assume uniform pressure. That is what a rigid flat face on a bed of
independent springs (a Winkler foundation) gives when it rests level. A hollow or
slightly curved real face has another pressure, and another answer.
"""
import numpy as np


def _midpoints(n):
    return (np.arange(n) + 0.5) / n


def face_points(shape, size, n=400):
    """Equal-area points covering the bottom face, as an (N, 2) array."""
    if shape == "box":
        u = 2 * _midpoints(n) - 1
        x, y = np.meshgrid(u * size[0], u * size[1])
    else:
        r, a = np.meshgrid(size[0] * np.sqrt(_midpoints(n)), 2 * np.pi * _midpoints(n))
        x, y = r * np.cos(a), r * np.sin(a)
    return np.column_stack([x.ravel(), y.ravel()])


def mean_radius(shape, size):
    """Mean distance of the face from its centre: twist torque = mu m g times this."""
    if shape == "cylinder":
        return 2 * size[0] / 3
    if size[0] != size[1]:
        raise ValueError("closed form is for square faces")
    return size[0] * (np.sqrt(2) + np.log(1 + np.sqrt(2))) / 3


def load_limit(shape, size, force, torque):
    """Largest s such that friction can hold s * (force, torque), for unit mu m g.

    The maximum work principle: s = min over motions (vx, vy, w) doing unit work
    against the load of the friction power, mean |v + w x r|. The power is convex
    in the motion, so a shrinking search over the plane of unit work finds it.
    """
    points = face_points(shape, size, 120)
    load = np.array([force[0], force[1], torque], float)
    length = size[0]
    # work in (vx, vy, w * length) so all three have the same unit
    scaled = load / [1, 1, length]
    base = scaled / scaled.dot(scaled)
    basis = np.linalg.svd(scaled[None])[2][1:]

    def power(c):
        vx, vy, wl = base + c @ basis
        w = wl / length
        return np.hypot(vx - w * points[:, 1], vy + w * points[:, 0]).mean()

    best, span = np.zeros(2), 4 / np.linalg.norm(scaled)
    steps = np.linspace(-1, 1, 9)
    for _ in range(30):
        trials = [best + span * np.array([i, j]) for i in steps for j in steps]
        best = min(trials, key=power)
        span *= 0.5
    return power(best)


def grip_limit(mu, squeeze):
    """Largest pull a flat body gripped between two jaws holds: each face gives mu N.

    Below it a rigid Coulomb body does not move at all.
    """
    return 2 * mu * squeeze


def rolling_speed_ratio(shape):
    """Final speed / initial speed of a body set sliding without spin, once it rolls."""
    if shape != "sphere":
        raise ValueError("sphere only")
    return 5 / 7
