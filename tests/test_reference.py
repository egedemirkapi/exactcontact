"""The exact answers, checked without any simulator."""
import numpy as np
import pytest

from exactcontact import reference

SQUARE, DISC = (0.05, 0.05, 0.025), (0.05, 0.025)


@pytest.mark.parametrize("shape,size", [("box", SQUARE), ("cylinder", DISC)])
def test_mean_radius_matches_quadrature(shape, size):
    points = reference.face_points(shape, size)
    assert np.linalg.norm(points, axis=1).mean() == pytest.approx(
        reference.mean_radius(shape, size), rel=1e-4)


def test_load_limit_pure_force_and_pure_twist():
    arm = reference.mean_radius("box", SQUARE)
    assert reference.load_limit("box", SQUARE, (1, 0), 0) == pytest.approx(1, rel=1e-3)
    assert reference.load_limit("box", SQUARE, (0.6, 0.8), 0) == pytest.approx(1, rel=1e-3)
    assert reference.load_limit("box", SQUARE, (0, 0), arm) == pytest.approx(1, rel=1e-3)


def test_load_limit_is_shared_between_force_and_torque():
    arm = reference.mean_radius("box", SQUARE)
    both = reference.load_limit("box", SQUARE, (1, 0), arm)
    # each alone is at its limit at 1, so both together must give way earlier,
    # and half of each is always holdable (the limit set is convex)
    assert 0.5 < both < 1


def test_load_limit_against_every_motion():
    """No motion can dissipate less than the reported limit."""
    points = reference.face_points("box", SQUARE, 120)
    arm = reference.mean_radius("box", SQUARE)
    limit = reference.load_limit("box", SQUARE, (1, 0), arm)
    motions = np.random.default_rng(0).normal(size=(3000, 3))
    for vx, vy, wl in motions:
        w = wl / SQUARE[0]
        work = vx + w * arm
        if work > 0:
            power = np.hypot(vx - w * points[:, 1], vy + w * points[:, 0]).mean()
            assert power / work >= limit - 1e-6


def test_two_jaws_hold_twice_what_one_face_does():
    assert reference.grip_limit(0.5, 10.0) == pytest.approx(10.0)
