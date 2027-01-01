"""The measuring itself, on made-up trajectories with known answers."""
import numpy as np
import pytest

from exactcontact import CASES, Run, Scene, measure, moved
from exactcontact.scene import G

SCENE = Scene("box", (0.05, 0.05, 0.025), force=(1.0, 0.0, 0.0))


def run_with_speed(speed):
    t = np.linspace(0.001, 2.0, 2000)
    v = np.zeros((len(t), 3))
    v[:, 0] = speed(t)
    return Run(t, v, np.zeros((len(t), 3)), np.zeros(len(t)))


def test_slow_creep_is_held():
    assert not moved(SCENE, run_with_speed(lambda t: np.full(len(t), 0.002)))


def test_slowing_down_after_the_ramp_is_held():
    assert not moved(SCENE, run_with_speed(lambda t: 0.3 * np.exp(-4 * t)))


def test_speeding_up_is_moved():
    assert moved(SCENE, run_with_speed(lambda t: 0.05 * t))


def test_one_jittery_sample_is_not_speeding_up():
    """A body resting on a single contact point jitters by a few mm/s."""
    light = Scene("box", (0.05, 0.05, 0.025), force=(0.1, 0.0, 0.0))

    def speed(t):
        v = np.full(len(t), 0.001)
        v[-1] = 0.006
        return v

    assert not moved(light, run_with_speed(speed))


def rigid_block(scene):
    """A perfect Coulomb block on a level floor."""
    t = np.arange(1, 2001) * 0.001
    push = np.array([np.hypot(*scene.load_at(x)[0][:2]) for x in t])
    a = np.clip(push / scene.mass - scene.mu * G, 0, None)
    return run_with_speed(lambda _: np.cumsum(a) * 0.001)


@pytest.mark.parametrize("name", ["slide", "slide-diagonal"])
def test_perfect_block_scores_one(name):
    # the 1 % tolerance of `moved` is the whole error
    assert measure(CASES[name], rigid_block) == pytest.approx(1.01, abs=0.005)


def test_a_block_that_does_not_move_has_no_grip_creep():
    case = CASES["grip-creep"]
    assert measure(case, lambda scene: run_with_speed(np.zeros_like)) == case.exact == 0.0
