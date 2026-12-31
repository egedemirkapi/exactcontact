"""A few results that pin the engine modules down. Skipped if an engine is missing."""
from functools import partial

import numpy as np
import pytest

from exactcontact import CASES, Scene, measure, moved


def ratio(case, simulate):
    return measure(CASES[case], simulate) / CASES[case].exact


@pytest.fixture
def mujoco_engine():
    pytest.importorskip("mujoco")
    from exactcontact.engines import mujoco
    return mujoco


@pytest.fixture
def drake_engine():
    pytest.importorskip("pydrake")
    from exactcontact.engines import drake
    return drake


@pytest.mark.parametrize("shape,size", [("box", (0.02, 0.03, 0.04)),
                                        ("cylinder", (0.05, 0.02)), ("sphere", (0.05,))])
def test_inertia_is_that_of_the_solid(mujoco_engine, shape, size):
    import mujoco
    text = f'<geom type="{shape}" size="{" ".join(map(str, size))}" mass="0.5"/>'
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><worldbody><body><freejoint/>{text}</body></worldbody></mujoco>")
    assert sorted(model.body_inertia[1]) == pytest.approx(
        sorted(Scene(shape, size).inertia))


def test_mujoco_pyramidal_cone_is_weaker_at_45_degrees(mujoco_engine):
    simulate = partial(mujoco_engine.simulate, setting="default")
    assert ratio("slide-diagonal", simulate) == pytest.approx(1 / np.sqrt(2), abs=0.02)


@pytest.mark.parametrize("setting,expected", [("default", 1.71), ("elliptic", 1.87)])
def test_mujoco_square_twist(mujoco_engine, setting, expected):
    simulate = partial(mujoco_engine.simulate, setting=setting)
    assert ratio("twist-square", simulate) == pytest.approx(expected, abs=0.03)


def test_box_mesh_is_closed_and_faces_outwards(drake_engine):
    half = (0.01, 0.02, 0.03)
    lines = drake_engine.box_obj(half, 3).splitlines()
    points = np.array([row.split()[1:] for row in lines if row[0] == "v"], float)
    faces = np.array([row.split()[1:] for row in lines if row[0] == "f"], int) - 1
    a, b, c = (points[faces[:, i]] for i in range(3))
    volume = np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6
    assert volume == pytest.approx(8 * np.prod(half))


def test_drake_square_twist_depends_on_the_box_mesh(drake_engine):
    coarse = partial(drake_engine.simulate, setting="hydroelastic")
    fine = partial(drake_engine.simulate, setting="hydroelastic-fine")
    assert ratio("twist-square", coarse) == pytest.approx(0.88, abs=0.02)
    assert ratio("twist-square", fine) == pytest.approx(1.0, abs=0.02)


def test_drake_refuses_an_unknown_setting(drake_engine):
    with pytest.raises(ValueError):
        drake_engine.simulate(CASES["slide"].scene(1.0), "hydro")


@pytest.mark.parametrize("step,low,high", [(0.001, -0.1, 0.1), (0.0001, 17.0, 18.0)])
def test_drake_point_contact_push_depends_on_the_time_step(drake_engine, step, low, high):
    """Pushed at 3 times the limit a rigid box reaches 17.99 m/s. At 1 ms Drake's
    default point contact barely moves it."""
    run = drake_engine.simulate(CASES["slide"].scene(3.0), "point", step=step)
    assert low < run.v[-1, 0] < high


@pytest.fixture
def warp_engine():
    pytest.importorskip("mujoco_warp")
    from exactcontact.engines import mujoco_warp
    return mujoco_warp


# two runs each side of the MuJoCo C value, because a full bisection takes a minute on CPU
@pytest.mark.parametrize("setting,case,held,moves", [
    ("default", "slide-diagonal", 0.69, 0.73),
    ("default", "twist-square", 1.68, 1.74),
    ("elliptic", "twist-square", 1.83, 1.89),
])
def test_mujoco_warp_breaks_away_where_mujoco_does(warp_engine, setting, case, held, moves):
    for load, expected in [(held, False), (moves, True)]:
        scene = CASES[case].scene(load)
        assert moved(scene, warp_engine.simulate(scene, setting)) is expected
