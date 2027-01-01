"""A few results that pin the engine modules down. Skipped if an engine is missing."""
import runpy
from functools import partial
from pathlib import Path

import numpy as np
import pytest

from exactcontact import CASES, Scene, measure, moved, reference
from exactcontact.scene import JAW_HALF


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


@pytest.fixture
def newton_engine():
    pytest.importorskip("newton")
    from exactcontact.engines import newton
    return newton


def test_newton_gets_the_mass_inertia_and_friction_of_the_scene(newton_engine):
    scene = CASES["twist-disc"].scene(1.0)
    model = newton_engine.model(scene)
    assert model.body_mass.numpy() == pytest.approx([scene.mass])
    assert np.diag(model.body_inertia.numpy()[0]) == pytest.approx(scene.inertia)
    assert model.shape_material_mu.numpy() == pytest.approx([scene.mu] * 2)


# a box on four corner points: 1.85 in twist (corner radius / mean radius)
@pytest.mark.parametrize("setting", ["xpbd", "semi_implicit"])
@pytest.mark.parametrize("case,held,moves", [
    ("slide-diagonal", 0.98, 1.04),
    ("twist-square", 1.82, 1.90),
])
def test_newton_breakaway(newton_engine, setting, case, held, moves):
    for load, expected in [(held, False), (moves, True)]:
        scene = CASES[case].scene(load)
        assert moved(scene, newton_engine.simulate(scene, setting)) is expected


@pytest.mark.parametrize("kd,tumbles", [(100.0, True), (30.0, False)])
def test_newton_semi_implicit_at_2_ms_needs_less_contact_damping(newton_engine, monkeypatch,
                                                                 kd, tumbles):
    """At 5 % of the friction limit a box must stay put. With the default kd it flips."""
    original = newton_engine.newton.ModelBuilder

    def builder(**kwargs):
        made = original(**kwargs)
        made.default_shape_cfg.kd = kd
        return made

    monkeypatch.setattr(newton_engine.newton, "ModelBuilder", builder)
    run = newton_engine.simulate(CASES["slide"].scene(0.05), "semi_implicit", step=0.002)
    assert bool(run.tilt.max() > 1.0) is tumbles


def test_newton_refuses_an_unknown_setting(newton_engine):
    with pytest.raises(ValueError):
        newton_engine.simulate(CASES["slide"].scene(1.0), "vbd")


@pytest.fixture
def twist_settings(mujoco_engine):
    path = Path(__file__).parents[1] / "experiments" / "twist_settings.py"
    return runpy.run_path(str(path))


@pytest.mark.parametrize("name,options", [("noslip_iterations 10", (10, 10.0)),
                                          ("impratio 100", (0, 100.0))])
def test_mujoco_twist_option_reaches_the_solver_and_changes_nothing(
        twist_settings, monkeypatch, name, options):
    import mujoco
    seen = set()
    step = mujoco.mj_step

    def spy(m, d):
        seen.add((m.opt.noslip_iterations, m.opt.impratio))
        step(m, d)

    monkeypatch.setattr(mujoco, "mj_step", spy)
    simulate = twist_settings["simulate"](twist_settings["OPTIONS"][name], "elliptic")
    assert ratio("twist-square", simulate) == pytest.approx(1.86, abs=0.02)
    assert seen == {options}


def test_mujoco_twist_is_exact_with_the_rim_at_the_mean_radius_and_tips_early(twist_settings):
    simulate = twist_settings["simulate"](twist_settings["rim_at_mean_radius"], "elliptic")
    assert ratio("twist-square", simulate) == pytest.approx(1.0, abs=0.02)
    # statics: the support is now this much narrower than the body
    narrower = reference.mean_radius("box", (0.05, 0.05)) / (np.sqrt(2) * 0.05)
    default = twist_settings["simulate"](twist_settings["rim_at_mean_radius"], "default")
    assert ratio("tip", default) == pytest.approx(narrower, abs=0.02)


@pytest.fixture(scope="module")
def twist_yaw():
    pytest.importorskip("mujoco")
    return runpy.run_path(str(Path(__file__).parents[1] / "experiments" / "twist_yaw.py"))


def test_mujoco_default_twist_depends_on_how_the_block_faces(mujoco_engine, twist_yaw):
    def held(setting, degrees):
        return ratio("twist-square", partial(mujoco_engine.simulate, setting=setting,
                                             yaw=np.radians(degrees)))

    assert held("default", 45) == pytest.approx(twist_yaw["corner_limit"](np.pi / 4), abs=0.02)
    assert held("default", 45) - held("default", 0) > 0.1
    assert held("elliptic", 45) == pytest.approx(held("elliptic", 0), abs=0.01)


def test_mujoco_default_square_turns_once_the_load_passes_the_corner_limit(
        mujoco_engine, twist_yaw):
    limit = twist_yaw["corner_limit"](0.0)
    assert limit == pytest.approx(1.307, abs=0.001)

    def turned(load):
        return twist_yaw["turned"](mujoco_engine.simulate(
            CASES["twist-square"].scene(load), "default"))

    assert turned(limit - 0.03) < 3
    assert turned(limit + 0.09) > 10


# exact answer 0: a rigid block pulled with half of what the two jaws can hold stays
@pytest.mark.parametrize("setting,creep", [("default", 18.5), ("elliptic", 0.75)])
def test_mujoco_gripped_block_creeps(mujoco_engine, setting, creep):
    simulate = partial(mujoco_engine.simulate, setting=setting)
    assert measure(CASES["grip-creep"], simulate) == pytest.approx(creep, rel=0.03)


def test_warp_gripped_block_creeps_like_mujoco(warp_engine):
    assert measure(CASES["grip-creep"], warp_engine.simulate) == pytest.approx(18.5, rel=0.03)


def test_drake_hydroelastic_holds_a_gripped_block(drake_engine):
    simulate = partial(drake_engine.simulate, setting="hydroelastic")
    assert 0 <= measure(CASES["grip-creep"], simulate) < 0.1


@pytest.mark.parametrize("share,tolerance", [(0.5, 1e-4), (0.9, 1e-4), (0.5, 1e-3)])
def test_drake_grip_creep_is_its_stiction_regularisation(drake_engine, share, tolerance):
    base = CASES["grip-creep"].scene()
    pull = share * reference.grip_limit(base.mu, base.squeeze)
    scene = Scene("box", base.size, mass=base.mass, force=(pull, 0.0, 0.0), squeeze=base.squeeze)
    run = drake_engine.simulate(scene, "hydroelastic", stiction_tolerance=tolerance)
    expected = 1000 * tolerance * share / np.sqrt(1 - share**2)
    assert CASES["grip-creep"].value(scene, run) == pytest.approx(expected, rel=0.01)


def test_drake_small_stiction_tolerance_needs_a_small_time_step(drake_engine):
    case = CASES["grip-creep"]
    simulate = partial(drake_engine.simulate, setting="hydroelastic", stiction_tolerance=1e-5)
    expected = 1000 * 1e-5 * 0.5 / np.sqrt(0.75)
    assert measure(case, partial(simulate, step=0.001)) > 2 * expected
    assert measure(case, partial(simulate, step=0.00025)) == pytest.approx(expected, rel=0.01)


def test_newton_xpbd_grip_creep_shrinks_with_iterations(newton_engine):
    case = CASES["grip-creep"]
    default = measure(case, newton_engine.simulate)
    more = measure(case, partial(newton_engine.simulate, iterations=50))
    assert default == pytest.approx(182, rel=0.05)
    assert more < default / 20


# 6 N is well inside the 10 N Coulomb limit; 12 N is past it, so friction reads the limit
@pytest.mark.parametrize("weighting,share,expected", [
    (True, 0.6, 5.0), (False, 1.2, 10.0)])
def test_newton_xpbd_contact_weighting_halves_grip_friction(newton_engine, weighting, share,
                                                             expected):
    base = CASES["grip-creep"].scene()
    pull = share * reference.grip_limit(base.mu, base.squeeze)
    scene = Scene("box", base.size, mass=base.mass, force=(pull, 0.0, 0.0),
                  squeeze=base.squeeze, duration=0.6)
    run = newton_engine.simulate(scene, iterations=50, rigid_contact_con_weighting=weighting)
    assert run.v[:, 0].sum() * (run.t[1] - run.t[0]) < JAW_HALF[0]    # still between the jaws
    late = run.t > 2 * scene.ramp
    friction = pull - scene.mass * np.polyfit(run.t[late], run.v[late, 0], 1)[0]
    assert friction == pytest.approx(expected, rel=0.02)


def test_newton_xpbd_without_contact_weighting_holds_past_half(newton_engine):
    base = CASES["grip-creep"].scene()
    pull = 0.9 * reference.grip_limit(base.mu, base.squeeze)
    scene = Scene("box", base.size, mass=base.mass, force=(pull, 0.0, 0.0), squeeze=base.squeeze)
    run = newton_engine.simulate(scene, iterations=50, rigid_contact_con_weighting=False)
    assert abs(CASES["grip-creep"].value(scene, run)) < 2


# weighted: the share of friction is jaw contacts / box contacts; unweighted: all of it
@pytest.mark.parametrize("balls,weighting,expected", [
    (1, True, 1 / 5), (2, True, 2 / 6), (0, True, 4 / 8), (1, False, 1.0)])
def test_newton_xpbd_friction_share_follows_contact_counts(newton_engine, balls, weighting,
                                                           expected):
    script = Path(__file__).resolve().parents[1] / "experiments" / "friction_cap.py"
    share = runpy.run_path(str(script))["share"]
    assert share(balls, weighting=weighting) == pytest.approx(expected, abs=0.015)


@pytest.mark.parametrize("engine", ["drake_engine", "newton_engine"])
def test_a_hopping_grip_is_not_given_a_number(request, engine):
    module = request.getfixturevalue(engine)
    setting = "point" if engine == "drake_engine" else "semi_implicit"
    with pytest.raises(RuntimeError, match="not steady"):
        measure(CASES["grip-creep"], partial(module.simulate, setting=setting))


@pytest.mark.parametrize("setting", ["default", "elliptic"])
def test_mujoco_jaws_together_give_the_coulomb_friction(mujoco_engine, setting):
    """Pulled past the limit, the block accelerates by what the friction does not take up."""
    base = CASES["grip-creep"].scene()
    limit = reference.grip_limit(base.mu, base.squeeze)
    scene = Scene("box", base.size, mass=base.mass, force=(1.2 * limit, 0.0, 0.0),
                  squeeze=base.squeeze, duration=0.6)
    run = mujoco_engine.simulate(scene, setting)
    assert run.v[:, 0].sum() * (run.t[1] - run.t[0]) < JAW_HALF[0]    # still between the jaws
    late = run.t > 2 * scene.ramp                                     # loads are at full
    friction = 1.2 * limit - scene.mass * np.polyfit(run.t[late], run.v[late, 0], 1)[0]
    assert friction == pytest.approx(limit, rel=0.02)


def test_a_grip_replaces_gravity_and_comes_before_the_load():
    scene = CASES["grip-creep"].scene()
    assert scene.gravity == 0.0
    assert scene.squeeze_at(scene.ramp) == scene.squeeze
    assert scene.load_at(scene.ramp)[0] == [0.0, 0.0, 0.0]


@pytest.mark.parametrize("name,setting", [("mujoco", "default"), ("drake", "hydroelastic"),
                                          ("newton", "xpbd")])
def test_gripped_block_stays_level(request, name, setting):
    module = request.getfixturevalue(f"{name}_engine")
    assert module.simulate(CASES["grip-creep"].scene(), setting).tilt.max() < 0.01
