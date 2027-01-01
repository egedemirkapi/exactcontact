"""Can a MuJoCo option remove the twist error? And moving the contact points?

A flat face touches the floor at points on its rim. This runs the two twist cases
with options that are natural to try, then with the collision face made smaller so
that the rim sits at the mean radius of the real face (same mass and inertia).
"""
import mujoco
import numpy as np

from exactcontact import CASES, measure, reference
from exactcontact.__main__ import cell
from exactcontact.engines import mujoco as engine


def option(**values):
    def edit(m, scene):
        for name, value in values.items():
            setattr(m.opt, name, value)
    return edit


def every_geom(field, value):
    def edit(m, scene):
        getattr(m, field)[:] = value
    return edit


def rim_at_mean_radius(m, scene):
    """Shrink what collides, not the body: mass and inertia are set on their own."""
    mean = reference.mean_radius(scene.shape, scene.size)
    if scene.shape == "box":
        m.geom_size[1, :2] = mean / np.sqrt(2)  # the corners end up at the mean radius
    else:
        m.geom_size[1, 0] = mean


OPTIONS = {
    "as in the table": option(),
    "noslip_iterations 10": option(noslip_iterations=10),
    "iterations 1000, tolerance 0": option(iterations=1000, tolerance=0),
    "solver CG": option(solver=mujoco.mjtSolver.mjSOL_CG),
    "solver PGS, 1000 iterations": option(solver=mujoco.mjtSolver.mjSOL_PGS, iterations=1000),
    "impratio 100": option(impratio=100),
    "integrator implicitfast": option(integrator=mujoco.mjtIntegrator.mjINT_IMPLICITFAST),
    "integrator RK4": option(integrator=mujoco.mjtIntegrator.mjINT_RK4),
    "solref 0.002 1": every_geom("geom_solref", (0.002, 1)),
    "solimp 0.99 0.999": every_geom("geom_solimp", (0.99, 0.999, 0.001, 0.5, 2)),
    "condim 4 (torsional friction)": every_geom("geom_condim", 4),
    "condim 6": every_geom("geom_condim", 6),
}


def simulate(edit, setting):
    """The MuJoCo engine of the table, with `edit(model, scene)` applied to its model."""
    def run(scene):
        build = engine.model

        def edited(*args, **kwargs):
            m = build(*args, **kwargs)
            edit(m, scene)
            return m

        engine.model = edited
        try:
            return engine.simulate(scene, setting)
        finally:
            engine.model = build
    return run


def table(rows, cases):
    columns = [(c, s) for c in cases for s in engine.SETTINGS]
    print("| MuJoCo with | " + " | ".join(f"{c} {s}" for c, s in columns) + " |")
    print("|---" * (len(columns) + 1) + "|")
    for name, edit in rows.items():
        row = [cell(CASES[c], measure(CASES[c], simulate(edit, s))) for c, s in columns]
        print(f"| {name} | " + " | ".join(row) + " |", flush=True)


if __name__ == "__main__":
    print(f"MuJoCo {mujoco.__version__}\n")
    table(OPTIONS, ["twist-square", "twist-disc"])
    print()
    table({"face as it is": option(), "rim at the mean radius": rim_at_mean_radius},
          ["twist-square", "twist-disc", "slide", "slide-diagonal", "slide-and-twist", "tip"])
