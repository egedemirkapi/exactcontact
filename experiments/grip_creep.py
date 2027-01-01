"""Creep of the gripped block at half its limit, over jaw force and time step. Exact: 0.

    python experiments/grip_creep.py
"""
from functools import partial

from exactcontact import CASES, Scene, engines, reference

CASE = CASES["grip-creep"]
FORCES = (2.0, 10.0, 40.0)      # N on each jaw
STEPS = (0.001, 0.00025)        # s


def scene(squeeze):
    base = CASE.scene()
    pull = reference.grip_limit(base.mu, squeeze) / 2
    return Scene(base.shape, base.size, mass=base.mass, force=(pull, 0.0, 0.0), squeeze=squeeze)


def creep(simulate, squeeze):
    s = scene(squeeze)
    try:
        return f"{CASE.value(s, simulate(s)):.2f}"
    except RuntimeError:
        return "failed"


def runners():
    for label, simulate in engines.available():
        for step in STEPS:
            yield f"{label}, {1000 * step:g} ms", partial(simulate, step=step)
        if label.startswith("mujoco "):
            yield f"{label}, 1 ms, noslip 5", partial(simulate, noslip=5)
        if label == "drake hydroelastic":
            yield (f"{label}, 1 ms, stiction tolerance 1e-3",
                   partial(simulate, stiction_tolerance=1e-3))
        if label == "newton xpbd":
            for n in (10, 50):
                yield f"{label}, 1 ms, {n} iterations", partial(simulate, iterations=n)
            yield (f"{label}, 1 ms, 50 iterations, no contact weighting",
                   partial(simulate, iterations=50, rigid_contact_con_weighting=False))


if __name__ == "__main__":
    print("Creep in mm/s of a 50 g block gripped by two jaws, pulled with half of 2 mu N.\n")
    print("| setting | " + " | ".join(f"{f:g} N" for f in FORCES) + " |")
    print("|---" * (len(FORCES) + 1) + "|")
    for label, simulate in runners():
        print(f"| {label} | " + " | ".join(creep(simulate, f) for f in FORCES) + " |", flush=True)
