"""MuJoCo: does the twist result depend on which way the block faces?

The default (pyramidal) friction cone is stronger along its axes than between
them. This runs the two twist cases with the body turned at the start, then
records how far a square face turns while it counts as held, and repeats the
square at 0 degrees with a slow ramp, which leaves it less speed to turn with.
"""
from dataclasses import replace
from functools import partial

import numpy as np

from exactcontact import CASES, measure, reference
from exactcontact.__main__ import cell
from exactcontact.engines import mujoco as engine

ANGLES = (0, 15, 30, 45)
LOADS = (1.28, 1.40, 1.60)


def turned(run):
    """Angle turned about the vertical over the run, degrees."""
    return float(np.degrees(np.sum(run.w[1:, 2] * np.diff(run.t))))


def corner_limit(yaw):
    """Torque / exact for a square with evenly loaded corners and pyramidal friction.

    A corner at (x, y) with |fx| + |fy| <= mu N gives at most mu N max(|x|, |y|).
    """
    return (np.cos(yaw) + np.sin(yaw)) / reference.mean_radius("box", (1.0, 1.0))


def slow(case, ramp=4.0, duration=8.0):
    """The same case with the load raised more slowly."""
    return replace(case, scene=lambda r: replace(case.scene(r), ramp=ramp, duration=duration))


def main():
    for name in ("twist-square", "twist-disc"):
        print(f"\n{name}, largest load held / exact")
        print("setting " + "".join(f"{a:>8} deg" for a in ANGLES))
        for setting in engine.SETTINGS:
            row = [measure(CASES[name], partial(engine.simulate, setting=setting,
                                                yaw=np.radians(a))) for a in ANGLES]
            print(f"{setting:8}" + "".join(f"{cell(CASES[name], v):>12}" for v in row), flush=True)
    print("\nfour evenly loaded corners, pyramidal: "
          + ", ".join(f"{a} deg {corner_limit(np.radians(a)):.2f}" for a in ANGLES))
    case = CASES["twist-square"]
    value = measure(slow(case), engine.simulate)
    print(f"\ntwist-square, default, 0 deg, 4 s ramp, 8 s run: {cell(case, value)}")
    print("\ntwist-square, default, starting at 0 deg: angle turned after 2 s")
    for load in LOADS:
        run = engine.simulate(CASES["twist-square"].scene(load), "default")
        print(f"  load {load:.2f}: {turned(run):.1f} deg", flush=True)


if __name__ == "__main__":
    main()
