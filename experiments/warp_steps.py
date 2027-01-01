"""Do MuJoCo and MuJoCo Warp still agree at another time step?

Usage: python experiments/warp_steps.py STEP [STEP ...]   (seconds, e.g. 0.002 0.00025)
Every case and setting on both engines (grip-creep, whose exact answer is 0, in mm/s). On CPU, 0.25 ms takes over an hour.
"""
import sys
from functools import partial

from exactcontact import CASES, measure
from exactcontact.engines import mujoco, mujoco_warp


def ratio(case, engine, setting, step):
    try:
        return measure(case, partial(engine.simulate, setting=setting, step=step)) / (case.exact or 1)
    except RuntimeError:
        return float("nan")  # diverged or warned: shows as nan, never as agreement


if __name__ == "__main__":
    print("| step | case | setting | mujoco | mujoco_warp |")
    print("|---" * 5 + "|")
    for step in map(float, sys.argv[1:]):
        for case in CASES.values():
            for setting in mujoco.SETTINGS:
                a, b = (ratio(case, e, setting, step) for e in (mujoco, mujoco_warp))
                print(f"| {step * 1000:g} ms | {case.name} | {setting} | {a:.3f} | {b:.3f} |",
                      flush=True)
