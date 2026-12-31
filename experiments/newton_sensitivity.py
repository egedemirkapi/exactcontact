"""Which Newton numbers depend on the time step or on Newton's default parameters?

    python experiments/newton_sensitivity.py [variant ...]
"""
import sys
from contextlib import contextmanager
from functools import partial

import newton

from exactcontact import CASES, measure
from exactcontact.__main__ import cell
from exactcontact.engines import newton as engine

# name: (settings, step, contact parameters of the shapes, solver options)
BOTH = engine.SETTINGS
VARIANTS = {
    "default": (BOTH, 0.001, {}, {}),
    "step 2 ms": (BOTH, 0.002, {}, {}),
    "step 2 ms, kd 30": (("semi_implicit",), 0.002, {"kd": 30.0}, {}),
    "step 0.25 ms": (BOTH, 0.00025, {}, {}),
    "10 iterations": (("xpbd",), 0.001, {}, {"iterations": 10}),
    "ke x10": (("semi_implicit",), 0.001, {"ke": 25000.0}, {}),
    "kf x0.3": (("semi_implicit",), 0.001, {"kf": 300.0}, {}),
    "no angular damping": (("semi_implicit",), 0.001, {}, {"angular_damping": 0.0}),
}


@contextmanager
def shapes(parameters):
    """Change the default contact parameters of the builders made inside."""
    original = newton.ModelBuilder

    def builder(*args, **kwargs):
        made = original(*args, **kwargs)
        for name, value in parameters.items():
            setattr(made.default_shape_cfg, name, value)
        return made

    newton.ModelBuilder = builder
    try:
        yield
    finally:
        newton.ModelBuilder = original


def main(names):
    print("| variant | solver | " + " | ".join(CASES) + " |")
    print("|---" * (len(CASES) + 2) + "|")
    for name in names or VARIANTS:
        settings, step, parameters, options = VARIANTS[name]
        for setting in settings:
            simulate = partial(engine.simulate, setting=setting, step=step, **options)
            row = []
            with shapes(parameters):
                for case in CASES.values():
                    try:
                        row.append(cell(case, measure(case, simulate)))
                    except RuntimeError:
                        row.append("failed")
            print(f"| {name} | {setting} | " + " | ".join(row) + " |", flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
