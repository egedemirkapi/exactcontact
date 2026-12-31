"""Turn an engine's trajectory into the number a case asks for."""
import numpy as np

LOW, HIGH = 0.05, 3.0


def moved(scene, run):
    """Did the load move the body? Looks at the second half of the run.

    Soft contacts creep, so speed alone is not the test: the body moved if it
    tipped, if the load is not balanced (more than 1 % of the force or torque is
    still accelerating it), or if it is moving fast (over 0.1 m/s).
    """
    half = len(run.t) // 2
    third = half + (len(run.t) - half) // 2
    early, late = slice(half, third), slice(third, None)
    dt = run.t[late].mean() - run.t[early].mean()
    # averages over a quarter each: one sample of a jittering body is noise.
    # only speeding up counts: a body still slowing from the ramp has not broken away
    dv = (np.linalg.norm(run.v[late, :2].mean(axis=0))
          - np.linalg.norm(run.v[early, :2].mean(axis=0)))
    dw = abs(run.w[late, 2].mean()) - abs(run.w[early, 2].mean())
    force = np.linalg.norm(scene.force[:2])
    torque = abs(scene.torque[2])
    speed = np.linalg.norm(run.v[half:, :2], axis=1).mean()
    rim = np.abs(run.w[half:, 2]).mean() * scene.size[0]
    return bool(
        run.tilt[-1] > 0.1
        or scene.mass * dv / dt > 0.01 * (force or torque / scene.size[0])
        or scene.inertia[2] * dw / dt > 0.01 * (torque or force * scene.size[0])
        or speed > 0.1
        or rim > 0.1
    )


def largest_held(case, simulate, steps=10):
    """Bisect for the largest load ratio that does not move the body.

    Returns 0.0 if even LOW moves it and inf if HIGH does not.
    """
    def holds(ratio):
        scene = case.scene(ratio)
        return not moved(scene, simulate(scene))

    if not holds(LOW):
        return 0.0
    if holds(HIGH):
        return float("inf")
    low, high = LOW, HIGH
    for _ in range(steps):
        mid = (low + high) / 2
        low, high = (mid, high) if holds(mid) else (low, mid)
    return (low + high) / 2


def measure(case, simulate):
    if case.kind == "hold":
        return largest_held(case, simulate)
    scene = case.scene()
    return case.value(scene, simulate(scene))
