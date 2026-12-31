"""Drake's single point contact under a flat box, pushed at 3 times the friction limit.

A rigid box would stay flat and reach 17.99 m/s after 2 s (the push rises over the
first 0.25 s), with friction equal to mu = 0.5 times the normal force. Prints what
each discrete contact approximation does at a 1 ms step, then the default one at
other steps, with where its single contact point is from step to step.
"""
import numpy as np
from pydrake.multibody.plant import DiscreteContactApproximation

from exactcontact import CASES
from exactcontact.engines import drake
from exactcontact.scene import G

PUSH = 3.0


def exact_speed():
    """Friction cancels the rising push until it passes the limit, then stays at it."""
    scene = CASES["slide"].scene(PUSH)
    start = scene.ramp / PUSH
    rising = PUSH * (scene.ramp**2 - start**2) / (2 * scene.ramp) - (scene.ramp - start)
    return scene.mu * G * (rising + (PUSH - 1) * (scene.duration - scene.ramp))


def run(approximation, step=0.001):
    """Numbers over the time from 0.6 s on, except the speed, which is the last one."""
    scene = CASES["slide"].scene(PUSH)
    samples = []   # time, contact point x, y, friction / normal force of that step

    def watch(time, plant, context):
        results = plant.get_contact_results_output_port().Eval(context)
        for k in range(results.num_point_pair_contacts()):
            info = results.point_pair_contact_info(k)
            x, y, z = info.contact_force()
            if abs(z) > 0:
                samples.append((time, *info.contact_point()[:2], np.hypot(x, y) / abs(z)))

    result = drake.simulate(scene, "point", step=step,
                            approximation=approximation, watch=watch)
    first = np.searchsorted(result.t, 0.6)
    acceleration = (result.v[-1] - result.v[first]) / (result.t[-1] - result.t[first])
    fx, fy, fz = scene.mass * (acceleration + [0, 0, G]) - np.array(scene.force)
    s = np.array(samples)
    s = s[s[:, 0] >= 0.6]
    jumps = np.hypot(*np.diff(s[:, 1:3], axis=0).T) > 0.01
    return {"speed": result.v[-1, 0], "friction": np.hypot(fx, fy) / fz,
            "tilt": result.tilt.max(), "jumps": jumps.mean(),
            "step_friction": np.median(s[:, 3])}


if __name__ == "__main__":
    print("Drake's default:", DiscreteContactApproximation.kLagged.name)
    print(f"exact: speed {exact_speed():.2f} m/s, friction / normal 0.50, tilt 0")
    for name in ("kLagged", "kSap", "kSimilar"):
        r = run(name)
        print(f"{name:9s} speed {r['speed']:6.2f} m/s, friction / normal "
              f"{r['friction']:.2f}, largest tilt {r['tilt']:.3f} rad")
    print("kLagged by time step:")
    for step in (0.002, 0.001, 0.0005, 0.00025, 0.0001):
        r = run("kLagged", step)
        print(f"  {1000 * step:4.2f} ms: speed {r['speed']:6.2f} m/s, friction / normal "
              f"{r['friction']:.2f} (median of single steps {r['step_friction']:.2f}), "
              f"point moved over 1 cm in {100 * r['jumps']:.0f} % of steps")
