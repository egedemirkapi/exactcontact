"""Newton on CPU, its own two rigid body solvers, contacts from its collision pipeline.

Solver and contact parameters are Newton's defaults; only mass, inertia, friction
and loads come from the scene.

"xpbd": SolverXPBD, position based.
"semi_implicit": SolverSemiImplicit, symplectic Euler with spring-damper contacts.
"""
import newton
import numpy as np
import warp as wp

from ..scene import JAW_HALF, JAW_MASS, Run

wp.config.log_level = wp.LOG_WARNING  # no start-up banner above the table

SETTINGS = ("xpbd", "semi_implicit")
SOLVERS = {"xpbd": "SolverXPBD", "semi_implicit": "SolverSemiImplicit"}


def model(scene):
    builder = newton.ModelBuilder(gravity=(0.0, 0.0, -scene.gravity))
    cfg = builder.default_shape_cfg.copy()
    cfg.mu = scene.mu
    cfg.density = 0.0   # mass and inertia are given to the body
    builder.add_ground_plane(cfg=cfg)
    ix, iy, iz = scene.inertia
    body = builder.add_body(
        xform=wp.transform((0.0, 0.0, scene.half_height), wp.quat_identity()),
        mass=scene.mass, inertia=wp.mat33(ix, 0, 0, 0, iy, 0, 0, 0, iz), lock_inertia=True)
    if scene.shape == "box":
        builder.add_shape_box(body, hx=scene.size[0], hy=scene.size[1], hz=scene.size[2], cfg=cfg)
    elif scene.shape == "cylinder":
        builder.add_shape_cylinder(body, radius=scene.size[0], half_height=scene.size[1], cfg=cfg)
    else:
        builder.add_shape_sphere(body, radius=scene.size[0], cfg=cfg)
    if scene.squeeze:
        hx, hy, hz = JAW_HALF
        k = JAW_MASS / 3
        height = 2 * scene.half_height + hz
        jaw = builder.add_link(
            xform=wp.transform((0.0, 0.0, height), wp.quat_identity()), mass=JAW_MASS,
            inertia=wp.mat33(k * (hy * hy + hz * hz), 0, 0, 0, k * (hx * hx + hz * hz), 0,
                             0, 0, k * (hx * hx + hy * hy)), lock_inertia=True)
        builder.add_shape_box(jaw, hx=hx, hy=hy, hz=hz, cfg=cfg)
        joint = builder.add_joint_prismatic(
            -1, jaw, parent_xform=wp.transform((0.0, 0.0, height), wp.quat_identity()),
            axis=(0.0, 0.0, 1.0))
        builder.add_articulation([joint])
    return builder.finalize()


def simulate(scene, setting="xpbd", step=0.001, watch=None, **options):
    """options: passed to the solver, for example iterations=10 for xpbd.
    watch: called as watch(time, state, contacts) after each step."""
    if setting not in SETTINGS:
        raise ValueError(f"unknown setting {setting!r}")
    with wp.ScopedDevice("cpu"):
        m = model(scene)
        solver = getattr(newton.solvers, SOLVERS[setting])(m, **options)
        now, after, control = m.state(), m.state(), m.control()
        now.body_qd.numpy()[0, :3] = scene.velocity
        pipeline = newton.CollisionPipeline(m)
        contacts = pipeline.contacts()
        n = round(scene.duration / step)
        t, v, w, tilt = np.empty(n), np.empty((n, 3)), np.empty((n, 3)), np.empty(n)
        for i in range(n):
            force, torque = scene.load_at((i + 1) * step)
            now.clear_forces()
            now.body_f.numpy()[0] = [*force, *torque]   # world frame, at the centre of mass
            if scene.squeeze:
                now.body_f.numpy()[1] = [0, 0, -scene.squeeze_at((i + 1) * step), 0, 0, 0]
            pipeline.collide(now, contacts)
            solver.step(now, after, control, contacts, step)
            now, after = after, now
            if watch:
                watch((i + 1) * step, now, contacts)
            x, y = now.body_q.numpy()[0, 3:5].astype(float)   # quaternion is (x, y, z, w)
            qd = now.body_qd.numpy()[0]                       # (v, w), world frame
            t[i], v[i], w[i] = (i + 1) * step, qd[:3], qd[3:]
            tilt[i] = np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))
            if not np.isfinite(qd).all():
                raise RuntimeError("Newton diverged: the run is not trustworthy")
            if np.linalg.norm(v[i]) > 20 or np.linalg.norm(w[i]) > 100:
                # long past breakaway; same cut as the "mujoco" module
                t[i:] = step * np.arange(i + 1, n + 1)
                v[i:], w[i:], tilt[i:] = v[i], w[i], tilt[i]
                break
    return Run(t, v, w, tilt)
