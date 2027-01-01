"""Why Newton xpbd grips with half the friction: the share depends on contact counts.

    python experiments/friction_cap.py

A box lies on the ground plane (4 contacts). A jaw on a vertical slider presses it
down with N newtons through k small balls (k contacts) or a flat plate (4). No
gravity. Pulled sideways past 2 mu N, friction is read as pull - m dv/dt.

With contact weighting (the default) each body's correction is divided by its number
of active contacts. The jaw has k and needs the full press, so each of its contacts
carries the whole N. The box has k + 4, so of the friction 2 mu N it gets the share
k / (k + 4).
"""
import newton
import numpy as np
import warp as wp

MU, SQUEEZE, MASS, STEP = 0.5, 10.0, 0.05, 0.001
HALF, BALL = 0.02, 0.005      # m; box half height, ball radius
LONG = 0.3                    # m; box half length, so it stays under the jaw
SETTLE, PULL = 300, 30        # steps


def share(balls, weighting=True, iterations=50):
    """Friction on the box as a share of 2 mu N. balls = 0 means a flat jaw."""
    with wp.ScopedDevice("cpu"):
        builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        cfg = builder.default_shape_cfg.copy()
        cfg.mu, cfg.density = MU, 0.0
        builder.add_ground_plane(cfg=cfg)
        inertia = MASS * (2 * HALF) ** 2 / 6
        box = builder.add_body(xform=wp.transform((0, 0, HALF), wp.quat_identity()), mass=MASS,
                               inertia=wp.mat33(np.eye(3) * inertia), lock_inertia=True)
        builder.add_shape_box(box, hx=LONG, hy=HALF, hz=HALF, cfg=cfg)
        height = 2 * HALF + (BALL if balls else 0.01)
        at = wp.transform((0.0, 0.0, height), wp.quat_identity())
        jaw = builder.add_link(xform=at, mass=0.1, inertia=wp.mat33(np.eye(3) * 1e-3),
                               lock_inertia=True)
        if balls == 0:
            builder.add_shape_box(jaw, hx=0.5, hy=0.5, hz=0.01, cfg=cfg)
        for i in range(balls):
            angle = 2 * np.pi * (i + 0.5) / balls
            r = 0.0 if balls == 1 else 0.6 * HALF
            place = wp.transform((r * np.cos(angle), r * np.sin(angle), 0), wp.quat_identity())
            builder.add_shape_sphere(jaw, xform=place, radius=BALL, cfg=cfg)
        joint = builder.add_joint_prismatic(-1, jaw, parent_xform=at, axis=(0.0, 0.0, 1.0))
        builder.add_articulation([joint])
        model = builder.finalize()

        solver = newton.solvers.SolverXPBD(model, iterations=iterations,
                                           rigid_contact_con_weighting=weighting)
        now, after, control = model.state(), model.state(), model.control()
        pipeline = newton.CollisionPipeline(model)
        contacts = pipeline.contacts()
        pull = 1.5 * 2 * MU * SQUEEZE
        speed = []
        for i in range(SETTLE + PULL):
            now.clear_forces()
            force = now.body_f.numpy()
            force[jaw] = [0, 0, -SQUEEZE, 0, 0, 0]
            if i >= SETTLE:
                force[box] = [pull, 0, 0, 0, 0, 0]
            pipeline.collide(now, contacts)
            solver.step(now, after, control, contacts, STEP)
            now, after = after, now
            speed.append(float(now.body_qd.numpy()[box, 0]))
        position = now.body_q.numpy()[box, :3]
        if abs(position[0]) > LONG / 2 or abs(position[2] - HALF) > HALF / 4:
            raise RuntimeError("the box did not stay between floor and jaw")
        acceleration = (speed[-1] - speed[-21]) / (20 * STEP)
        return (pull - MASS * acceleration) / (2 * MU * SQUEEZE)


if __name__ == "__main__":
    print("| jaw | jaw contacts k | friction / (2 mu N) | k / (k + 4) |")
    print("|---|---|---|---|")
    for balls in (1, 2, 3, 0, 8):
        k = balls or 4
        name = f"{balls} ball{'s' * (balls > 1)}" if balls else "flat"
        print(f"| {name} | {k} | {share(balls):.3f} | {k / (k + 4):.3f} |", flush=True)
