"""MuJoCo Warp on CPU, one world. Same models and settings as the "mujoco" module.

MuJoCo Warp is the Warp port of MuJoCo (GPU training stacks use it). It computes in
float32 and has its own collision and solver code.
"""
import mujoco
import mujoco_warp
import numpy as np
import warp as wp

from ..scene import Run
from .mujoco import SETTINGS, model  # noqa: F401  SETTINGS is part of the interface

wp.config.log_level = wp.LOG_WARNING  # no start-up banner above the table


def simulate(scene, setting="default", step=0.001):
    with wp.ScopedDevice("cpu"):
        host = model(scene, setting, step)
        start = mujoco.MjData(host)
        start.qvel[:3] = scene.velocity
        mujoco.mj_forward(host, start)
        m = mujoco_warp.put_model(host)
        d = mujoco_warp.put_data(host, start, nworld=1)
        # on CPU these are views of the arrays the solver reads and writes
        xfrc, qpos, qvel = d.xfrc_applied.numpy(), d.qpos.numpy(), d.qvel.numpy()
        qfrc = d.qfrc_applied.numpy()
        overflow = d.overflow.numpy()
        n = round(scene.duration / step)
        t, v, w, tilt = np.empty(n), np.empty((n, 3)), np.empty((n, 3)), np.empty(n)
        for i in range(n):
            force, torque = scene.load_at((i + 1) * step)
            xfrc[0, 1] = [*force, *torque]
            if scene.squeeze:
                qfrc[0, 6] = -scene.squeeze_at((i + 1) * step)
            mujoco_warp.step(m, d)
            quat = qpos[0, 3:7].astype(float)
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, quat / np.linalg.norm(quat))
            rotation = rotation.reshape(3, 3)
            t[i], v[i], w[i] = (i + 1) * step, qvel[0, :3], rotation @ qvel[0, 3:6]
            tilt[i] = np.arccos(np.clip(rotation[2, 2], -1, 1))
            if not np.isfinite(qvel).all():
                raise RuntimeError("MuJoCo Warp diverged: the run is not trustworthy")
            if np.linalg.norm(v[i]) > 20 or np.linalg.norm(w[i]) > 100:
                # long past breakaway; same cut as the "mujoco" module
                t[i:] = step * np.arange(i + 1, n + 1)
                v[i:], w[i:], tilt[i:] = v[i], w[i], tilt[i]
                break
        if overflow.any():
            raise RuntimeError("MuJoCo Warp overflowed a buffer: the run is not trustworthy")
    return Run(t, v, w, tilt)
