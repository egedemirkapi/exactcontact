"""MuJoCo. "default" is MuJoCo as it comes; "elliptic" is its advice against slip."""
import mujoco
import numpy as np

from ..scene import G, Run

SETTINGS = {
    "default": 'cone="pyramidal"',
    "elliptic": 'cone="elliptic" impratio="10"',
}


def model(scene, setting, step=0.001):
    size = " ".join(map(str, scene.size))
    inertia = " ".join(map(str, scene.inertia))
    friction = f"{scene.mu} 0.005 0.0001"
    return mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <option timestep="{step}" gravity="0 0 -{G}" {SETTINGS[setting]}/>
      <worldbody>
        <geom type="plane" size="5 5 .1" friction="{friction}"/>
        <body pos="0 0 {scene.half_height}">
          <freejoint/>
          <inertial pos="0 0 0" mass="{scene.mass}" diaginertia="{inertia}"/>
          <geom type="{scene.shape}" size="{size}" friction="{friction}"/>
        </body>
      </worldbody>
    </mujoco>""")


def simulate(scene, setting="default", step=0.001, yaw=0.0):
    """yaw: turns the body about the vertical at the start, rad."""
    m = model(scene, setting, step)
    d = mujoco.MjData(m)
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qvel[:3] = scene.velocity
    n = round(scene.duration / m.opt.timestep)
    t, v, w, tilt = np.empty(n), np.empty((n, 3)), np.empty((n, 3)), np.empty(n)
    for i in range(n):
        force, torque = scene.load_at((i + 1) * m.opt.timestep)
        d.xfrc_applied[1] = [*force, *torque]
        mujoco.mj_step(m, d)
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, d.qpos[3:7])
        rotation = rotation.reshape(3, 3)
        t[i], v[i], w[i] = d.time, d.qvel[:3], rotation @ d.qvel[3:6]
        tilt[i] = np.arccos(np.clip(rotation[2, 2], -1, 1))
        if np.linalg.norm(v[i]) > 20 or np.linalg.norm(w[i]) > 100:
            # long past breakaway; going on only makes the integration blow up
            t[i:] = m.opt.timestep * np.arange(i + 1, n + 1)
            v[i:], w[i:], tilt[i:] = v[i], w[i], tilt[i]
            break
    if d.warning.number.any():
        raise RuntimeError("MuJoCo warned: the run is not trustworthy")
    return Run(t, v, w, tilt)
