"""Audit initial and settled MuJoCo contact pairs without applying control effort."""
from __future__ import annotations

from collections import Counter
from pathlib import Path

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parent


def euler_from_wxyz(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = q
    pitch = np.arctan2(2 * (w * y + x * z), 1 - 2 * (y * y + z * z))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + z * z))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (x * x + y * y))
    return float(roll), float(pitch), float(yaw)


def contact_pairs(model: mujoco.MjModel, data: mujoco.MjData) -> Counter[str]:
    pairs: Counter[str] = Counter()
    for i in range(data.ncon):
        contact = data.contact[i]
        a = model.geom(contact.geom1).name or f"geom_{contact.geom1}"
        b = model.geom(contact.geom2).name or f"geom_{contact.geom2}"
        pairs[" <-> ".join(sorted((a, b)))] += 1
    return pairs


def run(filename: str, steps: int = 2000) -> None:
    model = mujoco.MjModel.from_xml_path(str(SIM / filename))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    data.qpos[:3] = (0.0, 0.0, 0.66)
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    initial_pairs = contact_pairs(model, data)
    for _ in range(steps):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)
    final_pairs = contact_pairs(model, data)
    roll, pitch, yaw = euler_from_wxyz(data.qpos[3:7])
    print(f"=== {filename}: zero-control contact audit ===")
    print("initial contacts:", dict(initial_pairs))
    print("final contacts:", dict(final_pairs))
    print("base xyz:", np.round(data.qpos[:3], 4))
    print("CoM xyz:", np.round(data.subtree_com[1], 4))
    print("roll/pitch/yaw deg:", np.round(np.degrees((roll, pitch, yaw)), 2))
    print("max |joint angle| rad:", round(float(np.max(np.abs(data.qpos[7:]))), 4))
    print("state finite:", bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()))


if __name__ == "__main__":
    run("baymax.xml")
    run("baymax_torque.xml")
