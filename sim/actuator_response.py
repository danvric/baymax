"""Finite-difference-free actuator response audit for the floating base.

The robot is suspended above the floor with gravity disabled. Each motor is
commanded to +1 Nm in turn; the change in root angular acceleration reveals
the actual reaction direction caused by that actuator in the current model.
"""
from __future__ import annotations

from pathlib import Path

import mujoco


MODEL_PATH = Path(__file__).with_name("baymax_torque.xml")
JOINT_NAMES = (
    "head_yaw",
    "L_sh_pitch", "L_sh_roll", "L_elbow",
    "R_sh_pitch", "R_sh_roll", "R_elbow",
    "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle",
    "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle",
)


def main() -> int:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    model.opt.gravity[:] = (0.0, 0.0, 0.0)
    data = mujoco.MjData(model)
    root_joint = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_joint])
    root_dadr = int(model.jnt_dofadr[root_joint])
    data.qpos[root_qadr : root_qadr + 3] = (0.0, 0.0, 1.5)
    mujoco.mj_forward(model, data)
    baseline = data.qacc[root_dadr + 3 : root_dadr + 6].copy()

    print("=== +1 Nm actuator response on suspended free base ===")
    print("root angular acceleration delta [alpha_x, alpha_y, alpha_z] rad/s^2")
    for name in JOINT_NAMES:
        actuator_id = int(
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj")
        )
        data.ctrl[:] = 0.0
        data.ctrl[actuator_id] = 1.0
        mujoco.mj_forward(model, data)
        delta = data.qacc[root_dadr + 3 : root_dadr + 6] - baseline
        print(
            f"{name:14s} "
            f"[{float(delta[0]): .6f}, {float(delta[1]): .6f}, {float(delta[2]): .6f}]"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
