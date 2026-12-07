"""Audit the force/torque ordering and axes of MuJoCo xfrc_applied."""
from __future__ import annotations

from pathlib import Path

import mujoco


MODEL_PATH = Path(__file__).with_name("baymax_torque.xml")


def main() -> int:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    model.opt.gravity[:] = (0.0, 0.0, 0.0)
    root_joint = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_joint])
    root_dadr = int(model.jnt_dofadr[root_joint])
    pelvis_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis"))

    print("=== xfrc_applied wrench-component response on a suspended base ===")
    print("For each unit component, print free-joint linear and angular acceleration.")
    for component in range(6):
        data = mujoco.MjData(model)
        data.qpos[root_qadr : root_qadr + 3] = (0.0, 0.0, 1.5)
        mujoco.mj_forward(model, data)
        data.xfrc_applied[pelvis_id, component] = 1.0
        mujoco.mj_forward(model, data)
        linear = data.qacc[root_dadr : root_dadr + 3]
        angular = data.qacc[root_dadr + 3 : root_dadr + 6]
        print(
            f"xfrc_applied[{component}] = +1: "
            f"linear=({linear[0]:+.6f},{linear[1]:+.6f},{linear[2]:+.6f}) "
            f"angular=({angular[0]:+.6f},{angular[1]:+.6f},{angular[2]:+.6f})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
