"""Shared neutral-stance loading helpers for MuJoCo control experiments.

The keyframe is the source of truth for the bent-knee, flat-foot standing pose.
Controllers should load it rather than reconstructing joint targets independently.
"""
from __future__ import annotations

import math

import mujoco


JOINT_NAMES = (
    "head_yaw",
    "L_sh_pitch", "L_sh_roll", "L_elbow",
    "R_sh_pitch", "R_sh_roll", "R_elbow",
    "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle",
    "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle",
)


def load_neutral_stand(
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> dict[str, float]:
    """Reset data to the model's neutral_stand keyframe.

    Returns the 15 hinge targets in radians, keyed by joint name. Raises a
    clear ValueError if the model has no such keyframe or is missing a joint.
    """
    key_id = int(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "neutral_stand")
    )
    if key_id < 0:
        raise ValueError("MuJoCo model is missing the 'neutral_stand' keyframe")

    key_qpos = model.key_qpos[key_id]
    if len(key_qpos) != model.nq or not all(math.isfinite(float(v)) for v in key_qpos):
        raise ValueError("'neutral_stand' keyframe has invalid qpos data")

    # Reset all dynamic state before applying the canonical keyframe.
    mujoco.mj_resetData(model, data)
    data.qpos[:] = key_qpos
    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0
    data.act[:] = 0.0
    data.qacc_warmstart[:] = 0.0
    data.qfrc_applied[:] = 0.0
    data.xfrc_applied[:] = 0.0
    data.time = 0.0
    mujoco.mj_forward(model, data)

    targets: dict[str, float] = {}
    for name in JOINT_NAMES:
        joint_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))
        if joint_id < 0:
            raise ValueError(f"MuJoCo model is missing required joint {name!r}")
        if int(model.jnt_type[joint_id]) != int(mujoco.mjtJoint.mjJNT_HINGE):
            raise ValueError(f"Joint {name!r} is not a scalar hinge")
        qpos_address = int(model.jnt_qposadr[joint_id])
        targets[name] = float(data.qpos[qpos_address])
    return targets
