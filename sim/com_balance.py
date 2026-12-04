"""Exploratory CoM-aware hip attitude controller under horizontal pushes.

This adds a tunable CoM position/velocity term to the hip target on top of the
tested torso-attitude loop. It is not a full ZMP/WBC/MPC controller.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

MODEL_PATH = Path(__file__).with_name("baymax_torque.xml")
JOINT_NAMES = (
    "head_yaw",
    "L_sh_pitch", "L_sh_roll", "L_elbow",
    "R_sh_pitch", "R_sh_roll", "R_elbow",
    "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle",
    "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle",
)


@dataclass(frozen=True)
class CoMBalanceResult:
    duration_s: float
    final_pitch_rad: float
    final_roll_rad: float
    peak_tilt_rad: float
    final_root_height_m: float
    final_com_offset_x_m: float
    final_com_offset_y_m: float
    final_com_velocity_x_m_s: float
    final_com_velocity_y_m_s: float
    root_drift_m: float
    peak_abs_torque_nm: float
    saturation_steps: int
    left_foot_contact: bool
    right_foot_contact: bool
    recovered: bool


def _tilt_x_y(quaternion: object) -> tuple[float, float]:
    w, x, y, z = (float(v) for v in quaternion)
    pitch = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    roll = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return pitch, roll


def simulate(
    *,
    duration_s: float = 2.0,
    joint_kp_nm_rad: float = 60.0,
    joint_kd_nm_s_rad: float = 6.0,
    pitch_kp_nm_rad: float = 400.0,
    pitch_kd_nm_s_rad: float = 24.0,
    roll_kp_nm_rad: float = 400.0,
    roll_kd_nm_s_rad: float = 24.0,
    com_pitch_gain_rad_m: float = 0.0,
    com_roll_gain_rad_m: float = 0.0,
    com_pitch_rate_gain_rad_s_m: float = 0.0,
    com_roll_rate_gain_rad_s_m: float = 0.0,
    com_pitch_sign: int = 1,
    com_roll_sign: int = 1,
    disturbance_force_x_n: float = 0.0,
    disturbance_force_y_n: float = 0.0,
    force_at_system_com: bool = True,
    disturbance_start_s: float = 0.35,
    disturbance_duration_s: float = 0.05,
) -> CoMBalanceResult:
    values = {
        "duration_s": duration_s,
        "joint_kp_nm_rad": joint_kp_nm_rad,
        "joint_kd_nm_s_rad": joint_kd_nm_s_rad,
        "pitch_kp_nm_rad": pitch_kp_nm_rad,
        "pitch_kd_nm_s_rad": pitch_kd_nm_s_rad,
        "roll_kp_nm_rad": roll_kp_nm_rad,
        "roll_kd_nm_s_rad": roll_kd_nm_s_rad,
        "disturbance_start_s": disturbance_start_s,
        "disturbance_duration_s": disturbance_duration_s,
    }
    for name, value in values.items():
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and greater than zero")
    gains = (
        com_pitch_gain_rad_m, com_roll_gain_rad_m,
        com_pitch_rate_gain_rad_s_m, com_roll_rate_gain_rad_s_m,
        disturbance_force_x_n, disturbance_force_y_n,
    )
    if not all(math.isfinite(v) for v in gains):
        raise ValueError("CoM gains and disturbance forces must be finite")
    if com_pitch_sign not in (-1, 1) or com_roll_sign not in (-1, 1):
        raise ValueError("CoM feedback signs must be either -1 or +1")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)
    steps = max(1, math.ceil(duration_s / dt))
    root_joint = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_joint])
    root_dadr = int(model.jnt_dofadr[root_joint])
    pelvis_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis"))
    floor_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor"))
    left_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g"))
    right_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "R_foot_g"))

    joints = []
    for name in JOINT_NAMES:
        joint_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))
        actuator_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj"))
        joints.append((
            name,
            int(model.jnt_qposadr[joint_id]),
            int(model.jnt_dofadr[joint_id]),
            actuator_id,
        ))

    mujoco.mj_resetData(model, data)
    data.qpos[root_qadr : root_qadr + 3] = (0.0, 0.0, 0.72)
    mujoco.mj_forward(model, data)
    mujoco.mj_subtreeVel(model, data)
    initial_root_xy = data.qpos[root_qadr : root_qadr + 2].copy()
    initial_com_xy = data.subtree_com[1, :2].copy()

    peak_tilt = 0.0
    peak_abs_torque = 0.0
    saturation_steps = 0

    for step in range(steps):
        time_s = step * dt
        data.qfrc_applied[:] = 0.0
        data.xfrc_applied[pelvis_id, :] = 0.0
        if disturbance_start_s <= time_s < disturbance_start_s + disturbance_duration_s:
            force = np.array(
                [disturbance_force_x_n, disturbance_force_y_n, 0.0],
                dtype=float,
            )
            if force_at_system_com:
                # Apply the horizontal force at the current whole-robot CoM,
                # avoiding an additional moment about that CoM.
                torque = np.zeros(3, dtype=float)
                point = data.subtree_com[1].copy()
                mujoco.mj_applyFT(
                    model, data, force, torque, point, pelvis_id, data.qfrc_applied
                )
            else:
                # Alternative test: apply the wrench at the pelvis body CoM.
                data.xfrc_applied[pelvis_id, :3] = force

        pitch, roll = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
        # Use MuJoCo's subtree COM velocity, not the floating-base velocity.
        # Angular velocity still comes from the free-joint rotational qvel entries.
        mujoco.mj_subtreeVel(model, data)
        angular_velocity = data.qvel[root_dadr + 3 : root_dadr + 6]
        com = data.subtree_com[1, :2]
        com_velocity = data.subtree_linvel[1]
        com_dx = float(com[0] - initial_com_xy[0])
        com_dy = float(com[1] - initial_com_xy[1])
        com_vx = float(com_velocity[0])
        com_vy = float(com_velocity[1])

        # Heuristic CoM-to-hip target mapping; this is not a ZMP solver.
        desired_pitch = pitch + com_pitch_sign * (
            com_pitch_gain_rad_m * com_dy
            + com_pitch_rate_gain_rad_s_m * com_vy
        )
        desired_roll = roll + com_roll_sign * (
            com_roll_gain_rad_m * com_dx
            + com_roll_rate_gain_rad_s_m * com_vx
        )
        pitch_rate = float(angular_velocity[0])
        roll_rate = float(angular_velocity[1])

        for name, qadr, dadr, actuator_id in joints:
            angle = float(data.qpos[qadr])
            velocity = float(data.qvel[dadr])
            if name in ("L_hip_pitch", "R_hip_pitch"):
                torque = pitch_kp_nm_rad * (desired_pitch - angle) + pitch_kd_nm_s_rad * (pitch_rate - velocity)
            elif name in ("L_hip_roll", "R_hip_roll"):
                torque = roll_kp_nm_rad * (desired_roll - angle) + roll_kd_nm_s_rad * (roll_rate - velocity)
            else:
                torque = -joint_kp_nm_rad * angle - joint_kd_nm_s_rad * velocity

            lower, upper = model.actuator_ctrlrange[actuator_id]
            clipped = min(float(upper), max(float(lower), torque))
            saturation_steps += int(clipped != torque)
            data.ctrl[actuator_id] = clipped
            peak_abs_torque = max(peak_abs_torque, abs(clipped))

        mujoco.mj_step(model, data)
        pitch, roll = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
        peak_tilt = max(peak_tilt, math.hypot(pitch, roll))

    final_pitch, final_roll = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
    mujoco.mj_subtreeVel(model, data)
    final_com = data.subtree_com[1, :2]
    final_com_velocity = data.subtree_linvel[1]
    com_dx = float(final_com[0] - initial_com_xy[0])
    com_dy = float(final_com[1] - initial_com_xy[1])
    com_vx = float(final_com_velocity[0])
    com_vy = float(final_com_velocity[1])
    root_xy = data.qpos[root_qadr : root_qadr + 2]
    root_drift = float(math.hypot(
        float(root_xy[0] - initial_root_xy[0]),
        float(root_xy[1] - initial_root_xy[1]),
    ))

    contacted = set()
    for i in range(data.ncon):
        contact = data.contact[i]
        pair = (int(contact.geom1), int(contact.geom2))
        if floor_id in pair:
            contacted.add(pair[1] if pair[0] == floor_id else pair[0])
    left_contact = left_foot_id in contacted
    right_contact = right_foot_id in contacted
    recovered = (
        math.hypot(final_pitch, final_roll) < math.radians(3.0)
        and float(data.qpos[root_qadr + 2]) > 0.68
        and root_drift < 0.05
        and math.hypot(com_dx, com_dy) < 0.05
        and math.hypot(com_vx, com_vy) < 0.08
        and left_contact and right_contact
        and saturation_steps == 0
    )
    return CoMBalanceResult(
        duration_s=steps * dt,
        final_pitch_rad=final_pitch,
        final_roll_rad=final_roll,
        peak_tilt_rad=peak_tilt,
        final_root_height_m=float(data.qpos[root_qadr + 2]),
        final_com_offset_x_m=com_dx,
        final_com_offset_y_m=com_dy,
        final_com_velocity_x_m_s=com_vx,
        final_com_velocity_y_m_s=com_vy,
        root_drift_m=root_drift,
        peak_abs_torque_nm=peak_abs_torque,
        saturation_steps=saturation_steps,
        left_foot_contact=left_contact,
        right_foot_contact=right_contact,
        recovered=recovered,
    )
