"""Experimental CoM-aware hip attitude controller under horizontal pushes.

The external force can be applied at the whole-system CoM using mj_applyFT,
which isolates translational disturbance from an added moment about that CoM.
The controller remains a heuristic hip-target correction, not a ZMP/WBC/MPC.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

try:
    from .stance import JOINT_NAMES, load_neutral_stand
except ImportError:  # Running as: python sim/com_balance.py
    from stance import JOINT_NAMES, load_neutral_stand

MODEL_PATH = Path(__file__).with_name("baymax_torque.xml")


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
    joint_kp_nm_rad: float = 150.0,
    joint_kd_nm_s_rad: float = 12.0,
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
    positive = {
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
    for name, value in positive.items():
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

    targets = load_neutral_stand(model, data)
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
            force = np.array([disturbance_force_x_n, disturbance_force_y_n, 0.0], dtype=float)
            if force_at_system_com:
                mujoco.mj_subtreeVel(model, data)
                point = data.subtree_com[1].copy()
                mujoco.mj_applyFT(
                    model, data, force, np.zeros(3, dtype=float),
                    point, pelvis_id, data.qfrc_applied
                )
            else:
                data.xfrc_applied[pelvis_id, :3] = force

        pitch, roll = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
        mujoco.mj_subtreeVel(model, data)
        angular_velocity = data.qvel[root_dadr + 3 : root_dadr + 6]
        com = data.subtree_com[1, :2]
        com_velocity = data.subtree_linvel[1]
        com_dx = float(com[0] - initial_com_xy[0])
        com_dy = float(com[1] - initial_com_xy[1])
        com_vx = float(com_velocity[0])
        com_vy = float(com_velocity[1])

        desired_pitch = targets["L_hip_pitch"] + pitch + com_pitch_sign * (
            com_pitch_gain_rad_m * com_dy
            + com_pitch_rate_gain_rad_s_m * com_vy
        )
        desired_roll = targets["L_hip_roll"] + roll + com_roll_sign * (
            com_roll_gain_rad_m * com_dx
            + com_roll_rate_gain_rad_s_m * com_vx
        )
        pitch_rate, roll_rate = float(angular_velocity[0]), float(angular_velocity[1])

        for name in JOINT_NAMES:
            joint_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))
            actuator_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj"))
            qadr, dadr = int(model.jnt_qposadr[joint_id]), int(model.jnt_dofadr[joint_id])
            angle, velocity = float(data.qpos[qadr]), float(data.qvel[dadr])
            if name in ("L_hip_pitch", "R_hip_pitch"):
                torque = pitch_kp_nm_rad * (desired_pitch - angle) + pitch_kd_nm_s_rad * (pitch_rate - velocity)
            elif name in ("L_hip_roll", "R_hip_roll"):
                torque = roll_kp_nm_rad * (desired_roll - angle) + roll_kd_nm_s_rad * (roll_rate - velocity)
            else:
                torque = -joint_kp_nm_rad * (angle - targets[name]) - joint_kd_nm_s_rad * velocity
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
    com_velocity = data.subtree_linvel[1]
    com_dx = float(final_com[0] - initial_com_xy[0])
    com_dy = float(final_com[1] - initial_com_xy[1])
    com_vx, com_vy = float(com_velocity[0]), float(com_velocity[1])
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
    left_contact, right_contact = left_foot_id in contacted, right_foot_id in contacted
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


def main() -> int:
    parser = argparse.ArgumentParser(description="Run CoM-aware torque balance under a selectable horizontal push.")
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--force-x", type=float, default=0.0)
    parser.add_argument("--force-y", type=float, default=0.0)
    parser.add_argument(
        "--force-location",
        choices=("system-com", "pelvis"),
        default="system-com",
        help="apply the wrench at the whole-system CoM or directly to the pelvis body",
    )
    parser.add_argument("--pitch-gain", type=float, default=5.0)
    parser.add_argument("--roll-gain", type=float, default=2.0)
    parser.add_argument("--pitch-rate-gain", type=float, default=0.0)
    parser.add_argument("--roll-rate-gain", type=float, default=0.5)
    parser.add_argument("--pitch-sign", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--roll-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--push-start", type=float, default=0.35)
    parser.add_argument("--push-duration", type=float, default=0.05)
    args = parser.parse_args()
    result = simulate(
        duration_s=args.duration,
        com_pitch_gain_rad_m=args.pitch_gain,
        com_roll_gain_rad_m=args.roll_gain,
        com_pitch_rate_gain_rad_s_m=args.pitch_rate_gain,
        com_roll_rate_gain_rad_s_m=args.roll_rate_gain,
        com_pitch_sign=args.pitch_sign,
        com_roll_sign=args.roll_sign,
        disturbance_force_x_n=args.force_x,
        disturbance_force_y_n=args.force_y,
        force_at_system_com=(args.force_location == "system-com"),
        disturbance_start_s=args.push_start,
        disturbance_duration_s=args.push_duration,
    )
    print("=== CoM-aware torque balance from bent-knee neutral stand ===")
    print(f"force location: {args.force_location}")
    print(f"applied force X/Y: {args.force_x:.3f}/{args.force_y:.3f} N for {args.push_duration:.3f} s")
    print(f"final pitch/roll: {math.degrees(result.final_pitch_rad):.3f} / {math.degrees(result.final_roll_rad):.3f} deg")
    print(f"peak tilt: {math.degrees(result.peak_tilt_rad):.3f} deg")
    print(f"final CoM offset: {result.final_com_offset_x_m:.5f} / {result.final_com_offset_y_m:.5f} m")
    print(f"final CoM velocity: {result.final_com_velocity_x_m_s:.4f} / {result.final_com_velocity_y_m_s:.4f} m/s")
    print(f"root drift: {result.root_drift_m:.4f} m; root z: {result.final_root_height_m:.4f} m")
    print(f"peak torque: {result.peak_abs_torque_nm:.2f} Nm; saturation steps: {result.saturation_steps}")
    print(f"left/right foot contact: {result.left_foot_contact}/{result.right_foot_contact}")
    print("result:", "RECOVERED" if result.recovered else "NOT RECOVERED")
    return 0 if result.recovered else 1


if __name__ == "__main__":
    raise SystemExit(main())
