"""Torque-space joint PD hold baseline for the corrected Baymax model.

This validates the motor interface and zero-disturbance neutral pose only.
It is not a torso-balance controller or a perturbation-recovery test.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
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


@dataclass(frozen=True)
class TorqueHoldResult:
    duration_s: float
    root_height_m: float
    com_height_m: float
    horizontal_drift_m: float
    tilt_rad: float
    max_joint_angle_rad: float
    peak_abs_torque_nm: float
    left_foot_contact: bool
    right_foot_contact: bool
    final_contacts: int


def simulate(
    *,
    duration_s: float = 2.0,
    kp_nm_rad: float = 150.0,
    kd_nm_s_rad: float = 12.0,
) -> TorqueHoldResult:
    """Hold all joints at zero with torque PD; leave the floating root free."""
    for name, value in (
        ("duration_s", duration_s),
        ("kp_nm_rad", kp_nm_rad),
        ("kd_nm_s_rad", kd_nm_s_rad),
    ):
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and greater than zero")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)
    steps = max(1, math.ceil(duration_s / dt))

    root_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_id])
    floor_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor"))
    left_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g"))
    right_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "R_foot_g"))

    joints: list[tuple[str, int, int, int]] = []
    for name in JOINT_NAMES:
        joint_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))
        actuator_id = int(
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj")
        )
        joints.append(
            (
                name,
                int(model.jnt_qposadr[joint_id]),
                int(model.jnt_dofadr[joint_id]),
                actuator_id,
            )
        )

    mujoco.mj_resetData(model, data)
    data.qpos[root_qadr : root_qadr + 3] = (0.0, 0.0, 0.72)
    mujoco.mj_forward(model, data)
    initial_xy = data.qpos[root_qadr : root_qadr + 2].copy()
    peak_abs_torque = 0.0

    for _ in range(steps):
        for _, qadr, dadr, actuator_id in joints:
            angle = float(data.qpos[qadr])
            velocity = float(data.qvel[dadr])
            torque = -kp_nm_rad * angle - kd_nm_s_rad * velocity
            lower, upper = model.actuator_ctrlrange[actuator_id]
            torque = min(float(upper), max(float(lower), torque))
            data.ctrl[actuator_id] = torque
            peak_abs_torque = max(peak_abs_torque, abs(torque))
        mujoco.mj_step(model, data)

    quaternion = data.qpos[root_qadr + 3 : root_qadr + 7]
    qx, qy = float(quaternion[1]), float(quaternion[2])
    tilt = 2.0 * math.asin(min(1.0, math.hypot(qx, qy)))
    horizontal = data.qpos[root_qadr : root_qadr + 2]
    drift = float(math.hypot(
        float(horizontal[0] - initial_xy[0]),
        float(horizontal[1] - initial_xy[1]),
    ))

    joint_angles = [abs(float(data.qpos[qadr])) for _, qadr, _, _ in joints]
    contacted = set()
    for i in range(data.ncon):
        contact = data.contact[i]
        pair = (int(contact.geom1), int(contact.geom2))
        if floor_id in pair:
            contacted.add(pair[1] if pair[0] == floor_id else pair[0])

    return TorqueHoldResult(
        duration_s=steps * dt,
        root_height_m=float(data.qpos[root_qadr + 2]),
        com_height_m=float(data.subtree_com[1, 2]),
        horizontal_drift_m=drift,
        tilt_rad=tilt,
        max_joint_angle_rad=max(joint_angles, default=0.0),
        peak_abs_torque_nm=peak_abs_torque,
        left_foot_contact=left_foot_id in contacted,
        right_foot_contact=right_foot_id in contacted,
        final_contacts=int(data.ncon),
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run zero-disturbance torque-space joint PD hold baseline."
    )
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--kp", type=float, default=150.0, help="joint proportional gain (Nm/rad)")
    parser.add_argument("--kd", type=float, default=12.0, help="joint derivative gain (Nm s/rad)")
    args = parser.parse_args()
    try:
        result = simulate(
            duration_s=args.duration,
            kp_nm_rad=args.kp,
            kd_nm_s_rad=args.kd,
        )
    except ValueError as exc:
        parser.error(str(exc))

    print("=== Torque PD joint-hold baseline (not a balance test) ===")
    print(f"simulated duration: {result.duration_s:.3f} s")
    print(f"root / CoM height: {result.root_height_m:.4f} / {result.com_height_m:.4f} m")
    print(f"horizontal root drift: {result.horizontal_drift_m:.6f} m")
    print(f"root tilt: {math.degrees(result.tilt_rad):.4f} deg")
    print(f"maximum joint deviation: {math.degrees(result.max_joint_angle_rad):.4f} deg")
    print(f"peak commanded torque: {result.peak_abs_torque_nm:.3f} Nm")
    print(f"left / right foot contact: {result.left_foot_contact} / {result.right_foot_contact}")
    print(f"final contact count: {result.final_contacts}")

    passed = (
        result.root_height_m > 0.68
        and result.horizontal_drift_m < 0.005
        and result.tilt_rad < math.radians(0.75)
        and result.max_joint_angle_rad < math.radians(0.4)
        and result.left_foot_contact
        and result.right_foot_contact
    )
    print("result:", "PASS torque PD hold" if passed else "FAIL torque PD hold")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
