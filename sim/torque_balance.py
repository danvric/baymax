"""Exploratory torque-space torso attitude feedback test.

The controller combines joint-space PD holding with hip-pitch/roll targets
that track measured torso tilt and angular rate. A brief external torso torque
is applied to test recovery.
This is a research baseline, not a validated robot controller.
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
class BalanceResult:
    duration_s: float
    initial_pitch_rad: float
    initial_roll_rad: float
    final_pitch_rad: float
    final_roll_rad: float
    peak_tilt_rad: float
    final_root_height_m: float
    minimum_com_height_m: float
    horizontal_drift_m: float
    peak_abs_torque_nm: float
    saturation_steps: int
    left_foot_contact: bool
    right_foot_contact: bool
    recovered: bool


def _tilt_x_y(quaternion: object) -> tuple[float, float]:
    w, x, y, z = (float(v) for v in quaternion)
    pitch_x = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_y = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    roll_y = math.asin(sin_y)
    return pitch_x, roll_y


def simulate(
    *,
    duration_s: float = 2.0,
    joint_kp_nm_rad: float = 60.0,
    joint_kd_nm_s_rad: float = 6.0,
    pitch_kp_nm_rad: float = 400.0,
    pitch_kd_nm_s_rad: float = 24.0,
    roll_kp_nm_rad: float = 400.0,
    roll_kd_nm_s_rad: float = 24.0,
    disturbance_torque_x_nm: float = 0.25,
    disturbance_torque_y_nm: float = 0.25,
    disturbance_start_s: float = 0.35,
    disturbance_duration_s: float = 0.05,
    pitch_sign: int = 1,
    roll_sign: int = 1,
) -> BalanceResult:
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
    if not math.isfinite(disturbance_torque_x_nm) or not math.isfinite(disturbance_torque_y_nm):
        raise ValueError("disturbance torques must be finite")
    if pitch_sign not in (-1, 1) or roll_sign not in (-1, 1):
        raise ValueError("pitch_sign and roll_sign must be either -1 or +1")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)
    steps = max(1, math.ceil(duration_s / dt))
    root_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_id])
    root_dadr = int(model.jnt_dofadr[root_id])
    pelvis_body_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis"))
    floor_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor"))
    left_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g"))
    right_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "R_foot_g"))

    joints: list[tuple[str, int, int, int]] = []
    by_name = {}
    for name in JOINT_NAMES:
        joint_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))
        actuator_id = int(mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj"
        ))
        entry = (
            name,
            int(model.jnt_qposadr[joint_id]),
            int(model.jnt_dofadr[joint_id]),
            actuator_id,
        )
        joints.append(entry)
        by_name[name] = actuator_id

    mujoco.mj_resetData(model, data)
    data.qpos[root_qadr : root_qadr + 3] = (0.0, 0.0, 0.72)
    mujoco.mj_forward(model, data)
    initial_xy = data.qpos[root_qadr : root_qadr + 2].copy()
    initial_pitch, initial_roll = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
    peak_tilt = 0.0
    peak_abs_torque = 0.0
    saturation_steps = 0
    minimum_com_height = float(data.subtree_com[1, 2])

    for step in range(steps):
        time_s = step * dt
        if disturbance_start_s <= time_s < disturbance_start_s + disturbance_duration_s:
            data.xfrc_applied[pelvis_body_id, 3] = disturbance_torque_x_nm
            data.xfrc_applied[pelvis_body_id, 4] = disturbance_torque_y_nm
        else:
            data.xfrc_applied[pelvis_body_id, 3:5] = 0.0

        pitch_x, roll_y = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
        # MuJoCo free-joint qvel order is [vx, vy, vz, wx, wy, wz].
        # Rotational rates are expressed in the free body's local frame.
        angular_velocity_local = data.qvel[root_dadr + 3 : root_dadr + 6]
        pitch_rate_x = float(angular_velocity_local[0])
        roll_rate_y = float(angular_velocity_local[1])

        for name, qadr, dadr, actuator_id in joints:
            angle = float(data.qpos[qadr])
            velocity = float(data.qvel[dadr])

            # The hip joints compensate trunk rotation by tracking a joint
            # target that keeps the lower limbs closer to vertical in world.
            # Their target rates include the measured root angular velocity.
            if name in ("L_hip_pitch", "R_hip_pitch"):
                desired = pitch_sign * pitch_x
                desired_rate = pitch_sign * pitch_rate_x
                torque = (
                    pitch_kp_nm_rad * (desired - angle)
                    + pitch_kd_nm_s_rad * (desired_rate - velocity)
                )
            elif name in ("L_hip_roll", "R_hip_roll"):
                desired = roll_sign * roll_y
                desired_rate = roll_sign * roll_rate_y
                torque = (
                    roll_kp_nm_rad * (desired - angle)
                    + roll_kd_nm_s_rad * (desired_rate - velocity)
                )
            else:
                torque = -joint_kp_nm_rad * angle - joint_kd_nm_s_rad * velocity

            lower, upper = model.actuator_ctrlrange[actuator_id]
            clipped = min(float(upper), max(float(lower), torque))
            if clipped != torque:
                saturation_steps += 1
            data.ctrl[actuator_id] = clipped
            peak_abs_torque = max(peak_abs_torque, abs(clipped))

        mujoco.mj_step(model, data)
        pitch_x, roll_y = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
        peak_tilt = max(peak_tilt, math.hypot(pitch_x, roll_y))
        minimum_com_height = min(minimum_com_height, float(data.subtree_com[1, 2]))

    final_pitch, final_roll = _tilt_x_y(data.qpos[root_qadr + 3 : root_qadr + 7])
    horizontal = data.qpos[root_qadr : root_qadr + 2]
    drift = float(math.hypot(
        float(horizontal[0] - initial_xy[0]),
        float(horizontal[1] - initial_xy[1]),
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
        and drift < 0.05
        and left_contact
        and right_contact
    )
    return BalanceResult(
        duration_s=steps * dt,
        initial_pitch_rad=initial_pitch,
        initial_roll_rad=initial_roll,
        final_pitch_rad=final_pitch,
        final_roll_rad=final_roll,
        peak_tilt_rad=peak_tilt,
        final_root_height_m=float(data.qpos[root_qadr + 2]),
        minimum_com_height_m=minimum_com_height,
        horizontal_drift_m=drift,
        peak_abs_torque_nm=peak_abs_torque,
        saturation_steps=saturation_steps,
        left_foot_contact=left_contact,
        right_foot_contact=right_contact,
        recovered=recovered,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run an exploratory torque-space torso attitude recovery experiment."
    )
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--pitch-kp", type=float, default=400.0)
    parser.add_argument("--pitch-kd", type=float, default=24.0)
    parser.add_argument("--roll-kp", type=float, default=400.0)
    parser.add_argument("--roll-kd", type=float, default=24.0)
    parser.add_argument("--impulse-x", type=float, default=0.25)
    parser.add_argument("--impulse-y", type=float, default=0.25)
    parser.add_argument("--pitch-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--roll-sign", type=int, choices=(-1, 1), default=1)
    args = parser.parse_args()
    try:
        result = simulate(
            duration_s=args.duration,
            pitch_kp_nm_rad=args.pitch_kp,
            pitch_kd_nm_s_rad=args.pitch_kd,
            roll_kp_nm_rad=args.roll_kp,
            roll_kd_nm_s_rad=args.roll_kd,
            disturbance_torque_x_nm=args.impulse_x,
            disturbance_torque_y_nm=args.impulse_y,
            pitch_sign=args.pitch_sign,
            roll_sign=args.roll_sign,
        )
    except ValueError as exc:
        parser.error(str(exc))

    deg = math.degrees
    print("=== Exploratory torque attitude-recovery test ===")
    print(f"duration: {result.duration_s:.3f} s")
    print(
        f"initial pitch/roll: {deg(result.initial_pitch_rad):.3f} / "
        f"{deg(result.initial_roll_rad):.3f} deg"
    )
    print(
        f"final pitch/roll: {deg(result.final_pitch_rad):.3f} / "
        f"{deg(result.final_roll_rad):.3f} deg"
    )
    print(f"peak resultant tilt: {deg(result.peak_tilt_rad):.3f} deg")
    print(f"final root height: {result.final_root_height_m:.4f} m")
    print(f"minimum CoM height: {result.minimum_com_height_m:.4f} m")
    print(f"horizontal drift: {result.horizontal_drift_m:.4f} m")
    print(f"peak commanded torque: {result.peak_abs_torque_nm:.2f} Nm")
    print(f"actuator saturation steps: {result.saturation_steps}")
    print(f"feedback signs pitch/roll: {args.pitch_sign:+d} / {args.roll_sign:+d}")
    print(
        f"left/right foot contact: {result.left_foot_contact} / "
        f"{result.right_foot_contact}"
    )
    print("result:", "RECOVERED" if result.recovered else "NOT RECOVERED")
    # Diagnostic run is allowed to finish successfully even when this first
    # controller trial fails; tests and documentation carry the acceptance gate.
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
