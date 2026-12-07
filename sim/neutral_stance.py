"""Short neutral-pose MuJoCo contact check.

This is a zero-disturbance hold test for the position-actuated XML model.
It is not a balance controller, perturbation-recovery test, or gait test.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco

try:
    from .stance import JOINT_NAMES, load_neutral_stand
except ImportError:  # Running as: python sim/neutral_stance.py
    from stance import JOINT_NAMES, load_neutral_stand


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "sim" / "baymax.xml"


@dataclass(frozen=True)
class NeutralStanceResult:
    duration_s: float
    root_height_m: float
    initial_com_height_m: float
    final_com_height_m: float
    horizontal_drift_m: float
    tilt_rad: float
    max_joint_angle_rad: float
    left_foot_contact: bool
    right_foot_contact: bool
    final_contacts: int
    initial_contact_pairs: tuple[str, ...]
    initial_root_xy: tuple[float, float]
    final_root_xy: tuple[float, float]
    initial_com_xy: tuple[float, float]
    final_com_xy: tuple[float, float]
    final_joint_angles: tuple[tuple[str, float], ...]


def simulate(duration_s: float = 2.0) -> NeutralStanceResult:
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration_s must be finite and greater than zero")

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)
    steps = max(1, math.ceil(duration_s / dt))

    root_joint = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qposadr = int(model.jnt_qposadr[root_joint])
    floor_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor"))
    left_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g"))
    right_foot_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "R_foot_g"))

    targets = load_neutral_stand(model, data)
    for name in JOINT_NAMES:
        actuator_id = int(mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj"
        ))
        if actuator_id < 0:
            raise ValueError(f"MuJoCo model is missing actuator for {name!r}")
        data.ctrl[actuator_id] = targets[name]
    mujoco.mj_forward(model, data)
    initial_xy = data.qpos[root_qposadr : root_qposadr + 2].copy()
    initial_com_xy = data.subtree_com[1, :2].copy()
    initial_com_height = float(data.subtree_com[1, 2])
    initial_contact_pairs = []
    for i in range(data.ncon):
        contact = data.contact[i]
        name1 = model.geom(int(contact.geom1)).name
        name2 = model.geom(int(contact.geom2)).name
        initial_contact_pairs.append(f"{name1} <-> {name2}")

    for _ in range(steps):
        # Position actuators hold the canonical bent-knee neutral keyframe.
        mujoco.mj_step(model, data)

    quaternion = data.qpos[root_qposadr + 3 : root_qposadr + 7]
    qx = float(quaternion[1])
    qy = float(quaternion[2])
    tilt = 2.0 * math.asin(min(1.0, math.hypot(qx, qy)))

    horizontal = data.qpos[root_qposadr : root_qposadr + 2]
    drift = float(math.hypot(
        float(horizontal[0] - initial_xy[0]),
        float(horizontal[1] - initial_xy[1]),
    ))

    hinge_angles = []
    for joint_id in range(model.njnt):
        if int(model.jnt_type[joint_id]) == int(mujoco.mjtJoint.mjJNT_HINGE):
            qadr = int(model.jnt_qposadr[joint_id])
            joint_name = model.joint(joint_id).name
            hinge_angles.append(abs(float(data.qpos[qadr]) - targets[joint_name]))
    max_joint_angle = max(hinge_angles, default=0.0)
    final_joint_angles = tuple(
        (model.joint(joint_id).name, float(data.qpos[int(model.jnt_qposadr[joint_id])]))
        for joint_id in range(model.njnt)
        if int(model.jnt_type[joint_id]) == int(mujoco.mjtJoint.mjJNT_HINGE)
    )

    contacted = set()
    for i in range(data.ncon):
        contact = data.contact[i]
        pair = (int(contact.geom1), int(contact.geom2))
        if floor_id in pair:
            contacted.add(pair[1] if pair[0] == floor_id else pair[0])

    final_com_height = float(data.subtree_com[1, 2])
    return NeutralStanceResult(
        duration_s=steps * dt,
        root_height_m=float(data.qpos[root_qposadr + 2]),
        initial_com_height_m=initial_com_height,
        final_com_height_m=final_com_height,
        horizontal_drift_m=drift,
        tilt_rad=tilt,
        max_joint_angle_rad=max_joint_angle,
        left_foot_contact=left_foot_id in contacted,
        right_foot_contact=right_foot_id in contacted,
        final_contacts=int(data.ncon),
        initial_contact_pairs=tuple(initial_contact_pairs),
        initial_root_xy=(float(initial_xy[0]), float(initial_xy[1])),
        final_root_xy=(float(horizontal[0]), float(horizontal[1])),
        initial_com_xy=(float(initial_com_xy[0]), float(initial_com_xy[1])),
        final_com_xy=(float(data.subtree_com[1, 0]), float(data.subtree_com[1, 1])),
        final_joint_angles=final_joint_angles,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run a short zero-disturbance MuJoCo neutral-pose contact check."
    )
    parser.add_argument("--duration", type=float, default=2.0)
    args = parser.parse_args()
    try:
        result = simulate(args.duration)
    except ValueError as exc:
        parser.error(str(exc))

    print("=== Neutral-pose MuJoCo contact check (not a balance test) ===")
    print(f"simulated duration: {result.duration_s:.3f} s")
    print(f"pelvis/root height: {result.root_height_m:.4f} m")
    print(f"whole-body CoM height: {result.initial_com_height_m:.4f} -> {result.final_com_height_m:.4f} m")
    print(f"horizontal root drift: {result.horizontal_drift_m:.6f} m")
    print(f"root tilt: {math.degrees(result.tilt_rad):.4f} deg")
    print(f"maximum joint deviation: {math.degrees(result.max_joint_angle_rad):.4f} deg")
    print(f"left foot in floor contact: {result.left_foot_contact}")
    print(f"right foot in floor contact: {result.right_foot_contact}")
    print(f"final contact count: {result.final_contacts}")
    print(f"initial contact pairs: {result.initial_contact_pairs}")
    print(f"root XY: {result.initial_root_xy} -> {result.final_root_xy}")
    print(f"CoM XY: {result.initial_com_xy} -> {result.final_com_xy}")
    print(f"final joint angles: {result.final_joint_angles}")
    passed = (
        result.root_height_m > 0.68
        and result.horizontal_drift_m < 0.02
        and result.tilt_rad < math.radians(2.5)
        and result.max_joint_angle_rad < math.radians(1.6)
        and result.left_foot_contact
        and result.right_foot_contact
    )
    print("result:", "PASS neutral hold" if passed else "FAIL neutral hold")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
