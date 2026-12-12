"""Four-joint leg inverse kinematics with explicit sole-orientation diagnostics.

The solver tracks the sole collision-box center in world XYZ and constrains
sagittal foot pitch. The model has no ankle-roll joint, so lateral sole tilt is
reported rather than silently treated as controllable.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

try:
    from .stance import load_neutral_stand
except ImportError:  # Running as: python sim/leg_ik.py
    from stance import load_neutral_stand


LEG_JOINT_SUFFIXES = ("hip_pitch", "hip_roll", "knee", "ankle")


@dataclass(frozen=True)
class LegIKResult:
    side: str
    has_ankle_roll: bool
    target_xyz_m: tuple[float, float, float]
    achieved_xyz_m: tuple[float, float, float]
    position_error_m: float
    sole_normal_world: tuple[float, float, float]
    sole_tilt_rad: float
    sagittal_normal_error: float
    lateral_normal_error: float
    joint_angles_rad: tuple[tuple[str, float], ...]
    position_reached: bool
    sagittal_foot_level: bool
    flat_sole: bool
    iterations: int


def solve_leg_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    side: str,
    target_xyz_m: tuple[float, float, float],
    max_iterations: int = 100,
    damping: float = 1e-3,
    max_joint_step_rad: float = 0.12,
    orientation_weight_m_per_rad: float = 0.15,
    position_tolerance_m: float = 5e-4,
    sagittal_tolerance_rad: float = math.radians(1.0),
    flat_sole_tolerance_rad: float = math.radians(2.0),
) -> LegIKResult:
    """Solve foot-center XYZ while keeping sagittal sole pitch near level.

    The MuJoCo data object is modified in-place to the best solution found.
    Callers should initialise it with the neutral_stand keyframe before solving.

    The task has four controlled quantities: XYZ foot-center position plus
    sagittal sole pitch. The remaining lateral sole-normal component is not
    constrained because this 15-DOF model has no ankle-roll joint. It is
    measured and included in flat_sole so an unreachable flat-foot target is
    explicitly identified.
    """
    if side not in ("L", "R"):
        raise ValueError("side must be 'L' or 'R'")
    target = np.asarray(target_xyz_m, dtype=float)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("target_xyz_m must contain three finite values")
    if max_iterations < 1:
        raise ValueError("max_iterations must be at least one")
    for name, value in (
        ("damping", damping),
        ("max_joint_step_rad", max_joint_step_rad),
        ("orientation_weight_m_per_rad", orientation_weight_m_per_rad),
        ("position_tolerance_m", position_tolerance_m),
        ("sagittal_tolerance_rad", sagittal_tolerance_rad),
        ("flat_sole_tolerance_rad", flat_sole_tolerance_rad),
    ):
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and greater than zero")

    ankle_roll_id = int(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_ankle_roll")
    )
    has_ankle_roll = ankle_roll_id >= 0
    joint_suffixes = (
        ("hip_pitch", "hip_roll", "knee", "ankle_roll", "ankle")
        if has_ankle_roll else LEG_JOINT_SUFFIXES
    )

    joint_ids: list[int] = []
    qpos_addresses: list[int] = []
    dof_addresses: list[int] = []
    joint_names: list[str] = []
    for suffix in joint_suffixes:
        name = f"{side}_{suffix}"
        joint_id = int(
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        )
        if joint_id < 0:
            raise ValueError(f"model is missing required leg joint {name!r}")
        if int(model.jnt_type[joint_id]) != int(mujoco.mjtJoint.mjJNT_HINGE):
            raise ValueError(f"leg joint {name!r} is not a scalar hinge")
        joint_ids.append(joint_id)
        qpos_addresses.append(int(model.jnt_qposadr[joint_id]))
        dof_addresses.append(int(model.jnt_dofadr[joint_id]))
        joint_names.append(name)

    foot_geom_id = int(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_g")
    )
    if foot_geom_id < 0:
        raise ValueError(f"model is missing sole collision geometry {side}_foot_g")
    foot_body_id = int(model.geom_bodyid[foot_geom_id])
    dofs = np.asarray(dof_addresses, dtype=int)
    weight = orientation_weight_m_per_rad

    iterations_used = 0
    for iteration in range(max_iterations):
        mujoco.mj_forward(model, data)
        point = data.geom_xpos[foot_geom_id].copy()
        normal = data.geom_xmat[foot_geom_id].reshape(3, 3)[:, 2].copy()
        position_error = target - point
        sagittal_error = -float(normal[1])

        orientation_error = (
            float(np.linalg.norm(normal[:2]))
            if has_ankle_roll else abs(sagittal_error)
        )
        if (
            float(np.linalg.norm(position_error)) <= position_tolerance_m
            and orientation_error <= math.sin(sagittal_tolerance_rad)
        ):
            iterations_used = iteration
            break

        jacp = np.zeros((3, model.nv), dtype=float)
        jacr = np.zeros((3, model.nv), dtype=float)
        mujoco.mj_jac(model, data, jacp, jacr, point, foot_body_id)

        position_jacobian = jacp[:, dofs]
        # d(normal)/dq = omega x normal, where omega is the angular Jacobian.
        normal_jacobian = np.column_stack([
            np.cross(jacr[:, dof], normal) for dof in dof_addresses
        ])
        if has_ankle_roll:
            # The extra ankle-roll joint makes both sole-normal components controllable.
            orientation_jacobian = normal_jacobian[:2, :]
            orientation_error_vector = -normal[:2]
        else:
            # The 15-DOF model can constrain sagittal pitch but not lateral roll.
            orientation_jacobian = normal_jacobian[1:2, :]
            orientation_error_vector = np.asarray([sagittal_error])
        task_jacobian = np.vstack((
            position_jacobian,
            weight * orientation_jacobian,
        ))
        task_error = np.concatenate((
            position_error,
            weight * orientation_error_vector,
        ))

        # Damped least squares is well behaved near straight-leg singularities.
        lhs = task_jacobian.T @ task_jacobian
        lhs += (damping * damping) * np.eye(len(dofs))
        rhs = task_jacobian.T @ task_error
        delta = np.linalg.solve(lhs, rhs)
        max_delta = float(np.max(np.abs(delta)))
        if max_delta > max_joint_step_rad:
            delta *= max_joint_step_rad / max_delta

        for index, (joint_id, qpos_address) in enumerate(
            zip(joint_ids, qpos_addresses)
        ):
            candidate = float(data.qpos[qpos_address] + delta[index])
            if bool(model.jnt_limited[joint_id]):
                lower, upper = model.jnt_range[joint_id]
                candidate = min(float(upper), max(float(lower), candidate))
            data.qpos[qpos_address] = candidate
        iterations_used = iteration + 1
    else:
        mujoco.mj_forward(model, data)

    mujoco.mj_forward(model, data)
    achieved = data.geom_xpos[foot_geom_id].copy()
    normal = data.geom_xmat[foot_geom_id].reshape(3, 3)[:, 2].copy()
    position_error_m = float(np.linalg.norm(target - achieved))
    sagittal_normal_error = abs(float(normal[1]))
    lateral_normal_error = abs(float(normal[0]))
    sole_tilt = math.acos(max(-1.0, min(1.0, float(normal[2]))))
    joint_angles = tuple(
        (name, float(data.qpos[address]))
        for name, address in zip(joint_names, qpos_addresses)
    )
    return LegIKResult(
        side=side,
        has_ankle_roll=has_ankle_roll,
        target_xyz_m=tuple(float(v) for v in target),
        achieved_xyz_m=tuple(float(v) for v in achieved),
        position_error_m=position_error_m,
        sole_normal_world=tuple(float(v) for v in normal),
        sole_tilt_rad=sole_tilt,
        sagittal_normal_error=sagittal_normal_error,
        lateral_normal_error=lateral_normal_error,
        joint_angles_rad=joint_angles,
        position_reached=position_error_m <= position_tolerance_m,
        sagittal_foot_level=sagittal_normal_error <= math.sin(sagittal_tolerance_rad),
        flat_sole=sole_tilt <= flat_sole_tolerance_rad,
        iterations=iterations_used,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Solve a single leg's foot-center target from the neutral stance."
    )
    parser.add_argument("--side", choices=("L", "R"), default="L")
    parser.add_argument("--model", choices=("15dof", "17dof"), default="15dof")
    parser.add_argument("--forward", type=float, default=0.04)
    parser.add_argument("--lateral", type=float, default=0.0)
    parser.add_argument("--vertical", type=float, default=0.03)
    args = parser.parse_args()

    model_filename = (
        "baymax_torque_17dof.xml" if args.model == "17dof" else "baymax_torque.xml"
    )
    model_path = Path(__file__).with_name(model_filename)
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    load_neutral_stand(model, data)
    foot_id = int(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{args.side}_foot_g")
    )
    initial = data.geom_xpos[foot_id].copy()
    target = (
        float(initial[0] + args.lateral),
        float(initial[1] + args.forward),
        float(initial[2] + args.vertical),
    )
    result = solve_leg_ik(model, data, side=args.side, target_xyz_m=target)

    solver_name = "Five-joint leg IK" if result.has_ankle_roll else "Four-joint leg IK"
    print(f"=== {solver_name} (single-leg kinematic test, not walking) ===")
    print(f"target sole center: {result.target_xyz_m}")
    print(f"achieved sole center: {result.achieved_xyz_m}")
    print(f"position residual: {result.position_error_m:.6f} m")
    print(f"sole normal: {result.sole_normal_world}")
    print(f"sole tilt: {math.degrees(result.sole_tilt_rad):.3f} deg")
    print(f"position reached: {result.position_reached}")
    print(f"ankle-roll available: {result.has_ankle_roll}")
    print(f"sagittal foot level: {result.sagittal_foot_level}")
    print(f"flat sole: {result.flat_sole}")
    print(f"joint angles: {result.joint_angles_rad}")
    print(f"iterations: {result.iterations}")
    return 0 if result.position_reached and result.sagittal_foot_level else 1


if __name__ == "__main__":
    raise SystemExit(main())
