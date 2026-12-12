"""Single swing-and-touchdown MuJoCo experiment on the 17-DOF model.

The simulation starts from an IK-prepared single-support pose, follows a
quintic swing-foot path, detects touchdown, then holds double support briefly.
It does not simulate the preceding double-to-single transfer or repeated gait.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

try:
    from .leg_ik import solve_leg_ik
    from .single_support import (
        JOINTS_17,
        _contacted_feet,
        _foot_bottom,
        _foot_corners_xy,
        _joint_addresses,
        _polygon_margin_xy,
        _tilt_x_y,
        prepare_single_support_pose,
    )
    from .swing_trajectory import sample_swing
except ImportError:
    from leg_ik import solve_leg_ik
    from single_support import (
        JOINTS_17,
        _contacted_feet,
        _foot_bottom,
        _foot_corners_xy,
        _joint_addresses,
        _polygon_margin_xy,
        _tilt_x_y,
        prepare_single_support_pose,
    )
    from swing_trajectory import sample_swing


def _quintic_position(phase: float) -> float:
    phase = max(0.0, min(1.0, phase))
    return 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5


def _sample_step_swing(
    start_xyz: tuple[float, float, float],
    target_xyz: tuple[float, float, float],
    phase: float,
    duration_s: float,
    clearance_m: float,
) -> tuple[float, float, float]:
    """Move XY over the full swing; raise early, hold, then lower in the final quarter."""
    xy = sample_swing(
        start_xyz_m=start_xyz,
        target_xyz_m=target_xyz,
        phase=phase,
        duration_s=duration_s,
        clearance_m=0.0,
    )
    if phase <= 0.10:
        z = start_xyz[2] + clearance_m * _quintic_position(phase / 0.10)
    elif phase <= 0.75:
        z = start_xyz[2] + clearance_m
    else:
        lower_phase = (phase - 0.75) / 0.25
        z_high = start_xyz[2] + clearance_m
        z = z_high + (target_xyz[2] - z_high) * _quintic_position(lower_phase)
    return xy.x_m, xy.y_m, z


@dataclass(frozen=True)
class SingleStepResult:
    stance_side: str
    swing_side: str
    lateral_shift_m: float
    step_inward_m: float
    step_length_m: float
    swing_duration_s: float
    touchdown_detected: bool
    touchdown_time_s: float | None
    touchdown_phase: float | None
    touchdown_position_error_m: float | None
    final_swing_target_error_m: float
    premature_swing_contact: bool
    premature_contact_phase: float | None
    max_swing_tracking_error_m: float
    stance_ik_failures: int
    swing_ik_failures: int
    stance_contact_steps: int
    swing_contact_before_touchdown_steps: int
    double_support_contact_steps: int
    double_support_hold_steps: int
    minimum_com_support_margin_m: float
    stance_foot_slip_m: float
    root_drift_m: float
    final_root_z_m: float
    final_tilt_rad: float
    peak_tilt_rad: float
    final_swing_foot_bottom_m: float
    peak_abs_torque_nm: float
    saturation_steps: int
    both_feet_contact_final: bool
    completed: bool


def simulate_single_step(
    *,
    stance_side: str = "L",
    lateral_shift_m: float = 0.155,
    initial_swing_clearance_m: float = 0.06,
    step_inward_m: float = 0.08,
    step_length_m: float = 0.02,
    swing_duration_s: float = 1.00,
    swing_arc_clearance_m: float = 0.04,
    touchdown_timeout_s: float = 0.10,
    double_support_hold_s: float = 0.40,
    kp_nm_rad: float = 600.0,
    kd_nm_s_rad: float = 8.0,
    attitude_kp_nm_rad: float = 1000.0,
    attitude_kd_nm_s_rad: float = 24.0,
    swing_kp_nm_rad: float = 600.0,
    swing_kd_nm_s_rad: float = 8.0,
    swing_target_velocity_limit_rad_s: float = 3.0,
    swing_gravity_compensation: bool = False,
    stance_gravity_compensation: bool = False,
    swing_attitude_fraction: float = 0.25,
    com_pitch_gain_rad_m: float = 0.0,
    com_roll_gain_rad_m: float = 2.0,
    com_pitch_rate_gain_rad_s_m: float = 0.5,
    com_roll_rate_gain_rad_s_m: float = 0.0,
    com_pitch_sign: int = -1,
    com_roll_sign: int = 1,
    com_feedback_limit_rad: float = 0.15,
    settling_duration_s: float = 0.05,
) -> SingleStepResult:
    """Execute one forward swing and touchdown from a prepared single-support pose."""
    if stance_side not in ("L", "R"):
        raise ValueError("stance_side must be 'L' or 'R'")
    positive = {
        "swing_duration_s": swing_duration_s,
        "touchdown_timeout_s": touchdown_timeout_s,
        "double_support_hold_s": double_support_hold_s,
        "kp_nm_rad": kp_nm_rad,
        "settling_duration_s": settling_duration_s,
    }
    for name, value in positive.items():
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be finite and positive")
    if not math.isfinite(step_length_m) or step_length_m <= 0.0:
        raise ValueError("step_length_m must be finite and positive")
    if not math.isfinite(step_inward_m) or step_inward_m < 0.0:
        raise ValueError("step_inward_m must be finite and non-negative")
    if not math.isfinite(swing_arc_clearance_m) or swing_arc_clearance_m < 0.0:
        raise ValueError("swing_arc_clearance_m must be finite and non-negative")
    if not math.isfinite(initial_swing_clearance_m) or initial_swing_clearance_m <= 0.0:
        raise ValueError("initial_swing_clearance_m must be finite and positive")
    if not math.isfinite(lateral_shift_m) or lateral_shift_m <= 0.0:
        raise ValueError("lateral_shift_m must be finite and positive")
    if not math.isfinite(kd_nm_s_rad) or kd_nm_s_rad < 0.0:
        raise ValueError("kd_nm_s_rad must be finite and non-negative")
    if not math.isfinite(attitude_kp_nm_rad) or attitude_kp_nm_rad < 0.0:
        raise ValueError("attitude_kp_nm_rad must be finite and non-negative")
    if not math.isfinite(attitude_kd_nm_s_rad) or attitude_kd_nm_s_rad < 0.0:
        raise ValueError("attitude_kd_nm_s_rad must be finite and non-negative")
    if not math.isfinite(swing_kp_nm_rad) or swing_kp_nm_rad <= 0.0:
        raise ValueError("swing_kp_nm_rad must be finite and positive")
    if not math.isfinite(swing_kd_nm_s_rad) or swing_kd_nm_s_rad < 0.0:
        raise ValueError("swing_kd_nm_s_rad must be finite and non-negative")
    if not math.isfinite(swing_target_velocity_limit_rad_s) or swing_target_velocity_limit_rad_s <= 0.0:
        raise ValueError("swing_target_velocity_limit_rad_s must be finite and positive")
    com_gains = (com_pitch_gain_rad_m, com_roll_gain_rad_m, com_pitch_rate_gain_rad_s_m, com_roll_rate_gain_rad_s_m)
    if not all(math.isfinite(value) and value >= 0.0 for value in com_gains):
        raise ValueError("CoM feedback gains must be finite and non-negative")
    if com_pitch_sign not in (-1, 1) or com_roll_sign not in (-1, 1):
        raise ValueError("CoM feedback signs must be either -1 or +1")
    if not math.isfinite(com_feedback_limit_rad) or com_feedback_limit_rad <= 0.0:
        raise ValueError("com_feedback_limit_rad must be finite and positive")
    if not math.isfinite(swing_attitude_fraction) or not 0.0 <= swing_attitude_fraction <= 1.0:
        raise ValueError("swing_attitude_fraction must be between 0 and 1")

    model = mujoco.MjModel.from_xml_path(
        str(Path(__file__).with_name("baymax_torque_17dof.xml"))
    )
    data = mujoco.MjData(model)
    pose = prepare_single_support_pose(
        model,
        data,
        stance_side=stance_side,
        lateral_shift_m=lateral_shift_m,
        swing_clearance_m=initial_swing_clearance_m,
    )
    swing_side = "R" if stance_side == "L" else "L"
    swing_start = np.asarray(pose.swing_ik.achieved_xyz_m, dtype=float)
    inward_sign = 1.0 if stance_side == "L" else -1.0
    swing_target = swing_start + np.asarray((
        inward_sign * step_inward_m,
        step_length_m,
        -initial_swing_clearance_m,
    ))
    qpos_targets: dict[str, float] = {}
    swing_qvel_targets: dict[str, float] = {name: 0.0 for name in JOINTS_17}
    stance_qvel_targets: dict[str, float] = {name: 0.0 for name in JOINTS_17}
    joints: dict[str, tuple[int, int, int]] = {}
    for name in JOINTS_17:
        qadr, dadr, actuator = _joint_addresses(model, name)
        qpos_targets[name] = float(data.qpos[qadr])
        joints[name] = (qadr, dadr, actuator)

    root_joint = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_joint])
    root_dadr = int(model.jnt_dofadr[root_joint])
    pelvis_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis"))
    dt = float(model.opt.timestep)
    swing_steps = max(1, math.ceil(swing_duration_s / dt))
    wait_steps = max(1, math.ceil(touchdown_timeout_s / dt))
    double_steps = max(1, math.ceil(double_support_hold_s / dt))
    settle_steps = max(1, math.ceil(settling_duration_s / dt))
    ik_data = mujoco.MjData(model)
    com_reference_xy = np.asarray(pose.com_xyz_m[:2], dtype=float)

    def update_stance_ik(target_xyz: tuple[float, float, float]) -> bool:
        ik_data.qpos[:] = data.qpos
        ik_data.qvel[:] = data.qvel
        # Continue from the previous stance-leg IK target to preserve continuity.
        for joint_name in JOINTS_17:
            if joint_name.startswith(f"{stance_side}_"):
                ik_data.qpos[joints[joint_name][0]] = qpos_targets[joint_name]
        mujoco.mj_forward(model, ik_data)
        result = solve_leg_ik(
            model,
            ik_data,
            side=stance_side,
            target_xyz_m=target_xyz,
            max_iterations=150,
            damping=1e-3,
            max_joint_step_rad=0.12,
        )
        for name, angle in result.joint_angles_rad:
            target_velocity = (angle - qpos_targets[name]) / dt
            stance_qvel_targets[name] = min(
                swing_target_velocity_limit_rad_s,
                max(-swing_target_velocity_limit_rad_s, target_velocity),
            )
            qpos_targets[name] = angle
        return result.position_reached and result.flat_sole

    def update_swing_ik(target_xyz: tuple[float, float, float]) -> bool:
        ik_data.qpos[:] = data.qpos
        ik_data.qvel[:] = data.qvel
        # Seed the next IK solve from the previous desired swing-leg solution,
        # not the lagging physical joints, while retaining the current root pose.
        for joint_name in JOINTS_17:
            if joint_name.startswith(f"{swing_side}_"):
                ik_data.qpos[joints[joint_name][0]] = qpos_targets[joint_name]
        mujoco.mj_forward(model, ik_data)
        result = solve_leg_ik(
            model,
            ik_data,
            side=swing_side,
            target_xyz_m=target_xyz,
            max_iterations=150,
            damping=1e-3,
            max_joint_step_rad=0.12,
        )
        for name, angle in result.joint_angles_rad:
            target_velocity = (angle - qpos_targets[name]) / dt
            swing_qvel_targets[name] = min(
                swing_target_velocity_limit_rad_s,
                max(-swing_target_velocity_limit_rad_s, target_velocity),
            )
            qpos_targets[name] = angle
        return result.position_reached and result.flat_sole

    def apply_controller() -> tuple[float, int]:
        mujoco.mj_forward(model, data)
        quaternion = data.qpos[root_qadr + 3 : root_qadr + 7]
        pitch_x, roll_y = _tilt_x_y(quaternion)
        angular_rate = data.qvel[root_dadr + 3 : root_dadr + 6]
        pitch_rate_x = float(angular_rate[0])
        roll_rate_y = float(angular_rate[1])
        mujoco.mj_subtreeVel(model, data)
        com_xy = data.subtree_com[1, :2]
        com_velocity = data.subtree_linvel[1]
        com_dx = float(com_xy[0] - com_reference_xy[0])
        com_dy = float(com_xy[1] - com_reference_xy[1])
        com_vx, com_vy = float(com_velocity[0]), float(com_velocity[1])
        pitch_com_correction = float(np.clip(
            com_pitch_sign * (com_pitch_gain_rad_m * com_dy + com_pitch_rate_gain_rad_s_m * com_vy),
            -com_feedback_limit_rad, com_feedback_limit_rad,
        ))
        roll_com_correction = float(np.clip(
            com_roll_sign * (com_roll_gain_rad_m * com_dx + com_roll_rate_gain_rad_s_m * com_vx),
            -com_feedback_limit_rad, com_feedback_limit_rad,
        ))
        peak = 0.0
        saturated = 0
        for name, (qadr, dadr, actuator) in joints.items():
            angle = float(data.qpos[qadr])
            velocity = float(data.qvel[dadr])
            if name == f"{stance_side}_hip_pitch" and attitude_kp_nm_rad > 0.0:
                desired = qpos_targets[name] + pitch_x + pitch_com_correction
                desired_rate = stance_qvel_targets[name] + pitch_rate_x
                torque = attitude_kp_nm_rad * (desired - angle) + attitude_kd_nm_s_rad * (desired_rate - velocity)
            elif name == f"{stance_side}_hip_roll" and attitude_kp_nm_rad > 0.0:
                desired = qpos_targets[name] + roll_y + roll_com_correction
                desired_rate = stance_qvel_targets[name] + roll_rate_y
                torque = attitude_kp_nm_rad * (desired - angle) + attitude_kd_nm_s_rad * (desired_rate - velocity)
            elif name.startswith(f"{swing_side}_"):
                desired = qpos_targets[name]
                desired_rate = swing_qvel_targets[name]
                if name == f"{swing_side}_hip_pitch" and attitude_kp_nm_rad > 0.0:
                    desired += swing_attitude_fraction * (pitch_x + pitch_com_correction)
                    desired_rate += swing_attitude_fraction * pitch_rate_x
                elif name == f"{swing_side}_hip_roll" and attitude_kp_nm_rad > 0.0:
                    desired += swing_attitude_fraction * (roll_y + roll_com_correction)
                    desired_rate += swing_attitude_fraction * roll_rate_y
                torque = (
                    swing_kp_nm_rad * (desired - angle)
                    + swing_kd_nm_s_rad * (desired_rate - velocity)
                )
                if swing_gravity_compensation:
                    torque += float(data.qfrc_bias[dadr])
            elif name.startswith(f"{stance_side}_"):
                torque = (
                    kp_nm_rad * (qpos_targets[name] - angle)
                    + kd_nm_s_rad * (stance_qvel_targets[name] - velocity)
                )
            else:
                torque = kp_nm_rad * (qpos_targets[name] - angle) - kd_nm_s_rad * velocity
            if stance_gravity_compensation and name.startswith(f"{stance_side}_"):
                torque += float(data.qfrc_bias[dadr])
            if bool(model.actuator_ctrllimited[actuator]):
                lower, upper = model.actuator_ctrlrange[actuator]
                clipped = min(float(upper), max(float(lower), torque))
                if not math.isclose(clipped, torque, rel_tol=0.0, abs_tol=1e-10):
                    saturated += 1
                torque = clipped
            peak = max(peak, abs(torque))
            data.ctrl[actuator] = torque
        return peak, saturated

    settling_stance_contacts = 0
    settling_swing_contacts = 0
    peak_torque = 0.0
    saturations = 0
    for _ in range(settle_steps):
        peak, saturated = apply_controller()
        peak_torque = max(peak_torque, peak)
        saturations += saturated
        mujoco.mj_step(model, data)
        contacts = _contacted_feet(model, data)
        settling_stance_contacts += int(stance_side in contacts)
        settling_swing_contacts += int(swing_side in contacts)

    mujoco.mj_forward(model, data)
    mujoco.mj_subtreeVel(model, data)
    com_reference_xy = data.subtree_com[1, :2].copy()
    initial_root = data.qpos[root_qadr : root_qadr + 3].copy()
    stance_geom = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{stance_side}_foot_g"))
    stance_foot_initial = data.geom_xpos[stance_geom].copy()
    stance_target_xyz = tuple(float(v) for v in stance_foot_initial)
    support_polygon = _foot_corners_xy(model, data, stance_side)
    minimum_margin = _polygon_margin_xy(data.subtree_com[1, :2], support_polygon)
    stance_ik_failures = 0
    stance_contact_steps = 0
    single_support_steps = 0
    swing_contact_before_steps = 0
    double_support_contact_steps = 0
    swing_ik_failures = 0
    premature_contact = False
    premature_contact_phase: float | None = None
    max_swing_tracking_error = 0.0
    swing_geom = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{swing_side}_foot_g"))
    touchdown_detected = False
    touchdown_time: float | None = None
    touchdown_phase: float | None = None
    touchdown_position_error: float | None = None
    peak_tilt = 0.0
    elapsed = 0.0

    # SWING: follow the quintic Cartesian path while the stance foot remains fixed.
    for index in range(swing_steps):
        phase = (index + 1) / swing_steps
        swing_xyz = _sample_step_swing(
            tuple(float(v) for v in swing_start),
            tuple(float(v) for v in swing_target),
            phase,
            swing_steps * dt,
            swing_arc_clearance_m,
        )
        stance_ok = update_stance_ik(stance_target_xyz)
        stance_ik_failures += int(not stance_ok)
        ik_ok = update_swing_ik(swing_xyz)
        swing_ik_failures += int(not ik_ok)
        peak, saturated = apply_controller()
        peak_torque = max(peak_torque, peak)
        saturations += saturated
        mujoco.mj_step(model, data)
        elapsed += dt
        single_support_steps += 1
        contacts = _contacted_feet(model, data)
        stance_contact_steps += int(stance_side in contacts)
        actual_swing_xyz = data.geom_xpos[swing_geom]
        max_swing_tracking_error = max(
            max_swing_tracking_error,
            float(np.linalg.norm(actual_swing_xyz - np.asarray(swing_xyz, dtype=float))),
        )
        swing_contact = swing_side in contacts
        if swing_contact:
            landing_error = float(
                np.linalg.norm(actual_swing_xyz - swing_target)
            )
            touchdown_position_error = landing_error
            if phase < 0.90 or landing_error > 0.04:
                premature_contact = True
                premature_contact_phase = phase
                swing_contact_before_steps += 1
            else:
                touchdown_detected = True
                touchdown_time = elapsed
                touchdown_phase = phase
                touchdown_position_error = landing_error
        com = data.subtree_com[1]
        minimum_margin = min(
            minimum_margin,
            _polygon_margin_xy(com[:2], support_polygon),
        )
        rotation = data.xmat[pelvis_id].reshape(3, 3)
        peak_tilt = max(
            peak_tilt,
            math.acos(max(-1.0, min(1.0, float(rotation[2, 2])))),
        )
        if touchdown_detected or premature_contact:
            break

    # TOUCHDOWN: hold the landing target and wait briefly for floor contact.
    if not touchdown_detected and not premature_contact:
        for _ in range(wait_steps):
            landing_xyz = tuple(float(v) for v in swing_target)
            stance_ok = update_stance_ik(stance_target_xyz)
            stance_ik_failures += int(not stance_ok)
            ik_ok = update_swing_ik(landing_xyz)
            swing_ik_failures += int(not ik_ok)
            peak, saturated = apply_controller()
            peak_torque = max(peak_torque, peak)
            saturations += saturated
            mujoco.mj_step(model, data)
            elapsed += dt
            single_support_steps += 1
            contacts = _contacted_feet(model, data)
            stance_contact_steps += int(stance_side in contacts)
            actual_swing_xyz = data.geom_xpos[swing_geom]
            max_swing_tracking_error = max(
                max_swing_tracking_error,
                float(np.linalg.norm(actual_swing_xyz - np.asarray(landing_xyz, dtype=float))),
            )
            if swing_side in contacts:
                touchdown_error = float(
                    np.linalg.norm(actual_swing_xyz - swing_target)
                )
                touchdown_position_error = touchdown_error
                if touchdown_error <= 0.04:
                    touchdown_detected = True
                    touchdown_time = elapsed
                    touchdown_phase = 1.0
                    touchdown_position_error = touchdown_error
                else:
                    premature_contact = True
                    premature_contact_phase = 1.0
                break
            com = data.subtree_com[1]
            minimum_margin = min(
                minimum_margin,
                _polygon_margin_xy(com[:2], support_polygon),
            )
            rotation = data.xmat[pelvis_id].reshape(3, 3)
            peak_tilt = max(
                peak_tilt,
                math.acos(max(-1.0, min(1.0, float(rotation[2, 2])))),
            )

    # DOUBLE SUPPORT: hold the landed foot and verify both contacts persist.
    if touchdown_detected:
        for _ in range(double_steps):
            stance_ok = update_stance_ik(stance_target_xyz)
            stance_ik_failures += int(not stance_ok)
            ik_ok = update_swing_ik(tuple(float(v) for v in swing_target))
            swing_ik_failures += int(not ik_ok)
            peak, saturated = apply_controller()
            peak_torque = max(peak_torque, peak)
            saturations += saturated
            mujoco.mj_step(model, data)
            elapsed += dt
            contacts = _contacted_feet(model, data)
            double_support_contact_steps += int(
                stance_side in contacts and swing_side in contacts
            )
            rotation = data.xmat[pelvis_id].reshape(3, 3)
            peak_tilt = max(
                peak_tilt,
                math.acos(max(-1.0, min(1.0, float(rotation[2, 2])))),
            )

    mujoco.mj_forward(model, data)
    final_root = data.qpos[root_qadr : root_qadr + 3].copy()
    final_rotation = data.xmat[pelvis_id].reshape(3, 3)
    final_tilt = math.acos(max(-1.0, min(1.0, float(final_rotation[2, 2]))))
    root_drift = float(np.linalg.norm(final_root[:2] - initial_root[:2]))
    stance_geom = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{stance_side}_foot_g"))
    swing_geom = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{swing_side}_foot_g"))
    stance_slip = float(np.linalg.norm(data.geom_xpos[stance_geom, :2] - stance_foot_initial[:2]))
    swing_bottom = _foot_bottom(model, data, swing_side)
    final_swing_target_error = float(
        np.linalg.norm(data.geom_xpos[swing_geom] - swing_target)
    )
    contacts = _contacted_feet(model, data)
    both_final = stance_side in contacts and swing_side in contacts
    stance_final = stance_side in contacts
    completed = (
        pose.stance_ik.position_reached
        and pose.stance_ik.flat_sole
        and pose.swing_ik.position_reached
        and settling_stance_contacts == settle_steps
        and settling_swing_contacts == 0
        and stance_contact_steps == single_support_steps
        and swing_contact_before_steps == 0
        and not premature_contact
        and touchdown_detected
        and touchdown_position_error is not None
        and touchdown_position_error <= 0.04
        and final_swing_target_error <= 0.02
        and double_support_contact_steps == double_steps
        and both_final
        and stance_final
        and stance_ik_failures == 0
        and swing_ik_failures == 0
        and minimum_margin >= 0.0
        and stance_slip < 0.01
        and abs(swing_bottom) < 0.005
        and float(final_root[2]) > 0.68
        and root_drift < 0.05
        and final_tilt < math.radians(5.0)
        and peak_tilt < math.radians(10.0)
        and saturations == 0
    )
    return SingleStepResult(
        stance_side=stance_side,
        swing_side=swing_side,
        lateral_shift_m=lateral_shift_m,
        step_inward_m=step_inward_m,
        step_length_m=step_length_m,
        swing_duration_s=swing_duration_s,
        touchdown_detected=touchdown_detected,
        touchdown_time_s=touchdown_time,
        touchdown_phase=touchdown_phase,
        touchdown_position_error_m=touchdown_position_error,
        final_swing_target_error_m=final_swing_target_error,
        premature_swing_contact=premature_contact,
        premature_contact_phase=premature_contact_phase,
        max_swing_tracking_error_m=max_swing_tracking_error,
        stance_ik_failures=stance_ik_failures,
        swing_ik_failures=swing_ik_failures,
        stance_contact_steps=stance_contact_steps,
        swing_contact_before_touchdown_steps=swing_contact_before_steps,
        double_support_contact_steps=double_support_contact_steps,
        double_support_hold_steps=double_steps,
        minimum_com_support_margin_m=minimum_margin,
        stance_foot_slip_m=stance_slip,
        root_drift_m=root_drift,
        final_root_z_m=float(final_root[2]),
        final_tilt_rad=final_tilt,
        peak_tilt_rad=peak_tilt,
        final_swing_foot_bottom_m=swing_bottom,
        peak_abs_torque_nm=peak_torque,
        saturation_steps=saturations,
        both_feet_contact_final=both_final,
        completed=completed,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Run one MuJoCo swing-and-touchdown experiment.")
    parser.add_argument("--stance-side", choices=("L", "R"), default="L")
    parser.add_argument("--shift", type=float, default=0.155)
    parser.add_argument("--step-inward", type=float, default=0.04)
    parser.add_argument("--step-length", type=float, default=0.02)
    parser.add_argument("--swing-duration", type=float, default=1.00)
    parser.add_argument("--clearance", type=float, default=0.00)
    parser.add_argument("--swing-kp", type=float, default=600.0)
    parser.add_argument("--swing-kd", type=float, default=8.0)
    parser.add_argument("--swing-target-velocity-limit", type=float, default=3.0)
    parser.add_argument("--swing-gravity-compensation", action="store_true")
    parser.add_argument("--stance-gravity-compensation", action="store_true")
    parser.add_argument("--swing-attitude-fraction", type=float, default=0.25)
    parser.add_argument("--com-roll-gain", type=float, default=2.0)
    parser.add_argument("--com-pitch-rate-gain", type=float, default=0.5)
    parser.add_argument("--com-feedback-limit", type=float, default=0.15)
    args = parser.parse_args()
    result = simulate_single_step(
        stance_side=args.stance_side,
        lateral_shift_m=args.shift,
        step_inward_m=args.step_inward,
        step_length_m=args.step_length,
        swing_duration_s=args.swing_duration,
        swing_arc_clearance_m=args.clearance,
        swing_kp_nm_rad=args.swing_kp,
        swing_kd_nm_s_rad=args.swing_kd,
        swing_target_velocity_limit_rad_s=args.swing_target_velocity_limit,
        swing_gravity_compensation=args.swing_gravity_compensation,
        stance_gravity_compensation=args.stance_gravity_compensation,
        swing_attitude_fraction=args.swing_attitude_fraction,
        com_roll_gain_rad_m=args.com_roll_gain,
        com_pitch_rate_gain_rad_s_m=args.com_pitch_rate_gain,
        com_feedback_limit_rad=args.com_feedback_limit,
    )
    print("=== 17-DOF single-step swing/landing probe (not a walking gait) ===")
    print(f"stance/swing: {result.stance_side}/{result.swing_side}")
    print(f"lateral CoM transfer: {result.lateral_shift_m:.3f} m")
    print(f"step inward: {result.step_inward_m:.3f} m")
    print(f"step length: {result.step_length_m:.3f} m")
    print(f"CoM feedback gains (roll / pitch-rate): {args.com_roll_gain:.3f} / {args.com_pitch_rate_gain:.3f}; clamp: {args.com_feedback_limit:.3f} rad")
    print(f"stance gravity compensation: {args.stance_gravity_compensation}; swing attitude fraction: {args.swing_attitude_fraction:.2f}")
    print(f"touchdown: {result.touchdown_detected}; time: {result.touchdown_time_s}; phase: {result.touchdown_phase}")
    print(f"touchdown position error: {result.touchdown_position_error_m}")
    print(f"final swing-foot target error: {result.final_swing_target_error_m:.4f} m")
    print(f"premature swing contact: {result.premature_swing_contact} at phase {result.premature_contact_phase}")
    print(f"maximum swing-foot tracking error: {result.max_swing_tracking_error_m:.4f} m")
    print(f"stance/swing IK failures: {result.stance_ik_failures}/{result.swing_ik_failures}")
    print(f"stance contact steps during swing/wait: {result.stance_contact_steps}")
    print(f"double-support contact steps: {result.double_support_contact_steps}/{result.double_support_hold_steps}")
    print(f"minimum CoM margin before touchdown: {result.minimum_com_support_margin_m:.4f} m")
    print(f"stance-foot slip: {result.stance_foot_slip_m:.4f} m")
    print(f"root drift: {result.root_drift_m:.4f} m")
    print(f"final root height: {result.final_root_z_m:.4f} m")
    print(f"final/peak tilt: {math.degrees(result.final_tilt_rad):.3f}/{math.degrees(result.peak_tilt_rad):.3f} deg")
    print(f"final swing-foot bottom: {result.final_swing_foot_bottom_m:.4f} m")
    print(f"peak torque: {result.peak_abs_torque_nm:.2f} Nm; saturation steps: {result.saturation_steps}")
    print("result:", "PASS" if result.completed else "NOT YET COMPLETE")
    return 0 if result.completed else 1


if __name__ == "__main__":
    raise SystemExit(main())
