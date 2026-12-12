"""Experimental single-support feasibility test on the 17-DOF ankle-roll model.

This creates a quasi-static transfer pose by shifting the floating base toward
the stance foot, solving the stance foot back to its original world pose, and
lifting the opposite foot. It then tests whether joint-torque PD can maintain
that one-foot contact state under MuJoCo gravity and contact dynamics.

A pass is only a short, no-push single-support baseline. It is not a continuous
gait controller or a sim-to-real guarantee.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

import mujoco
import numpy as np

try:
    from .leg_ik import LegIKResult, solve_leg_ik
    from .stance import load_neutral_stand
except ImportError:  # Running as: python sim/single_support.py
    from leg_ik import LegIKResult, solve_leg_ik
    from stance import load_neutral_stand


JOINTS_17 = (
    "head_yaw",
    "L_sh_pitch", "L_sh_roll", "L_elbow",
    "R_sh_pitch", "R_sh_roll", "R_elbow",
    "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle_roll", "L_ankle",
    "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle_roll", "R_ankle",
)


@dataclass(frozen=True)
class SingleSupportPose:
    stance_side: str
    com_xyz_m: tuple[float, float, float]
    support_bounds_xy_m: tuple[float, float, float, float]
    support_polygon_xy_m: tuple[tuple[float, float], ...]
    com_inside_support: bool
    com_minimum_margin_m: float
    stance_ik: LegIKResult
    swing_ik: LegIKResult
    stance_foot_bottom_m: float
    swing_foot_bottom_m: float


@dataclass(frozen=True)
class SingleSupportResult:
    stance_side: str
    duration_s: float
    settling_duration_s: float
    settling_stance_contact_steps: int
    settling_swing_contact_steps: int
    initial_com_xyz_m: tuple[float, float, float]
    final_com_xyz_m: tuple[float, float, float]
    support_bounds_xy_m: tuple[float, float, float, float]
    minimum_com_support_margin_m: float
    initial_root_xyz_m: tuple[float, float, float]
    final_root_xyz_m: tuple[float, float, float]
    root_drift_m: float
    stance_foot_slip_m: float
    stance_contact_steps: int
    swing_contact_steps: int
    stance_ik_position_reached: bool
    stance_ik_flat_sole: bool
    swing_ik_position_reached: bool
    disturbance_applied_steps: int
    final_tilt_rad: float
    peak_tilt_rad: float
    final_stance_foot_bottom_m: float
    final_swing_foot_bottom_m: float
    stance_contact: bool
    swing_contact: bool
    peak_abs_torque_nm: float
    saturation_steps: int
    recovered: bool


def _tilt_x_y(quaternion: object) -> tuple[float, float]:
    """Extract small-angle pitch about X and roll about Y from a unit quaternion."""
    w, x, y, z = (float(v) for v in quaternion)
    pitch = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    roll = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return pitch, roll


def _geom_id(model: mujoco.MjModel, name: str) -> int:
    result = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name))
    if result < 0:
        raise ValueError(f"model is missing geometry {name!r}")
    return result


def _joint_addresses(model: mujoco.MjModel, name: str) -> tuple[int, int, int]:
    jid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))
    if jid < 0:
        raise ValueError(f"model is missing joint {name!r}")
    if int(model.jnt_type[jid]) != int(mujoco.mjtJoint.mjJNT_HINGE):
        raise ValueError(f"joint {name!r} is not a scalar hinge")
    actuator = int(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj")
    )
    if actuator < 0:
        raise ValueError(f"model is missing actuator {name + '_mj'!r}")
    return int(model.jnt_qposadr[jid]), int(model.jnt_dofadr[jid]), actuator


def _foot_corners_xy(
    model: mujoco.MjModel, data: mujoco.MjData, side: str
) -> np.ndarray:
    """Return the four actual oriented sole-box corners projected to world XY."""
    geom = _geom_id(model, f"{side}_foot_g")
    rotation = data.geom_xmat[geom].reshape(3, 3)
    half = model.geom_size[geom]
    local = np.asarray([
        (-half[0], -half[1], -half[2]),
        ( half[0], -half[1], -half[2]),
        ( half[0],  half[1], -half[2]),
        (-half[0],  half[1], -half[2]),
    ], dtype=float)
    return data.geom_xpos[geom, :2] + (local @ rotation[:2, :].T)


def _polygon_margin_xy(point_xy: np.ndarray, polygon_xy: np.ndarray) -> float:
    """Minimum signed distance to a convex polygon edge; negative is outside."""
    area2 = sum(
        polygon_xy[i, 0] * polygon_xy[(i + 1) % len(polygon_xy), 1]
        - polygon_xy[(i + 1) % len(polygon_xy), 0] * polygon_xy[i, 1]
        for i in range(len(polygon_xy))
    )
    orientation = 1.0 if area2 >= 0.0 else -1.0
    margins = []
    for i, start in enumerate(polygon_xy):
        edge = polygon_xy[(i + 1) % len(polygon_xy)] - start
        relative = point_xy - start
        cross = edge[0] * relative[1] - edge[1] * relative[0]
        margins.append(orientation * cross / float(np.linalg.norm(edge)))
    return min(margins)


def _foot_bottom(model: mujoco.MjModel, data: mujoco.MjData, side: str) -> float:
    """Exact lowest world-Z point of an oriented rectangular foot collision box."""
    geom = _geom_id(model, f"{side}_foot_g")
    rotation = data.geom_xmat[geom].reshape(3, 3)
    half = model.geom_size[geom]
    vertical_radius = float(np.dot(np.abs(rotation[2, :]), half))
    return float(data.geom_xpos[geom, 2] - vertical_radius)


def _contacted_feet(model: mujoco.MjModel, data: mujoco.MjData) -> set[str]:
    floor = _geom_id(model, "floor")
    names = set()
    for i in range(data.ncon):
        contact = data.contact[i]
        pair = (int(contact.geom1), int(contact.geom2))
        if floor not in pair:
            continue
        other = pair[1] if pair[0] == floor else pair[0]
        geom_name = model.geom(other).name
        if geom_name == "L_foot_g":
            names.add("L")
        elif geom_name == "R_foot_g":
            names.add("R")
    return names


def prepare_single_support_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    stance_side: str = "L",
    lateral_shift_m: float = 0.06,
    swing_clearance_m: float = 0.03,
) -> SingleSupportPose:
    """Construct a 17-DOF one-foot-support starting pose using leg IK."""
    if model.nu != 17:
        raise ValueError("single-support test requires the experimental 17-DOF model")
    if stance_side not in ("L", "R"):
        raise ValueError("stance_side must be 'L' or 'R'")
    if not math.isfinite(lateral_shift_m) or lateral_shift_m <= 0.0:
        raise ValueError("lateral_shift_m must be finite and positive")
    if not math.isfinite(swing_clearance_m) or swing_clearance_m <= 0.0:
        raise ValueError("swing_clearance_m must be finite and positive")

    load_neutral_stand(model, data)
    swing_side = "R" if stance_side == "L" else "L"
    shift_sign = 1.0 if stance_side == "L" else -1.0

    stance_geom = _geom_id(model, f"{stance_side}_foot_g")
    swing_geom = _geom_id(model, f"{swing_side}_foot_g")
    stance_target = tuple(float(v) for v in data.geom_xpos[stance_geom])
    swing_initial = data.geom_xpos[swing_geom].copy()
    swing_target = (
        float(swing_initial[0]),
        float(swing_initial[1]),
        float(swing_initial[2] + swing_clearance_m),
    )

    root_joint = int(
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root")
    )
    if root_joint < 0:
        raise ValueError("model is missing floating root joint")
    root_qadr = int(model.jnt_qposadr[root_joint])
    data.qpos[root_qadr] += shift_sign * lateral_shift_m
    mujoco.mj_forward(model, data)

    stance_ik = solve_leg_ik(
        model, data, side=stance_side, target_xyz_m=stance_target
    )
    swing_ik = solve_leg_ik(
        model, data, side=swing_side, target_xyz_m=swing_target
    )
    mujoco.mj_forward(model, data)

    com = data.subtree_com[1].copy()
    foot_corners = _foot_corners_xy(model, data, stance_side)
    bounds = (
        float(np.min(foot_corners[:, 0])), float(np.max(foot_corners[:, 0])),
        float(np.min(foot_corners[:, 1])), float(np.max(foot_corners[:, 1])),
    )
    minimum_margin = _polygon_margin_xy(com[:2], foot_corners)

    return SingleSupportPose(
        stance_side=stance_side,
        com_xyz_m=tuple(float(v) for v in com),
        support_bounds_xy_m=bounds,
        support_polygon_xy_m=tuple(tuple(float(v) for v in point) for point in foot_corners),
        com_inside_support=minimum_margin >= 0.0,
        com_minimum_margin_m=minimum_margin,
        stance_ik=stance_ik,
        swing_ik=swing_ik,
        stance_foot_bottom_m=_foot_bottom(model, data, stance_side),
        swing_foot_bottom_m=_foot_bottom(model, data, swing_side),
    )


def simulate_single_support(
    *,
    stance_side: str = "L",
    lateral_shift_m: float = 0.155,
    swing_clearance_m: float = 0.10,
    duration_s: float = 1.0,
    kp_nm_rad: float = 600.0,
    kd_nm_s_rad: float = 8.0,
    attitude_kp_nm_rad: float = 1000.0,
    attitude_kd_nm_s_rad: float = 24.0,
    pitch_sign: int = 1,
    roll_sign: int = 1,
    gravity_compensation: bool = False,
    settling_duration_s: float = 0.05,
    disturbance_force_xyz_n: tuple[float, float, float] = (0.0, 0.0, 0.0),
    disturbance_torque_xyz_nm: tuple[float, float, float] = (0.0, 0.0, 0.0),
    disturbance_start_s: float = 0.25,
    disturbance_duration_s: float = 0.05,
    com_pitch_gain_rad_m: float = 0.0,
    com_roll_gain_rad_m: float = 0.0,
    com_pitch_rate_gain_rad_s_m: float = 0.0,
    com_roll_rate_gain_rad_s_m: float = 0.0,
    com_pitch_sign: int = -1,
    com_roll_sign: int = 1,
) -> SingleSupportResult:
    """Run torque-PD hold on a kinematically prepared one-foot stance."""
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError("duration_s must be finite and positive")
    if not math.isfinite(settling_duration_s) or settling_duration_s < 0.0:
        raise ValueError("settling_duration_s must be finite and non-negative")
    if len(disturbance_force_xyz_n) != 3 or len(disturbance_torque_xyz_nm) != 3:
        raise ValueError("disturbance force and torque must each have three components")
    if not all(math.isfinite(float(v)) for v in (*disturbance_force_xyz_n, *disturbance_torque_xyz_nm)):
        raise ValueError("disturbance force and torque components must be finite")
    if not math.isfinite(disturbance_start_s) or disturbance_start_s < 0.0:
        raise ValueError("disturbance_start_s must be finite and non-negative")
    if not math.isfinite(disturbance_duration_s) or disturbance_duration_s <= 0.0:
        raise ValueError("disturbance_duration_s must be finite and positive")
    com_gains = (
        com_pitch_gain_rad_m, com_roll_gain_rad_m,
        com_pitch_rate_gain_rad_s_m, com_roll_rate_gain_rad_s_m,
    )
    if not all(math.isfinite(value) and value >= 0.0 for value in com_gains):
        raise ValueError("CoM feedback gains must be finite and non-negative")
    if com_pitch_sign not in (-1, 1) or com_roll_sign not in (-1, 1):
        raise ValueError("CoM feedback signs must be either -1 or +1")
    if not math.isfinite(kp_nm_rad) or kp_nm_rad <= 0.0:
        raise ValueError("kp_nm_rad must be finite and positive")
    if not math.isfinite(kd_nm_s_rad) or kd_nm_s_rad < 0.0:
        raise ValueError("kd_nm_s_rad must be finite and non-negative")
    if not math.isfinite(attitude_kp_nm_rad) or attitude_kp_nm_rad < 0.0:
        raise ValueError("attitude_kp_nm_rad must be finite and non-negative")
    if not math.isfinite(attitude_kd_nm_s_rad) or attitude_kd_nm_s_rad < 0.0:
        raise ValueError("attitude_kd_nm_s_rad must be finite and non-negative")
    if pitch_sign not in (-1, 1) or roll_sign not in (-1, 1):
        raise ValueError("pitch_sign and roll_sign must be either -1 or +1")

    from pathlib import Path
    model_path = Path(__file__).with_name("baymax_torque_17dof.xml")
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    pose = prepare_single_support_pose(
        model,
        data,
        stance_side=stance_side,
        lateral_shift_m=lateral_shift_m,
        swing_clearance_m=swing_clearance_m,
    )
    swing_side = "R" if stance_side == "L" else "L"
    qpos_targets = {}
    joints = {}
    for name in JOINTS_17:
        qadr, dadr, actuator = _joint_addresses(model, name)
        qpos_targets[name] = float(data.qpos[qadr])
        joints[name] = (qadr, dadr, actuator)

    root_joint = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root"))
    root_qadr = int(model.jnt_qposadr[root_joint])
    root_dadr = int(model.jnt_dofadr[root_joint])
    pelvis_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis"))
    dt = float(model.opt.timestep)
    steps = max(1, math.ceil(duration_s / dt))
    com_reference_xy = np.asarray(pose.com_xyz_m[:2], dtype=float)
    settle_steps = max(0, math.ceil(settling_duration_s / dt))

    def apply_controller() -> tuple[float, int]:
        mujoco.mj_forward(model, data)
        quaternion = data.qpos[root_qadr + 3 : root_qadr + 7]
        pitch_x, roll_y = _tilt_x_y(quaternion)
        mujoco.mj_subtreeVel(model, data)
        com_xy = data.subtree_com[1, :2]
        com_velocity = data.subtree_linvel[1]
        com_dx = float(com_xy[0] - com_reference_xy[0])
        com_dy = float(com_xy[1] - com_reference_xy[1])
        com_vx, com_vy = float(com_velocity[0]), float(com_velocity[1])
        angular_rate = data.qvel[root_dadr + 3 : root_dadr + 6]
        pitch_rate_x = float(angular_rate[0])
        roll_rate_y = float(angular_rate[1])
        local_peak = 0.0
        local_saturations = 0
        for name, (qadr, dadr, actuator) in joints.items():
            angle = float(data.qpos[qadr])
            velocity = float(data.qvel[dadr])
            if name in ("L_hip_pitch", "R_hip_pitch") and attitude_kp_nm_rad > 0.0:
                desired = (
                    qpos_targets[name] + pitch_sign * pitch_x
                    + com_pitch_sign * (
                        com_pitch_gain_rad_m * com_dy
                        + com_pitch_rate_gain_rad_s_m * com_vy
                    )
                )
                desired_rate = pitch_sign * pitch_rate_x
                torque = (
                    attitude_kp_nm_rad * (desired - angle)
                    + attitude_kd_nm_s_rad * (desired_rate - velocity)
                )
            elif name in ("L_hip_roll", "R_hip_roll") and attitude_kp_nm_rad > 0.0:
                desired = (
                    qpos_targets[name] + roll_sign * roll_y
                    + com_roll_sign * (
                        com_roll_gain_rad_m * com_dx
                        + com_roll_rate_gain_rad_s_m * com_vx
                    )
                )
                desired_rate = roll_sign * roll_rate_y
                torque = (
                    attitude_kp_nm_rad * (desired - angle)
                    + attitude_kd_nm_s_rad * (desired_rate - velocity)
                )
            else:
                torque = kp_nm_rad * (qpos_targets[name] - angle) - kd_nm_s_rad * velocity
            if gravity_compensation:
                torque += float(data.qfrc_bias[dadr])
            if bool(model.actuator_ctrllimited[actuator]):
                lower, upper = model.actuator_ctrlrange[actuator]
                clipped = min(float(upper), max(float(lower), torque))
                if not math.isclose(clipped, torque, rel_tol=0.0, abs_tol=1e-10):
                    local_saturations += 1
                torque = clipped
            local_peak = max(local_peak, abs(torque))
            data.ctrl[actuator] = torque
        return local_peak, local_saturations

    settling_stance_contacts = 0
    settling_swing_contacts = 0
    peak_torque = 0.0
    saturations = 0
    for _ in range(settle_steps):
        local_peak, local_saturations = apply_controller()
        peak_torque = max(peak_torque, local_peak)
        saturations += local_saturations
        mujoco.mj_step(model, data)
        contacts_now = _contacted_feet(model, data)
        settling_stance_contacts += int(stance_side in contacts_now)
        settling_swing_contacts += int(swing_side in contacts_now)

    mujoco.mj_forward(model, data)
    settling_contacts = _contacted_feet(model, data)
    settling_stance_contact = stance_side in settling_contacts
    com_reference_xy = data.subtree_com[1, :2].copy()
    settling_swing_contact = swing_side in settling_contacts
    initial_root = data.qpos[root_qadr : root_qadr + 3].copy()
    initial_com = data.subtree_com[1].copy()
    support_polygon = _foot_corners_xy(model, data, stance_side)
    support_bounds = (
        float(np.min(support_polygon[:, 0])), float(np.max(support_polygon[:, 0])),
        float(np.min(support_polygon[:, 1])), float(np.max(support_polygon[:, 1])),
    )
    initial_margin = _polygon_margin_xy(initial_com[:2], support_polygon)
    stance_foot_initial = data.geom_xpos[_geom_id(model, f"{stance_side}_foot_g")].copy()
    stance_contact_steps = 0
    swing_contact_steps = 0
    min_margin = initial_margin
    disturbance_applied_steps = 0
    initial_rotation = data.xmat[pelvis_id].reshape(3, 3)
    peak_tilt = math.acos(max(-1.0, min(1.0, float(initial_rotation[2, 2]))))
    force_active = any(abs(float(v)) > 0.0 for v in disturbance_force_xyz_n)
    torque_active = any(abs(float(v)) > 0.0 for v in disturbance_torque_xyz_nm)
    for step_index in range(steps):
        local_peak, local_saturations = apply_controller()
        peak_torque = max(peak_torque, local_peak)
        saturations += local_saturations
        elapsed_s = (step_index + 1) * dt
        data.xfrc_applied[pelvis_id, :] = 0.0
        if (
            disturbance_start_s <= elapsed_s < disturbance_start_s + disturbance_duration_s
            and (force_active or torque_active)
        ):
            data.xfrc_applied[pelvis_id, :3] = disturbance_force_xyz_n
            data.xfrc_applied[pelvis_id, 3:] = disturbance_torque_xyz_nm
            disturbance_applied_steps += 1
        mujoco.mj_step(model, data)
        com = data.subtree_com[1]
        min_margin = min(min_margin, _polygon_margin_xy(com[:2], support_polygon))
        contacted_now = _contacted_feet(model, data)
        stance_contact_steps += int(stance_side in contacted_now)
        swing_contact_steps += int(swing_side in contacted_now)
        rotation = data.xmat[pelvis_id].reshape(3, 3)
        tilt = math.acos(max(-1.0, min(1.0, float(rotation[2, 2]))))
        peak_tilt = max(peak_tilt, tilt)

    data.xfrc_applied[pelvis_id, :] = 0.0
    mujoco.mj_forward(model, data)
    swing_side = "R" if stance_side == "L" else "L"
    contacts = _contacted_feet(model, data)
    final_com = data.subtree_com[1].copy()
    final_root = data.qpos[root_qadr : root_qadr + 3].copy()
    final_rotation = data.xmat[pelvis_id].reshape(3, 3)
    final_tilt = math.acos(max(-1.0, min(1.0, float(final_rotation[2, 2]))))
    root_drift = float(np.linalg.norm(final_root[:2] - initial_root[:2]))
    stance_foot_final = data.geom_xpos[_geom_id(model, f"{stance_side}_foot_g")]
    stance_foot_slip = float(np.linalg.norm(stance_foot_final[:2] - stance_foot_initial[:2]))
    stance_bottom = _foot_bottom(model, data, stance_side)
    swing_bottom = _foot_bottom(model, data, swing_side)
    stance_contact = stance_side in contacts
    swing_contact = swing_side in contacts
    minimum_margin_final = _polygon_margin_xy(final_com[:2], support_polygon)
    min_margin = min(min_margin, minimum_margin_final)
    recovered = (
        pose.stance_ik.position_reached
        and initial_margin >= 0.0
        and (settle_steps == 0 or settling_stance_contact)
        and not settling_swing_contact
        and settling_swing_contacts == 0
        and pose.stance_ik.flat_sole
        and pose.swing_ik.position_reached
        and swing_bottom > 0.005
        and stance_contact
        and not swing_contact
        and stance_contact_steps == steps
        and swing_contact_steps == 0
        and stance_foot_slip < 0.01
        and min_margin >= 0.0
        and minimum_margin_final >= 0.0
        and float(final_root[2]) > 0.68
        and root_drift < 0.04
        and final_tilt < math.radians(5.0)
        and peak_tilt < math.radians(10.0)
        and saturations == 0
    )
    return SingleSupportResult(
        stance_side=stance_side,
        duration_s=steps * dt,
        settling_duration_s=settle_steps * dt,
        settling_stance_contact_steps=settling_stance_contacts,
        settling_swing_contact_steps=settling_swing_contacts,
        initial_com_xyz_m=tuple(float(v) for v in initial_com),
        final_com_xyz_m=tuple(float(v) for v in final_com),
        support_bounds_xy_m=support_bounds,
        minimum_com_support_margin_m=min_margin,
        initial_root_xyz_m=tuple(float(v) for v in initial_root),
        final_root_xyz_m=tuple(float(v) for v in final_root),
        root_drift_m=root_drift,
        stance_foot_slip_m=stance_foot_slip,
        stance_contact_steps=stance_contact_steps,
        swing_contact_steps=swing_contact_steps,
        stance_ik_position_reached=pose.stance_ik.position_reached,
        stance_ik_flat_sole=pose.stance_ik.flat_sole,
        swing_ik_position_reached=pose.swing_ik.position_reached,
        disturbance_applied_steps=disturbance_applied_steps,
        final_tilt_rad=final_tilt,
        peak_tilt_rad=peak_tilt,
        final_stance_foot_bottom_m=stance_bottom,
        final_swing_foot_bottom_m=swing_bottom,
        stance_contact=stance_contact,
        swing_contact=swing_contact,
        peak_abs_torque_nm=peak_torque,
        saturation_steps=saturations,
        recovered=recovered,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Probe one-foot support under MuJoCo gravity and contact dynamics (experimental 17-DOF model)."
    )
    parser.add_argument("--stance-side", choices=("L", "R"), default="L")
    parser.add_argument("--shift", type=float, default=0.155)
    parser.add_argument("--clearance", type=float, default=0.10)
    parser.add_argument("--duration", type=float, default=1.0)
    parser.add_argument("--kp", type=float, default=600.0)
    parser.add_argument("--kd", type=float, default=8.0)
    parser.add_argument("--attitude-kp", type=float, default=1000.0)
    parser.add_argument("--attitude-kd", type=float, default=24.0)
    parser.add_argument("--pitch-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--roll-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--settle-duration", type=float, default=0.05)
    parser.add_argument("--gravity-compensation", action="store_true")
    parser.add_argument("--push-x", type=float, default=0.0)
    parser.add_argument("--push-y", type=float, default=0.0)
    parser.add_argument("--push-z", type=float, default=0.0)
    parser.add_argument("--torque-x", type=float, default=0.0)
    parser.add_argument("--torque-y", type=float, default=0.0)
    parser.add_argument("--torque-z", type=float, default=0.0)
    parser.add_argument("--push-start", type=float, default=0.25)
    parser.add_argument("--push-duration", type=float, default=0.05)
    parser.add_argument("--com-pitch-gain", type=float, default=0.0)
    parser.add_argument("--com-roll-gain", type=float, default=0.0)
    parser.add_argument("--com-pitch-rate-gain", type=float, default=0.0)
    parser.add_argument("--com-roll-rate-gain", type=float, default=0.0)
    parser.add_argument("--com-pitch-sign", type=int, choices=(-1, 1), default=-1)
    parser.add_argument("--com-roll-sign", type=int, choices=(-1, 1), default=1)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(
        str(__import__("pathlib").Path(__file__).with_name("baymax_torque_17dof.xml"))
    )
    data = mujoco.MjData(model)
    pose = prepare_single_support_pose(
        model,
        data,
        stance_side=args.stance_side,
        lateral_shift_m=args.shift,
        swing_clearance_m=args.clearance,
    )
    result = simulate_single_support(
        stance_side=args.stance_side,
        lateral_shift_m=args.shift,
        swing_clearance_m=args.clearance,
        duration_s=args.duration,
        kp_nm_rad=args.kp,
        kd_nm_s_rad=args.kd,
        attitude_kp_nm_rad=args.attitude_kp,
        attitude_kd_nm_s_rad=args.attitude_kd,
        pitch_sign=args.pitch_sign,
        roll_sign=args.roll_sign,
        gravity_compensation=args.gravity_compensation,
        settling_duration_s=args.settle_duration,
        disturbance_force_xyz_n=(args.push_x, args.push_y, args.push_z),
        disturbance_torque_xyz_nm=(args.torque_x, args.torque_y, args.torque_z),
        disturbance_start_s=args.push_start,
        disturbance_duration_s=args.push_duration,
        com_pitch_gain_rad_m=args.com_pitch_gain,
        com_roll_gain_rad_m=args.com_roll_gain,
        com_pitch_rate_gain_rad_s_m=args.com_pitch_rate_gain,
        com_roll_rate_gain_rad_s_m=args.com_roll_rate_gain,
        com_pitch_sign=args.com_pitch_sign,
        com_roll_sign=args.com_roll_sign,
    )
    print("=== Single-support feasibility probe (experimental 17 DOF) ===")
    print(f"stance side: {result.stance_side}")
    print(f"CoM initial/final: {result.initial_com_xyz_m} -> {result.final_com_xyz_m} m")
    print(f"support bounds XY: {result.support_bounds_xy_m}")
    print(f"initial CoM inside support: {pose.com_inside_support}")
    print(f"initial CoM support margin: {pose.com_minimum_margin_m:.4f} m")
    print(f"minimum CoM support margin: {result.minimum_com_support_margin_m:.4f} m")
    print(f"stance/swing IK: {pose.stance_ik.position_error_m:.6f}/{pose.swing_ik.position_error_m:.6f} m")
    print(f"stance/swing sole flat: {pose.stance_ik.flat_sole}/{pose.swing_ik.flat_sole}")
    print(f"initial stance/swing bottom: {pose.stance_foot_bottom_m:.4f}/{pose.swing_foot_bottom_m:.4f} m")
    print(f"final stance/swing bottom: {result.final_stance_foot_bottom_m:.4f}/{result.final_swing_foot_bottom_m:.4f} m")
    print(f"stance/swing contact: {result.stance_contact}/{result.swing_contact}")
    print(f"root drift: {result.root_drift_m:.4f} m")
    print(f"stance-foot slip: {result.stance_foot_slip_m:.4f} m")
    print(f"settling duration: {result.settling_duration_s:.3f} s")
    print(f"settling stance/swing contact steps: {result.settling_stance_contact_steps}/{result.settling_swing_contact_steps}")
    print(f"stance/swing contact steps: {result.stance_contact_steps}/{result.swing_contact_steps}")
    print(f"IK reached (stance position/flat, swing position): {result.stance_ik_position_reached}/{result.stance_ik_flat_sole}/{result.swing_ik_position_reached}")
    print(f"CoM feedback gains pitch/roll position: {args.com_pitch_gain:.2f}/{args.com_roll_gain:.2f} rad/m")
    print(f"CoM feedback gains pitch/roll rate: {args.com_pitch_rate_gain:.2f}/{args.com_roll_rate_gain:.2f} rad s/m")
    print(f"final/peak tilt: {math.degrees(result.final_tilt_rad):.3f}/{math.degrees(result.peak_tilt_rad):.3f} deg")
    print(f"disturbance applied steps: {result.disturbance_applied_steps}")
    print(f"peak torque: {result.peak_abs_torque_nm:.2f} Nm; saturation steps: {result.saturation_steps}")
    print("result:", "PASS" if result.recovered else "NOT YET STABLE")
    # Fail this explicit diagnostic target if the stated support criteria are not met.
    return 0 if result.recovered else 1


if __name__ == "__main__":
    raise SystemExit(main())
