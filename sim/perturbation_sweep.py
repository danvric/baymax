"""Small-perturbation balance experiment for position and torque actuator variants.

This is a diagnostic grid, not a fully validated walking controller. It applies
a combined initial base tilt and angular-rate disturbance, then reports whether
simple local feedback recovers. No hardware commands are involved.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parent
JOINTS = [
    "head_yaw", "L_sh_pitch", "L_sh_roll", "L_elbow", "R_sh_pitch",
    "R_sh_roll", "R_elbow", "L_hip_pitch", "L_hip_roll", "L_knee",
    "L_ankle", "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle",
]


def quat_from_rpy(roll: float, pitch: float, yaw: float = 0.0) -> np.ndarray:
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def orientation(data: mujoco.MjData) -> tuple[float, float]:
    w, x, y, z = data.qpos[3:7]
    pitch = np.arctan2(2 * (w * y + x * z), 1 - 2 * (y * y + z * z))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return float(roll), float(pitch)


@dataclass
class Result:
    mode: str
    sign_pitch: int
    sign_roll: int
    final_roll: float
    final_pitch: float
    peak_roll: float
    peak_pitch: float
    min_com_z: float
    final_com_z: float
    success: bool


def run(
    mode: str,
    sign_pitch: int,
    sign_roll: int,
    perturb_roll_deg: float = 3.0,
    perturb_pitch_deg: float = 3.0,
    initial_omega: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> Result:
    filename = "baymax.xml" if mode == "position" else "baymax_torque.xml"
    model = mujoco.MjModel.from_xml_path(str(SIM / filename))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    data.qpos[:3] = (0.0, 0.0, 0.72)
    data.qpos[3:7] = quat_from_rpy(
        np.deg2rad(perturb_roll_deg),
        np.deg2rad(perturb_pitch_deg),
    )
    mujoco.mj_forward(model, data)
    data.qvel[3:6] = np.asarray(initial_omega, dtype=float)

    joint_q = {name: model.joint(name).qposadr[0] for name in JOINTS}
    joint_v = {name: model.joint(name).dofadr[0] for name in JOINTS}
    actuators = {name: model.actuator(name + "_mj").id for name in JOINTS}
    roll_hist: list[float] = []
    pitch_hist: list[float] = []
    com_hist: list[float] = []
    steps = 2400

    for _ in range(steps):
        roll, pitch = orientation(data)
        omega = data.qvel[3:6].copy()

        if mode == "position":
            # P + angular-rate damping mapped into ankle/hip setpoints.
            pitch_cmd = sign_pitch * (1.2 * pitch + 0.22 * omega[1])
            roll_cmd = sign_roll * (1.0 * roll + 0.22 * omega[0])
            data.ctrl[:] = 0.0
            data.ctrl[actuators["L_ankle"]] = pitch_cmd
            data.ctrl[actuators["R_ankle"]] = pitch_cmd
            data.ctrl[actuators["L_hip_pitch"]] = sign_pitch * 0.6 * pitch
            data.ctrl[actuators["R_hip_pitch"]] = sign_pitch * 0.6 * pitch
            data.ctrl[actuators["L_hip_roll"]] = roll_cmd
            data.ctrl[actuators["R_hip_roll"]] = roll_cmd
            data.ctrl[actuators["L_knee"]] = -0.05
            data.ctrl[actuators["R_knee"]] = -0.05
        elif mode == "torque":
            # Joint-space PD plus base orientation/velocity feedback.
            tau = np.zeros(model.nu)
            for name in JOINTS:
                q = data.qpos[joint_q[name]]
                dq = data.qvel[joint_v[name]]
                target = -0.05 if name in {"L_knee", "R_knee"} else 0.0
                tau[actuators[name]] = 60.0 * (target - q) - 6.0 * dq

            pitch_feedback = sign_pitch * (30.0 * pitch + 7.0 * omega[1])
            roll_feedback = sign_roll * (24.0 * roll + 6.0 * omega[0])
            for name in ("L_hip_pitch", "R_hip_pitch"):
                tau[actuators[name]] += pitch_feedback
            for name in ("L_ankle", "R_ankle"):
                tau[actuators[name]] += 0.35 * pitch_feedback
            for name in ("L_hip_roll", "R_hip_roll"):
                tau[actuators[name]] += roll_feedback
            data.ctrl[:] = tau
        else:
            raise ValueError(f"Unknown actuator mode: {mode}")

        mujoco.mj_step(model, data)
        r, p = orientation(data)
        roll_hist.append(float(np.rad2deg(r)))
        pitch_hist.append(float(np.rad2deg(p)))
        com_hist.append(float(data.subtree_com[1, 2]))

    final_roll = float(np.mean(roll_hist[-100:]))
    final_pitch = float(np.mean(pitch_hist[-100:]))
    # Peak metrics cover the entire 12 s trajectory, including the transient.
    peak_roll = float(np.max(np.abs(roll_hist)))
    peak_pitch = float(np.max(np.abs(pitch_hist)))
    min_com_z = float(np.min(com_hist))
    final_com_z = float(np.mean(com_hist[-100:]))
    success = (
        min_com_z > 0.60
        and abs(final_roll) < 5.0
        and abs(final_pitch) < 5.0
        and peak_roll < 15.0
        and peak_pitch < 15.0
    )
    return Result(
        mode, sign_pitch, sign_roll, final_roll, final_pitch,
        peak_roll, peak_pitch, min_com_z, final_com_z, success,
    )


def main() -> None:
    rates = (0.10, 0.10, 0.0)
    print(
        "Perturbation: initial roll=+3 deg, pitch=+3 deg; "
        f"angular rates={rates} rad/s; duration=12 s"
    )
    results = [
        run(mode, sp, sr, initial_omega=rates)
        for mode in ("position", "torque")
        for sp in (-1, 1)
        for sr in (-1, 1)
    ]
    for item in results:
        print(
            f"{item.mode:8s} signs(p,r)=({item.sign_pitch:+d},{item.sign_roll:+d}) "
            f"final(r,p)=({item.final_roll:+.2f},{item.final_pitch:+.2f})deg "
            f"peak(|r|,|p|)=({item.peak_roll:.2f},{item.peak_pitch:.2f})deg "
            f"CoMz(min/final)=({item.min_com_z:.3f}/{item.final_com_z:.3f}) "
            f"PASS={item.success}"
        )
    best = sorted(results, key=lambda x: (
        not x.success,
        max(x.peak_roll, x.peak_pitch),
        abs(x.final_roll) + abs(x.final_pitch),
    ))[0]
    print("BEST:", best)


if __name__ == "__main__":
    main()
