"""Smooth swing-foot trajectory using quintic time scaling.

This is a kinematic reference generator only. It does not apply joint torques,
solve inverse kinematics, detect contact, or guarantee single-support balance.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class SwingSample:
    phase: float
    x_m: float
    y_m: float
    z_m: float
    vx_m_s: float
    vy_m_s: float
    vz_m_s: float
    ax_m_s2: float
    ay_m_s2: float
    az_m_s2: float


def _quintic(s: float) -> tuple[float, float, float]:
    """Return position, first derivative, and second derivative on [0, 1]."""
    s2 = s * s
    s3 = s2 * s
    s4 = s3 * s
    s5 = s4 * s
    q = 10.0 * s3 - 15.0 * s4 + 6.0 * s5
    dq = 30.0 * s2 - 60.0 * s3 + 30.0 * s4
    ddq = 60.0 * s - 180.0 * s2 + 120.0 * s3
    return q, dq, ddq


def sample_swing(
    *,
    start_xyz_m: tuple[float, float, float],
    target_xyz_m: tuple[float, float, float],
    phase: float,
    duration_s: float = 0.60,
    clearance_m: float = 0.08,
) -> SwingSample:
    """Sample a C2 continuous swing trajectory at normalized phase [0, 1].

    X/Y interpolate start-to-target using a quintic. Z follows the same base
    interpolation plus a symmetric two-half quintic lift profile whose peak is
    exactly clearance_m above the base path at phase 0.5.
    """
    if len(start_xyz_m) != 3 or len(target_xyz_m) != 3:
        raise ValueError("start_xyz_m and target_xyz_m must each contain 3 values")
    values = tuple(start_xyz_m) + tuple(target_xyz_m) + (phase, duration_s, clearance_m)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("all trajectory inputs must be finite")
    if not 0.0 <= phase <= 1.0:
        raise ValueError("phase must be in [0, 1]")
    if duration_s <= 0.0:
        raise ValueError("duration_s must be greater than zero")
    if clearance_m < 0.0:
        raise ValueError("clearance_m must be non-negative")

    q, dq, ddq = _quintic(phase)
    start = start_xyz_m
    target = target_xyz_m
    duration = duration_s

    x = start[0] + (target[0] - start[0]) * q
    y = start[1] + (target[1] - start[1]) * q
    z_base = start[2] + (target[2] - start[2]) * q

    dx = (target[0] - start[0]) * q
    dy = (target[1] - start[1]) * q
    dz_base = (target[2] - start[2]) * q
    ddx = (target[0] - start[0]) * ddq
    ddy = (target[1] - start[1]) * ddq
    ddz_base = (target[2] - start[2]) * ddq

    if phase <= 0.5:
        lift_q, lift_dq, lift_ddq = _quintic(2.0 * phase)
        lift_rate = 2.0 * lift_dq
        lift_accel = 4.0 * lift_ddq
    else:
        lift_q, lift_dq, lift_ddq = _quintic(2.0 * (1.0 - phase))
        lift_rate = -2.0 * lift_dq
        lift_accel = 4.0 * lift_ddq

    z = z_base + clearance_m * lift_q
    dx_phase = (target[0] - start[0]) * dq
    dy_phase = (target[1] - start[1]) * dq
    dz_phase = (target[2] - start[2]) * dq + clearance_m * lift_rate
    ddx_phase = (target[0] - start[0]) * ddq
    ddy_phase = (target[1] - start[1]) * ddq
    ddz_phase = (target[2] - start[2]) * ddq + clearance_m * lift_accel

    return SwingSample(
        phase=phase,
        x_m=x,
        y_m=y,
        z_m=z,
        vx_m_s=dx_phase / duration,
        vy_m_s=dy_phase / duration,
        vz_m_s=dz_phase / duration,
        ax_m_s2=ddx_phase / (duration * duration),
        ay_m_s2=ddy_phase / (duration * duration),
        az_m_s2=ddz_phase / (duration * duration),
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Sample a smooth swing-foot kinematic reference."
    )
    parser.add_argument("--start-x", type=float, default=-0.18)
    parser.add_argument("--start-y", type=float, default=0.06)
    parser.add_argument("--start-z", type=float, default=0.0)
    parser.add_argument("--target-x", type=float, default=-0.18)
    parser.add_argument("--target-y", type=float, default=0.36)
    parser.add_argument("--target-z", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=0.60)
    parser.add_argument("--clearance", type=float, default=0.08)
    args = parser.parse_args()

    print("=== Swing-foot reference (kinematic only; not a gait simulation) ===")
    print("phase    x[m]    y[m]    z[m]    vx[m/s] vy[m/s] vz[m/s]")
    for phase in (0.0, 0.25, 0.50, 0.75, 1.0):
        sample = sample_swing(
            start_xyz_m=(args.start_x, args.start_y, args.start_z),
            target_xyz_m=(args.target_x, args.target_y, args.target_z),
            phase=phase,
            duration_s=args.duration,
            clearance_m=args.clearance,
        )
        print(
            f"{phase:4.2f}  {sample.x_m:7.3f} {sample.y_m:7.3f} {sample.z_m:7.3f} "
            f"{sample.vx_m_s:7.3f} {sample.vy_m_s:7.3f} {sample.vz_m_s:7.3f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
