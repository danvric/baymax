"""Low-compute 2D LIPM sandbox using a documented snapshot of Baymax's MuJoCo foot boxes.

This is an analytical CoM/ZMP model only. It does not simulate articulated
joints, foot contact, ankle moments, or a walking gait. The foot-box dimensions
below are a manually maintained snapshot of the primary MJCF, checked by unit
tests; they are not parsed from XML at runtime.

Coordinate convention used by the current model geometry:
    +X = robot's left, -X = robot's right
    +Y = forward, -Y = backward
    +Z = upward
The XML axes and positive joint-motion directions have first-pass regression coverage; full-body feedback and single-support contact control are still unimplemented.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass


# Geometry snapshot: sim/baymax.xml and sim/baymax_torque.xml.
# Keep these constants in sync with the primary MJCF and update tests when it changes.
# Each foot geom is a box with half extents (0.17, 0.20, 0.05) m,
# local center (0, 0.06, -0.07) m. Hip/foot centerlines are at X = +/-0.18 m.
FOOT_HALF_X_M = 0.17
FOOT_HALF_Y_M = 0.20
FOOT_CENTER_Y_M = 0.06
FOOT_CENTER_X_M = 0.18


@dataclass(frozen=True)
class SupportRegion:
    """Axis-aligned rectangular support region in the robot's ground plane."""

    x_min_m: float
    x_max_m: float
    y_min_m: float
    y_max_m: float
    reference_x_m: float
    reference_y_m: float


@dataclass(frozen=True)
class SimulationResult:
    omega_rad_s: float
    final_com_offset_x_m: float
    final_com_offset_y_m: float
    final_velocity_x_m_s: float
    final_velocity_y_m_s: float
    peak_abs_zmp_x_m: float
    peak_abs_zmp_y_m: float
    saturation_steps: int
    steps: int
    recovered: bool
    diverged: bool
    support_phase: str


def support_region(phase: str = "double") -> SupportRegion:
    """Return support bounds derived from the current XML collision boxes.

    The double-support rectangle is the convex hull of both overlapping foot
    rectangles. Single-support modes use the corresponding individual foot.
    Reference CoM positions are the neutral midline for double support and the
    corresponding hip/foot centerline for single support; Y remains at zero.
    """
    y_min = FOOT_CENTER_Y_M - FOOT_HALF_Y_M
    y_max = FOOT_CENTER_Y_M + FOOT_HALF_Y_M
    if phase == "double":
        return SupportRegion(
            x_min_m=-FOOT_CENTER_X_M - FOOT_HALF_X_M,
            x_max_m=FOOT_CENTER_X_M + FOOT_HALF_X_M,
            y_min_m=y_min,
            y_max_m=y_max,
            reference_x_m=0.0,
            reference_y_m=0.0,
        )
    if phase == "left":
        return SupportRegion(
            x_min_m=FOOT_CENTER_X_M - FOOT_HALF_X_M,
            x_max_m=FOOT_CENTER_X_M + FOOT_HALF_X_M,
            y_min_m=y_min,
            y_max_m=y_max,
            reference_x_m=FOOT_CENTER_X_M,
            reference_y_m=0.0,
        )
    if phase == "right":
        return SupportRegion(
            x_min_m=-FOOT_CENTER_X_M - FOOT_HALF_X_M,
            x_max_m=-FOOT_CENTER_X_M + FOOT_HALF_X_M,
            y_min_m=y_min,
            y_max_m=y_max,
            reference_x_m=-FOOT_CENTER_X_M,
            reference_y_m=0.0,
        )
    raise ValueError("support phase must be 'double', 'left', or 'right'")


def simulate(
    *,
    support_phase: str = "double",
    initial_offset_x_m: float = 0.08,
    initial_offset_y_m: float = -0.04,
    initial_velocity_x_m_s: float = 0.0,
    initial_velocity_y_m_s: float = 0.0,
    com_height_m: float = 0.675,
    kp: float = 1.6,
    kd_s: float = 0.7,
    dt_s: float = 0.01,
    duration_s: float = 5.0,
    position_tolerance_m: float = 0.01,
    velocity_tolerance_m_s: float = 0.02,
) -> SimulationResult:
    """Simulate independent sagittal/lateral LIPM axes with bounded ZMP.

    The feedback law requests a ZMP around the selected support-phase CoM
    reference. The requested point is projected onto the axis-aligned support
    rectangle obtained from the foot collision boxes in the MuJoCo XML.
    """
    region = support_region(support_phase)
    positive = {
        "com_height_m": com_height_m,
        "dt_s": dt_s,
        "duration_s": duration_s,
        "position_tolerance_m": position_tolerance_m,
        "velocity_tolerance_m_s": velocity_tolerance_m_s,
    }
    for name, value in positive.items():
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and greater than zero")
    initial = {
        "initial_offset_x_m": initial_offset_x_m,
        "initial_offset_y_m": initial_offset_y_m,
        "initial_velocity_x_m_s": initial_velocity_x_m_s,
        "initial_velocity_y_m_s": initial_velocity_y_m_s,
    }
    for name, value in initial.items():
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if not math.isfinite(kp) or kp <= 1.0:
        raise ValueError("kp must be finite and greater than 1.0")
    if not math.isfinite(kd_s) or kd_s <= 0:
        raise ValueError("kd_s must be finite and greater than zero")

    gravity_m_s2 = 9.81
    omega = math.sqrt(gravity_m_s2 / com_height_m)
    x = region.reference_x_m + initial_offset_x_m
    y = region.reference_y_m + initial_offset_y_m
    velocity_x = initial_velocity_x_m_s
    velocity_y = initial_velocity_y_m_s
    steps = max(1, math.ceil(duration_s / dt_s))
    saturation_steps = 0
    peak_abs_zmp_x = 0.0
    peak_abs_zmp_y = 0.0
    diverged = False
    completed_steps = 0

    for _ in range(steps):
        zmp_x_raw = (
            region.reference_x_m
            + kp * (x - region.reference_x_m)
            + kd_s * velocity_x
        )
        zmp_y_raw = (
            region.reference_y_m
            + kp * (y - region.reference_y_m)
            + kd_s * velocity_y
        )
        zmp_x = min(region.x_max_m, max(region.x_min_m, zmp_x_raw))
        zmp_y = min(region.y_max_m, max(region.y_min_m, zmp_y_raw))
        if zmp_x != zmp_x_raw or zmp_y != zmp_y_raw:
            saturation_steps += 1

        peak_abs_zmp_x = max(peak_abs_zmp_x, abs(zmp_x))
        peak_abs_zmp_y = max(peak_abs_zmp_y, abs(zmp_y))

        acceleration_x = omega * omega * (x - zmp_x)
        acceleration_y = omega * omega * (y - zmp_y)
        # Semi-implicit Euler integration, matching the 1D sandbox.
        velocity_x += acceleration_x * dt_s
        velocity_y += acceleration_y * dt_s
        x += velocity_x * dt_s
        y += velocity_y * dt_s
        completed_steps += 1

        if (
            not all(math.isfinite(value) for value in (x, y, velocity_x, velocity_y))
            or abs(x) > 10.0
            or abs(y) > 10.0
            or abs(velocity_x) > 20.0
            or abs(velocity_y) > 20.0
        ):
            diverged = True
            break

    offset_x = x - region.reference_x_m
    offset_y = y - region.reference_y_m
    recovered = (
        not diverged
        and abs(offset_x) <= position_tolerance_m
        and abs(offset_y) <= position_tolerance_m
        and abs(velocity_x) <= velocity_tolerance_m_s
        and abs(velocity_y) <= velocity_tolerance_m_s
    )
    return SimulationResult(
        omega_rad_s=omega,
        final_com_offset_x_m=offset_x,
        final_com_offset_y_m=offset_y,
        final_velocity_x_m_s=velocity_x,
        final_velocity_y_m_s=velocity_y,
        peak_abs_zmp_x_m=peak_abs_zmp_x,
        peak_abs_zmp_y_m=peak_abs_zmp_y,
        saturation_steps=saturation_steps,
        steps=completed_steps,
        recovered=recovered,
        diverged=diverged,
        support_phase=support_phase,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run the low-compute 2D LIPM sandbox using Baymax foot-box support geometry."
    )
    parser.add_argument("--support", choices=("double", "left", "right"), default="double")
    parser.add_argument("--x0", type=float, default=0.08, help="initial lateral CoM offset from phase reference (m)")
    parser.add_argument("--y0", type=float, default=-0.04, help="initial forward CoM offset from phase reference (m)")
    parser.add_argument("--vx0", type=float, default=0.0, help="initial lateral CoM velocity (m/s)")
    parser.add_argument("--vy0", type=float, default=0.0, help="initial forward CoM velocity (m/s)")
    parser.add_argument("--height", type=float, default=0.675, help="CoM height (m)")
    parser.add_argument("--kp", type=float, default=1.6, help="position feedback gain (dimensionless)")
    parser.add_argument("--kd", type=float, default=0.7, help="velocity feedback gain (s)")
    parser.add_argument("--dt", type=float, default=0.01, help="integration step (s)")
    parser.add_argument("--duration", type=float, default=5.0, help="simulation duration (s)")
    args = parser.parse_args()

    try:
        region = support_region(args.support)
        result = simulate(
            support_phase=args.support,
            initial_offset_x_m=args.x0,
            initial_offset_y_m=args.y0,
            initial_velocity_x_m_s=args.vx0,
            initial_velocity_y_m_s=args.vy0,
            com_height_m=args.height,
            kp=args.kp,
            kd_s=args.kd,
            dt_s=args.dt,
            duration_s=args.duration,
        )
    except ValueError as exc:
        parser.error(str(exc))

    print("=== 2D LIPM sandbox (analytical model only; not a robot standing test) ===")
    print(f"support phase: {result.support_phase}")
    print(f"support X: [{region.x_min_m:.3f}, {region.x_max_m:.3f}] m")
    print(f"support Y: [{region.y_min_m:.3f}, {region.y_max_m:.3f}] m")
    print(f"reference CoM: ({region.reference_x_m:.3f}, {region.reference_y_m:.3f}) m")
    print(f"natural frequency omega: {result.omega_rad_s:.3f} rad/s")
    print(f"steps completed: {result.steps}")
    print(
        "final CoM offset: "
        f"x={result.final_com_offset_x_m:.5f} m, y={result.final_com_offset_y_m:.5f} m"
    )
    print(
        "final CoM velocity: "
        f"vx={result.final_velocity_x_m_s:.5f} m/s, vy={result.final_velocity_y_m_s:.5f} m/s"
    )
    print(
        "peak |ZMP|: "
        f"x={result.peak_abs_zmp_x_m:.3f} m, y={result.peak_abs_zmp_y_m:.3f} m"
    )
    print(f"ZMP saturation steps: {result.saturation_steps}")
    if result.diverged:
        print("result: DIVERGED")
    elif result.recovered:
        print("result: RECOVERED in the 2D LIPM sandbox")
    else:
        print("result: NOT RECOVERED within the requested simulation time")
    print(
        "Limit: no articulated joints, rotated foot polygons, 3D contact dynamics, "
        "ankle moments, actuator limits, or walking state transitions."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
