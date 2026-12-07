"""Low-cost 1D LIPM balance sandbox.

Analytical CoM/ZMP demonstration only: no joints, contact solver, torso dynamics,
or actuator model. This script is a low-compute first step, not a robot standing test.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class SimulationResult:
    omega_rad_s: float
    final_position_m: float
    final_velocity_m_s: float
    peak_abs_zmp_m: float
    saturation_steps: int
    steps: int
    recovered: bool
    diverged: bool


def simulate(
    *,
    initial_position_m: float = 0.08,
    initial_velocity_m_s: float = 0.0,
    com_height_m: float = 0.6601,
    zmp_limit_m: float = 0.14,
    kp: float = 1.6,
    kd_s: float = 0.7,
    dt_s: float = 0.01,
    duration_s: float = 5.0,
    position_tolerance_m: float = 0.01,
    velocity_tolerance_m_s: float = 0.02,
) -> SimulationResult:
    """Simulate x_ddot = (g / h) * (x - zmp) with bounded ZMP feedback."""
    positive = {
        "com_height_m": com_height_m,
        "zmp_limit_m": zmp_limit_m,
        "dt_s": dt_s,
        "duration_s": duration_s,
        "position_tolerance_m": position_tolerance_m,
        "velocity_tolerance_m_s": velocity_tolerance_m_s,
    }
    for name, value in positive.items():
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and greater than zero")
    if not math.isfinite(initial_position_m) or not math.isfinite(initial_velocity_m_s):
        raise ValueError("initial state must be finite")
    if not math.isfinite(kp) or kp <= 1.0:
        raise ValueError("kp must be finite and greater than 1.0 for this feedback form")
    if not math.isfinite(kd_s) or kd_s <= 0:
        raise ValueError("kd_s must be finite and greater than zero")

    g = 9.81
    omega = math.sqrt(g / com_height_m)
    x = initial_position_m
    velocity = initial_velocity_m_s
    steps = max(1, math.ceil(duration_s / dt_s))
    saturation_steps = 0
    peak_abs_zmp = 0.0
    diverged = False
    completed_steps = 0

    for _ in range(steps):
        # Simplified symmetric support bound. The real Baymax support polygon
        # is not symmetric; replace this clamp when real foot geometry is used.
        zmp_raw = kp * x + kd_s * velocity
        zmp = max(-zmp_limit_m, min(zmp_limit_m, zmp_raw))
        if abs(zmp_raw) > zmp_limit_m:
            saturation_steps += 1
        peak_abs_zmp = max(peak_abs_zmp, abs(zmp))

        acceleration = omega * omega * (x - zmp)
        # Semi-implicit Euler integration.
        velocity += acceleration * dt_s
        x += velocity * dt_s
        completed_steps += 1

        if (
            not math.isfinite(x)
            or not math.isfinite(velocity)
            or abs(x) > 10.0
            or abs(velocity) > 20.0
        ):
            diverged = True
            break

    recovered = (
        not diverged
        and abs(x) <= position_tolerance_m
        and abs(velocity) <= velocity_tolerance_m_s
    )
    return SimulationResult(
        omega_rad_s=omega,
        final_position_m=x,
        final_velocity_m_s=velocity,
        peak_abs_zmp_m=peak_abs_zmp,
        saturation_steps=saturation_steps,
        steps=completed_steps,
        recovered=recovered,
        diverged=diverged,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the low-cost 1D LIPM balance sandbox.")
    parser.add_argument("--x0", type=float, default=0.08, help="initial CoM offset in metres")
    parser.add_argument("--v0", type=float, default=0.0, help="initial CoM velocity in m/s")
    parser.add_argument("--height", type=float, default=0.6601, help="CoM height in metres")
    parser.add_argument("--zmp-limit", type=float, default=0.14, help="symmetric ZMP limit in metres")
    parser.add_argument("--kp", type=float, default=1.6, help="position feedback gain (dimensionless)")
    parser.add_argument("--kd", type=float, default=0.7, help="velocity feedback gain (seconds)")
    parser.add_argument("--dt", type=float, default=0.01, help="integration step in seconds")
    parser.add_argument("--duration", type=float, default=5.0, help="simulation duration in seconds")
    args = parser.parse_args()

    try:
        result = simulate(
            initial_position_m=args.x0,
            initial_velocity_m_s=args.v0,
            com_height_m=args.height,
            zmp_limit_m=args.zmp_limit,
            kp=args.kp,
            kd_s=args.kd,
            dt_s=args.dt,
            duration_s=args.duration,
        )
    except ValueError as exc:
        parser.error(str(exc))

    print("=== 1D LIPM sandbox (analytical model only; not a robot standing test) ===")
    print(f"natural frequency omega: {result.omega_rad_s:.3f} rad/s")
    print(f"steps completed: {result.steps}")
    print(f"final CoM offset: {result.final_position_m:.5f} m")
    print(f"final CoM velocity: {result.final_velocity_m_s:.5f} m/s")
    print(f"peak |ZMP|: {result.peak_abs_zmp_m:.3f} m")
    print(f"ZMP saturation steps: {result.saturation_steps}")
    if result.diverged:
        print("result: DIVERGED")
    elif result.recovered:
        print("result: RECOVERED in the 1D LIPM sandbox")
    else:
        print("result: NOT RECOVERED within the requested simulation time")
    print("Limit: no articulated joints, 3D support polygon, contact dynamics, or actuator limits.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
