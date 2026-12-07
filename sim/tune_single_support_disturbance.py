"""Probe disturbance-recovery limits of the 17-DOF one-foot support hold.

Each case starts from the same IK-prepared, pre-settled support pose. A short
pelvis force or torque pulse is applied once; the remaining simulation interval
measures whether the robot returns to a safe one-foot support state.
"""
from __future__ import annotations

import math

try:
    from .single_support import simulate_single_support
except ImportError:
    from single_support import simulate_single_support


def main() -> int:
    cases = []
    for axis in ("x", "y"):
        for magnitude in (100.0, 150.0, 200.0, 250.0):
            for sign in (-1.0, 1.0):
                force = [0.0, 0.0, 0.0]
                force[0 if axis == "x" else 1] = sign * magnitude
                cases.append((f"F{axis}", tuple(force), (0.0, 0.0, 0.0)))
    for axis in ("x", "y"):
        for magnitude in (20.0, 30.0, 40.0, 50.0):
            for sign in (-1.0, 1.0):
                torque = [0.0, 0.0, 0.0]
                torque[0 if axis == "x" else 1] = sign * magnitude
                cases.append((f"T{axis}", (0.0, 0.0, 0.0), tuple(torque)))

    results = []
    for side in ("L", "R"):
        for label, force, torque in cases:
            result = simulate_single_support(
                stance_side=side,
                lateral_shift_m=0.155,
                swing_clearance_m=0.10,
                duration_s=1.5,
                kp_nm_rad=600.0,
                kd_nm_s_rad=8.0,
                attitude_kp_nm_rad=1000.0,
                attitude_kd_nm_s_rad=24.0,
                gravity_compensation=False,
                settling_duration_s=0.05,
                disturbance_force_xyz_n=force,
                disturbance_torque_xyz_nm=torque,
                disturbance_start_s=0.35,
                disturbance_duration_s=0.05,
            )
            results.append((side, label, force, torque, result))

    print("=== 17-DOF single-support disturbance recovery sweep ===")
    print(f"cases: {len(results)}; pulse: 0.05 s at t=0.35 s; hold: 1.5 s; force sweep: 100-250 N; torque sweep: 20-50 Nm")
    print("side type force[N] torque[Nm] pass steps stance/swing minMargin finalTilt peakTilt footSlip sat")
    for side, label, force, torque, result in results:
        print(
            f"{side:>4s} {label:>4s} {str(force):>18s} {str(torque):>18s} "
            f"{int(result.recovered):4d} {result.disturbance_applied_steps:5d} "
            f"{result.stance_contact_steps}/{result.swing_contact_steps} "
            f"{result.minimum_com_support_margin_m:9.4f} "
            f"{math.degrees(result.final_tilt_rad):9.3f} "
            f"{math.degrees(result.peak_tilt_rad):9.3f} "
            f"{result.stance_foot_slip_m:9.4f} {result.saturation_steps}"
        )
    passed = sum(1 for *_, result in results if result.recovered)
    print(f"passing disturbance cases: {passed}/{len(results)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
