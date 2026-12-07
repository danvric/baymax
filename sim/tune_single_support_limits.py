"""Find approximate one-foot support disturbance limits for the 17-DOF model.

The scan targets the adverse lateral direction for each stance leg and backward
pushes along -Y. Results are diagnostic and are not physical actuator ratings.
"""
from __future__ import annotations

import math

try:
    from .single_support import simulate_single_support
except ImportError:
    from single_support import simulate_single_support


def run_case(side: str, force: tuple[float, float, float]):
    return simulate_single_support(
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
        disturbance_start_s=0.35,
        disturbance_duration_s=0.05,
    )


def main() -> int:
    cases = []
    for side, sign in (("L", -1.0), ("R", 1.0)):
        for magnitude in (100.0, 110.0, 120.0, 130.0, 140.0, 150.0):
            cases.append((side, "lateral", magnitude, (sign * magnitude, 0.0, 0.0)))
    for side in ("L", "R"):
        for magnitude in (150.0, 160.0, 170.0, 180.0, 190.0, 200.0):
            cases.append((side, "backward", magnitude, (0.0, -magnitude, 0.0)))

    print("=== 17-DOF single-support disturbance boundary scan ===")
    print("pulse: 0.05 s at t=0.35 s; measured hold: 1.5 s")
    print("side direction force[N] pass minMargin swingContacts finalTilt peakTilt rootDrift footSlip")
    for side, direction, magnitude, force in cases:
        result = run_case(side, force)
        print(
            f"{side:>4s} {direction:>9s} {magnitude:8.1f} {int(result.recovered):4d} "
            f"{result.minimum_com_support_margin_m:9.4f} {result.swing_contact_steps:13d} "
            f"{math.degrees(result.final_tilt_rad):9.3f} "
            f"{math.degrees(result.peak_tilt_rad):9.3f} "
            f"{result.root_drift_m:10.4f} {result.stance_foot_slip_m:9.4f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
