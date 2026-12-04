"""Sweep torque-PD gains for zero-disturbance neutral holding."""
from __future__ import annotations

import math

from torque_pd import simulate


def main() -> int:
    candidates = []
    for kp in (40.0, 60.0, 80.0, 100.0, 150.0):
        for kd in (4.0, 6.0, 8.0, 10.0, 12.0):
            result = simulate(duration_s=2.0, kp_nm_rad=kp, kd_nm_s_rad=kd)
            tilt_deg = math.degrees(result.tilt_rad)
            joint_deg = math.degrees(result.max_joint_angle_rad)
            score = (
                tilt_deg
                + 40.0 * result.horizontal_drift_m
                + 0.1 * joint_deg
                + 0.05 * result.peak_abs_torque_nm
            )
            passed = (
                result.root_height_m > 0.70
                and result.horizontal_drift_m < 0.03
                and tilt_deg < 4.0
                and joint_deg < 2.5
                and result.left_foot_contact
                and result.right_foot_contact
            )
            candidates.append((not passed, score, kp, kd, result, tilt_deg, joint_deg))
    candidates.sort(key=lambda x: (x[0], x[1]))
    print("=== Torque-PD neutral-hold gain sweep ===")
    for failed, score, kp, kd, result, tilt_deg, joint_deg in candidates[:10]:
        print(
            f"pass={not failed} kp={kp:6.1f} kd={kd:5.1f} "
            f"tilt={tilt_deg:6.3f}deg joint={joint_deg:6.3f}deg "
            f"drift={result.horizontal_drift_m:.5f}m "
            f"root_z={result.root_height_m:.4f}m "
            f"peak_tau={result.peak_abs_torque_nm:.3f}Nm"
        )
    best = candidates[0]
    print(
        f"selected kp={best[2]:.1f} kd={best[3]:.1f} "
        f"pass={not best[0]}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
