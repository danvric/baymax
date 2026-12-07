"""Small deterministic sweep for the 17-DOF single-support hold probe.

This is an offline parameter diagnostic, not an optimiser or a walking controller.
It explores lateral CoM transfer, swing clearance, and joint PD stiffness while
keeping the same IK-prepared one-foot pose and MuJoCo contact model.
"""
from __future__ import annotations

import math

try:
    from .single_support import simulate_single_support
except ImportError:
    from single_support import simulate_single_support


def score(result: object) -> float:
    """Rank candidates by explicit failure penalties, then motion quality."""
    return (
        (0.0 if result.recovered else 1000.0)
        + (250.0 if not result.stance_contact else 0.0)
        + (250.0 if result.swing_contact else 0.0)
        + max(0.0, -result.minimum_com_support_margin_m) * 5000.0
        + max(0.0, 0.01 - result.final_swing_foot_bottom_m) * 1000.0
        + max(0.0, 0.68 - result.final_root_xyz_m[2]) * 1000.0
        + result.root_drift_m * 100.0
        + result.stance_foot_slip_m * 100.0
        + max(0, 200 - result.stance_contact_steps) * 10.0
        + result.swing_contact_steps * 10.0
        + result.settling_swing_contact_steps * 10.0
        + math.degrees(result.final_tilt_rad) * 5.0
        + result.saturation_steps * 10.0
    )


def main() -> int:
    candidates = []
    shifts = (0.13, 0.14, 0.145, 0.15, 0.155, 0.16)
    clearances = (0.10, 0.12)
    attitude_gains = (600.0, 800.0, 1000.0)
    attitude_damping = (24.0, 36.0)
    for side in ("L", "R"):
        for shift in shifts:
            for clearance in clearances:
                for attitude_kp in attitude_gains:
                    for attitude_kd in attitude_damping:
                        result = simulate_single_support(
                            stance_side=side,
                            lateral_shift_m=shift,
                            swing_clearance_m=clearance,
                            duration_s=1.0,
                            kp_nm_rad=600.0,
                            kd_nm_s_rad=8.0,
                            attitude_kp_nm_rad=attitude_kp,
                            attitude_kd_nm_s_rad=attitude_kd,
                            gravity_compensation=False,
                        )
                        candidates.append((score(result), side, shift, clearance, attitude_kp, attitude_kd, result))

    candidates.sort(key=lambda item: item[0])
    print("=== 17-DOF single-support parameter sweep (diagnostic only) ===")
    print(f"evaluated candidates: {len(candidates)}")
    print("score side shift lift attKp attKd margin tilt drift rootZ stanceSlip swingZ contacts L/Rsteps sat IK")
    for value, side, shift, clearance, kp, kd, result in candidates[:15]:
        print(
            f"{value:7.2f} {side:>4s} {shift:7.3f} {clearance:7.2f} {kp:6.0f} "
            f"{kd:6.0f} {result.minimum_com_support_margin_m:9.4f} "
            f"{math.degrees(result.final_tilt_rad):9.3f} {result.root_drift_m:8.4f} "
            f"{result.final_root_xyz_m[2]:7.4f} {result.stance_foot_slip_m:10.4f} "
            f"{result.final_swing_foot_bottom_m:7.4f} "
            f"{int(result.stance_contact)}/{int(result.swing_contact)} "
            f"{result.stance_contact_steps}/{result.swing_contact_steps} {result.saturation_steps} "
            f"{int(result.stance_ik_position_reached)}/{int(result.stance_ik_flat_sole)}/{int(result.swing_ik_position_reached)}"
        )
    passed = [item for item in candidates if item[-1].recovered]
    print(f"passing candidates: {len(passed)}")
    if passed:
        best = passed[0]
        print(
            "best passing: "
            f"side={best[1]}, shift={best[2]:.3f} m, "
            f"clearance={best[3]:.3f} m, attitude Kp={best[4]:.0f} Nm/rad, "
            f"attitude Kd={best[5]:.0f} Nm s/rad"
        )
    else:
        print("No candidate passed the current one-second single-support criteria.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
