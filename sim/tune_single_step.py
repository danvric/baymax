"""Sweep low-cost one-step swing trajectory parameters on the 17-DOF model."""
from __future__ import annotations

import math

try:
    from .single_step import simulate_single_step
except ImportError:
    from single_step import simulate_single_step


def score(result: object) -> float:
    return (
        (0.0 if result.completed else 1000.0)
        + (300.0 if result.premature_swing_contact else 0.0)
        + (200.0 if not result.touchdown_detected else 0.0)
        + max(0.0, -result.minimum_com_support_margin_m) * 5000.0
        + max(0.0, result.root_drift_m - 0.05) * 1000.0
        + max(0.0, math.degrees(result.final_tilt_rad) - 5.0) * 10.0
        + (max(0.0, result.touchdown_position_error_m - 0.04) * 1000.0 if result.touchdown_position_error_m is not None else 100.0)
        + result.final_swing_target_error_m * 1000.0
        + result.max_swing_tracking_error_m * 100.0
        + result.stance_ik_failures * 5.0
        + result.swing_ik_failures * 5.0
        + max(0.0, result.stance_foot_slip_m - 0.01) * 1000.0
        + max(0.0, abs(result.final_swing_foot_bottom_m) - 0.005) * 1000.0
        + (result.double_support_hold_steps - result.double_support_contact_steps) * 10.0
        + result.saturation_steps * 10.0
    )


def main() -> int:
    candidates = []
    for side in ("L", "R"):
        for lateral_shift in (0.155, 0.17):
            for step_inward in (0.05, 0.08):
                for step_length in (0.01, 0.02):
                    for initial_clearance in (0.05, 0.06):
                        result = simulate_single_step(
                            stance_side=side,
                            lateral_shift_m=lateral_shift,
                            step_inward_m=step_inward,
                            step_length_m=step_length,
                            initial_swing_clearance_m=initial_clearance,
                            swing_duration_s=1.00,
                            swing_arc_clearance_m=0.0,
                            double_support_hold_s=0.40,
                            swing_kp_nm_rad=600.0,
                            swing_kd_nm_s_rad=8.0,
                            stance_gravity_compensation=True,
                        )
                        candidates.append((score(result), side, lateral_shift, step_inward, step_length, initial_clearance, 0.40, result))
    candidates.sort(key=lambda item: item[0])
    print("=== 17-DOF single-step trajectory parameter sweep ===")
    print(f"candidates: {len(candidates)}")
    print("score side shift inward length clearance doubleHold complete touchdown premature@phase landErr finalErr rootDrift margin tilt trackErr stanceSlip doubleContact swingBottom stanceIK swingIK sat")
    for value, side, shift, inward, length, initial_clearance, double_hold, result in candidates[:20]:
        print(
            f"{value:7.2f} {side:>4s} {shift:5.2f} {inward:7.2f} {length:6.2f} "
            f"{initial_clearance:9.2f} {double_hold:10.2f} "
            f"{int(result.completed):8d} {int(result.touchdown_detected):9d} "
            f"{str(result.premature_contact_phase):>9s} "
            f"{str(result.touchdown_position_error_m):>8s} {result.final_swing_target_error_m:8.4f} {result.root_drift_m:9.4f} "
            f"{result.minimum_com_support_margin_m:7.4f} "
            f"{math.degrees(result.final_tilt_rad):6.2f} "
            f"{result.max_swing_tracking_error_m:8.4f} "
            f"{result.stance_foot_slip_m:9.4f} "
            f"{result.double_support_contact_steps:5d} "
            f"{result.final_swing_foot_bottom_m:10.4f} "
            f"{result.stance_ik_failures:7d} {result.swing_ik_failures:7d} {result.saturation_steps}"
        )
    passed = [item for item in candidates if item[-1].completed]
    print(f"passing single-step candidates: {len(passed)}/{len(candidates)}")
    if passed:
        best = passed[0]
        print(
            f"best: stance={best[1]}, shift={best[2]:.3f} m, inward={best[3]:.3f} m, "
            f"step={best[4]:.3f} m, initial clearance={best[5]:.3f} m, "
            f"double-support hold={best[6]:.2f} s"
        )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
