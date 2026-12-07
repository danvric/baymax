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
        + result.swing_ik_failures * 5.0
        + result.saturation_steps * 10.0
    )


def main() -> int:
    candidates = []
    for side in ("L", "R"):
        for lateral_shift in (0.155, 0.17):
            for step_inward in (0.00, 0.03, 0.05, 0.08):
                for duration in (0.80, 1.00):
                    for clearance in (0.00, 0.02):
                        for swing_kp in (600.0, 800.0):
                            for swing_kd in (8.0, 12.0):
                                result = simulate_single_step(
                                    stance_side=side,
                                    lateral_shift_m=lateral_shift,
                                    step_inward_m=step_inward,
                                    step_length_m=0.05,
                                    swing_duration_s=duration,
                                    swing_arc_clearance_m=clearance,
                                    swing_kp_nm_rad=swing_kp,
                                    swing_kd_nm_s_rad=swing_kd,
                                )
                                candidates.append((score(result), side, lateral_shift, step_inward, duration, clearance, swing_kp, swing_kd, result))
    candidates.sort(key=lambda item: item[0])
    print("=== 17-DOF single-step trajectory parameter sweep ===")
    print(f"candidates: {len(candidates)}")
    print("score side shift inward duration[s] arc[m] swingKp swingKd complete touchdown premature@phase landErr finalErr rootDrift margin tilt trackErr IKfail sat")
    for value, side, shift, inward, duration, clearance, swing_kp, swing_kd, result in candidates[:20]:
        print(
            f"{value:7.2f} {side:>4s} {shift:5.2f} {inward:7.2f} {duration:11.2f} {clearance:6.2f} "
            f"{swing_kp:7.0f} {swing_kd:7.0f} "
            f"{int(result.completed):8d} {int(result.touchdown_detected):9d} "
            f"{str(result.premature_contact_phase):>9s} "
            f"{str(result.touchdown_position_error_m):>8s} {result.final_swing_target_error_m:8.4f} {result.root_drift_m:9.4f} "
            f"{result.minimum_com_support_margin_m:7.4f} "
            f"{math.degrees(result.final_tilt_rad):6.2f} "
            f"{result.max_swing_tracking_error_m:8.4f} "
            f"{result.swing_ik_failures:6d} {result.saturation_steps}"
        )
    passed = [item for item in candidates if item[-1].completed]
    print(f"passing single-step candidates: {len(passed)}/{len(candidates)}")
    if passed:
        best = passed[0]
        print(
            f"best: stance={best[1]}, shift={best[2]:.3f} m, inward={best[3]:.3f} m, "
            f"duration={best[4]:.2f} s, arc clearance={best[5]:.2f} m, "
            f"swing Kp={best[6]:.0f}, Kd={best[7]:.0f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
