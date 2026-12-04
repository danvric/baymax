"""Low-compute sweep of hip-pitch attitude-loop gains after a small impulse."""
from __future__ import annotations

import math

from sim.torque_balance import simulate


def main() -> int:
    kp_values = (20.0, 50.0, 100.0, 200.0, 400.0)
    kd_values = (2.0, 6.0, 12.0, 24.0)
    candidates = []

    for sign in (-1, 1):
        for kp in kp_values:
            for kd in kd_values:
                result = simulate(
                    duration_s=1.5,
                    pitch_kp_nm_rad=kp,
                    pitch_kd_nm_s_rad=kd,
                    roll_kp_nm_rad=0.1,
                    roll_kd_nm_s_rad=0.1,
                    disturbance_torque_x_nm=0.25,
                    disturbance_torque_y_nm=0.0,
                    disturbance_start_s=0.35,
                    disturbance_duration_s=0.05,
                    pitch_sign=sign,
                    roll_sign=1,
                )
                final_tilt_deg = math.degrees(
                    math.hypot(result.final_pitch_rad, result.final_roll_rad)
                )
                peak_tilt_deg = math.degrees(result.peak_tilt_rad)
                score = (
                    final_tilt_deg
                    + 0.15 * peak_tilt_deg
                    + 30.0 * result.horizontal_drift_m
                    + max(0.0, 0.68 - result.final_root_height_m) * 100.0
                )
                candidates.append((
                    score, sign, kp, kd, result,
                    final_tilt_deg, peak_tilt_deg
                ))

    candidates.sort(key=lambda item: item[0])
    print("=== Torque hip-pitch gain sweep (small +X impulse) ===")
    print("score combines final/peak tilt, horizontal drift, and root-height loss.")
    for score, sign, kp, kd, result, final_tilt, peak_tilt in candidates[:12]:
        print(
            f"score={score:7.3f} sign={sign:+d} kp={kp:6.1f} kd={kd:5.1f} "
            f"final_tilt={final_tilt:6.2f}deg peak_tilt={peak_tilt:6.2f}deg "
            f"drift={result.horizontal_drift_m:.4f}m "
            f"root_z={result.final_root_height_m:.4f}m "
            f"com_z_min={result.minimum_com_height_m:.4f}m"
        )
    best = candidates[0]
    print(
        "best candidate:",
        f"sign={best[1]:+d}, kp={best[2]:.1f}, kd={best[3]:.1f}, "
        f"recovered={best[4].recovered}"
    )
    # This is an exploratory parameter search, not an acceptance test.
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
