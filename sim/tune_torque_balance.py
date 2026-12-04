"""Low-compute sweep of hip-pitch attitude-loop gains after a small impulse."""
from __future__ import annotations

import math

from torque_balance import simulate


def _score(result: object) -> tuple[float, float, float]:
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
    return score, final_tilt_deg, peak_tilt_deg


def main() -> int:
    gains = []
    kp_values = (20.0, 50.0, 100.0, 200.0, 400.0)
    kd_values = (2.0, 6.0, 12.0, 24.0)

    # Pitch-only impulse: tune the X-axis hip-pitch loop.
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
                score, final_tilt, peak_tilt = _score(result)
                gains.append(("pitch", score, sign, kp, kd, result, final_tilt, peak_tilt))

    gains.sort(key=lambda item: item[1])
    print("=== Pitch-loop sweep (0.25 Nm X-axis impulse) ===")
    for mode, score, sign, kp, kd, result, final_tilt, peak_tilt in gains[:8]:
        print(
            f"score={score:7.3f} sign={sign:+d} kp={kp:6.1f} kd={kd:5.1f} "
            f"final_tilt={final_tilt:6.2f}deg peak_tilt={peak_tilt:6.2f}deg "
            f"drift={result.horizontal_drift_m:.4f}m "
            f"root_z={result.final_root_height_m:.4f}m"
        )
    best_pitch = gains[0]
    print(
        "best pitch candidate:",
        f"sign={best_pitch[2]:+d}, kp={best_pitch[3]:.1f}, kd={best_pitch[4]:.1f}, "
        f"recovered={best_pitch[5].recovered}"
    )

    # Roll-only impulse: keep pitch at the selected gain while tuning Y-axis roll.
    roll_candidates = []
    for sign in (-1, 1):
        for kp in kp_values:
            for kd in kd_values:
                result = simulate(
                    duration_s=1.5,
                    pitch_kp_nm_rad=best_pitch[3],
                    pitch_kd_nm_s_rad=best_pitch[4],
                    roll_kp_nm_rad=kp,
                    roll_kd_nm_s_rad=kd,
                    disturbance_torque_x_nm=0.0,
                    disturbance_torque_y_nm=0.25,
                    disturbance_start_s=0.35,
                    disturbance_duration_s=0.05,
                    pitch_sign=best_pitch[2],
                    roll_sign=sign,
                )
                score, final_tilt, peak_tilt = _score(result)
                roll_candidates.append((score, sign, kp, kd, result, final_tilt, peak_tilt))
    roll_candidates.sort(key=lambda item: item[0])
    print("\n=== Roll-loop sweep (0.25 Nm Y-axis impulse) ===")
    for score, sign, kp, kd, result, final_tilt, peak_tilt in roll_candidates[:8]:
        print(
            f"score={score:7.3f} sign={sign:+d} kp={kp:6.1f} kd={kd:5.1f} "
            f"final_tilt={final_tilt:6.2f}deg peak_tilt={peak_tilt:6.2f}deg "
            f"drift={result.horizontal_drift_m:.4f}m "
            f"root_z={result.final_root_height_m:.4f}m"
        )
    best_roll = roll_candidates[0]
    print(
        "best roll candidate:",
        f"sign={best_roll[1]:+d}, kp={best_roll[2]:.1f}, kd={best_roll[3]:.1f}, "
        f"recovered={best_roll[4].recovered}"
    )

    # Combined small impulse using best independently tuned axis gains.
    combined = simulate(
        duration_s=2.0,
        pitch_kp_nm_rad=best_pitch[3],
        pitch_kd_nm_s_rad=best_pitch[4],
        roll_kp_nm_rad=best_roll[2],
        roll_kd_nm_s_rad=best_roll[3],
        disturbance_torque_x_nm=0.25,
        disturbance_torque_y_nm=0.25,
        disturbance_start_s=0.35,
        disturbance_duration_s=0.05,
        pitch_sign=best_pitch[2],
        roll_sign=best_roll[1],
    )
    score, final_tilt, peak_tilt = _score(combined)
    print("\n=== Combined X/Y impulse using independently tuned gains ===")
    print(
        f"final_tilt={final_tilt:.2f}deg peak_tilt={peak_tilt:.2f}deg "
        f"drift={combined.horizontal_drift_m:.4f}m "
        f"root_z={combined.final_root_height_m:.4f}m "
        f"recovered={combined.recovered}"
    )

    print("\\n=== Combined disturbance magnitude sweep ===")
    for magnitude in (0.25, 0.5, 0.75, 1.0):
        result = simulate(
            duration_s=2.0,
            pitch_kp_nm_rad=best_pitch[3],
            pitch_kd_nm_s_rad=best_pitch[4],
            roll_kp_nm_rad=best_roll[2],
            roll_kd_nm_s_rad=best_roll[3],
            disturbance_torque_x_nm=magnitude,
            disturbance_torque_y_nm=magnitude,
            disturbance_start_s=0.35,
            disturbance_duration_s=0.05,
            pitch_sign=best_pitch[2],
            roll_sign=best_roll[1],
        )
        final_deg = math.degrees(math.hypot(result.final_pitch_rad, result.final_roll_rad))
        peak_deg = math.degrees(result.peak_tilt_rad)
        print(
            f"impulse={magnitude:.2f}Nm/axis final_tilt={final_deg:.2f}deg "
            f"peak_tilt={peak_deg:.2f}deg drift={result.horizontal_drift_m:.4f}m "
            f"root_z={result.final_root_height_m:.4f}m recovered={result.recovered}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
