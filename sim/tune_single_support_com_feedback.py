"""Tune CoM position/velocity feedback for adverse one-foot support pushes."""
from __future__ import annotations

import math

try:
    from .single_support import simulate_single_support
except ImportError:
    from single_support import simulate_single_support


def run(force: tuple[float, float, float], gains: tuple[float, float, float, float]):
    pitch_gain, roll_gain, pitch_rate_gain, roll_rate_gain = gains
    return simulate_single_support(
        stance_side="L",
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
        com_pitch_gain_rad_m=pitch_gain,
        com_roll_gain_rad_m=roll_gain,
        com_pitch_rate_gain_rad_s_m=pitch_rate_gain,
        com_roll_rate_gain_rad_s_m=roll_rate_gain,
        com_pitch_sign=-1,
        com_roll_sign=1,
    )


def quality(result: object) -> float:
    return (
        (0.0 if result.recovered else 1000.0)
        + max(0.0, -result.minimum_com_support_margin_m) * 5000.0
        + max(0.0, result.root_drift_m - 0.04) * 1000.0
        + max(0.0, math.degrees(result.final_tilt_rad) - 5.0) * 10.0
        + result.swing_contact_steps * 2.0
        + result.saturation_steps * 10.0
    )


def main() -> int:
    cases = (
        ("lateral-adverse-130N", (-130.0, 0.0, 0.0)),
        ("backward-200N", (0.0, -200.0, 0.0)),
    )
    gain_grid = [
        (pitch, roll, pitch_rate, roll_rate)
        for pitch in (0.0, 2.5, 5.0)
        for roll in (0.0, 1.0, 2.0, 4.0)
        for pitch_rate in (0.0, 0.5)
        for roll_rate in (0.0, 0.5, 1.0)
    ]
    ranked = []
    for gains in gain_grid:
        results = [(label, run(force, gains)) for label, force in cases]
        score = sum(quality(result) for _, result in results)
        ranked.append((score, gains, results))
    ranked.sort(key=lambda item: item[0])
    print("=== CoM feedback gain sweep for 17-DOF single support ===")
    print(f"gain sets: {len(gain_grid)}; each tested against {len(cases)} 50-ms pelvis pushes")
    print("score pitchG rollG pitchRateG rollRateG lateralPass backwardPass")
    for score, gains, results in ranked[:15]:
        print(
            f"{score:8.2f} {gains[0]:7.2f} {gains[1]:6.2f} "
            f"{gains[2]:10.2f} {gains[3]:10.2f} "
            f"{int(results[0][1].recovered):11d} {int(results[1][1].recovered):13d}"
        )
    best = ranked[0]
    print(
        "best gains (pitch, roll, pitch-rate, roll-rate): "
        + ", ".join(f"{value:.2f}" for value in best[1])
    )
    for label, result in best[2]:
        print(
            f"{label}: pass={result.recovered}, min_margin={result.minimum_com_support_margin_m:.4f} m, "
            f"root_drift={result.root_drift_m:.4f} m, "
            f"final_tilt={math.degrees(result.final_tilt_rad):.3f} deg, "
            f"peak_tilt={math.degrees(result.peak_tilt_rad):.3f} deg, "
            f"swing_contacts={result.swing_contact_steps}, "
            f"stance_slip={result.stance_foot_slip_m:.4f} m"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
