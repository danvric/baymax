"""Sweep CoM position/velocity feedback gains under horizontal pelvis pushes."""
from __future__ import annotations

import math

from com_balance import simulate


def _score(result: object) -> tuple[float, bool]:
    final_tilt_deg = math.degrees(math.hypot(
        result.final_pitch_rad, result.final_roll_rad
    ))
    com_error = math.hypot(
        result.final_com_offset_x_m, result.final_com_offset_y_m
    )
    com_speed = math.hypot(
        result.final_com_velocity_x_m_s, result.final_com_velocity_y_m_s
    )
    score = (
        (0.0 if result.recovered else 1000.0)
        + final_tilt_deg
        + 80.0 * com_error
        + 20.0 * com_speed
        + 30.0 * result.root_drift_m
        + max(0.0, 0.68 - result.final_root_height_m) * 100.0
        + 100.0 * result.saturation_steps
    )
    return score, result.recovered


def _axis_sweep(axis: str) -> list[tuple[float, int, float, float, object]]:
    candidates = []
    gains = (0.0, 2.0, 5.0, 10.0, 20.0, 40.0)
    rate_gains = (0.0, 0.5, 1.5, 3.0)
    for sign in (-1, 1):
        for kp in gains:
            for kd in rate_gains:
                kwargs = {
                    "duration_s": 2.0,
                    "disturbance_force_x_n": 10.0 if axis == "x" else 0.0,
                    "disturbance_force_y_n": 10.0 if axis == "y" else 0.0,
                    "disturbance_start_s": 0.35,
                    "disturbance_duration_s": 0.05,
                    "com_pitch_sign": sign,
                    "com_roll_sign": sign,
                }
                if axis == "x":
                    kwargs["com_roll_gain_rad_m"] = kp
                    kwargs["com_roll_rate_gain_rad_s_m"] = kd
                else:
                    kwargs["com_pitch_gain_rad_m"] = kp
                    kwargs["com_pitch_rate_gain_rad_s_m"] = kd
                result = simulate(**kwargs)
                score, recovered = _score(result)
                candidates.append((score, sign, kp, kd, result))
    return sorted(candidates, key=lambda x: x[0])


def main() -> int:
    for axis, title in (("x", "lateral / roll"), ("y", "forward / pitch")):
        candidates = _axis_sweep(axis)
        print(f"=== CoM feedback sweep: {title} axis; 10 N for 50 ms ===")
        for score, sign, kp, kd, result in candidates[:8]:
            print(
                f"score={score:7.3f} sign={sign:+d} Kp_com={kp:5.1f} "
                f"Kd_com={kd:4.1f} recovered={result.recovered} "
                f"tilt={math.degrees(math.hypot(result.final_pitch_rad,result.final_roll_rad)):.2f}deg "
                f"CoM=({result.final_com_offset_x_m:.4f},{result.final_com_offset_y_m:.4f})m "
                f"v=({result.final_com_velocity_x_m_s:.3f},{result.final_com_velocity_y_m_s:.3f})m/s "
                f"drift={result.root_drift_m:.4f}m z={result.final_root_height_m:.4f}m"
            )
        best = candidates[0]
        print(
            f"best {axis}-axis candidate: sign={best[1]:+d}, "
            f"Kp={best[2]:.1f}, Kd={best[3]:.1f}, recovered={best[4].recovered}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
