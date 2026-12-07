"""Sweep CoM feedback gains under whole-system-CoM horizontal pushes.

The external force is applied at the current whole-robot CoM using mj_applyFT,
so this experiment isolates translational disturbance from an added moment
about the whole-system CoM. The gains remain exploratory.
"""
from __future__ import annotations

import math

from com_balance import simulate


def _score(result: object) -> float:
    tilt = math.degrees(math.hypot(
        result.final_pitch_rad, result.final_roll_rad
    ))
    com_error = math.hypot(
        result.final_com_offset_x_m, result.final_com_offset_y_m
    )
    com_speed = math.hypot(
        result.final_com_velocity_x_m_s, result.final_com_velocity_y_m_s
    )
    return (
        (0.0 if result.recovered else 1000.0)
        + tilt
        + 80.0 * com_error
        + 20.0 * com_speed
        + 30.0 * result.root_drift_m
        + max(0.0, 0.68 - result.final_root_height_m) * 100.0
        + 100.0 * result.saturation_steps
    )


def _axis_sweep(axis: str) -> list[tuple[float, int, float, float, object]]:
    candidates = []
    position_gains = (0.0, 2.0, 5.0, 10.0, 20.0, 40.0)
    rate_gains = (0.0, 0.5, 1.5, 3.0)
    for sign in (-1, 1):
        for kp in position_gains:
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
                candidates.append((_score(result), sign, kp, kd, result))
    return sorted(candidates, key=lambda x: x[0])


def _print_result(label: str, force_x: float, force_y: float, result: object) -> None:
    print(
        f"{label}: force=({force_x:.1f},{force_y:.1f})N "
        f"recovered={result.recovered} "
        f"pitch/roll=({math.degrees(result.final_pitch_rad):.2f},"
        f"{math.degrees(result.final_roll_rad):.2f})deg "
        f"CoM=({result.final_com_offset_x_m:.5f},"
        f"{result.final_com_offset_y_m:.5f})m "
        f"v=({result.final_com_velocity_x_m_s:.4f},"
        f"{result.final_com_velocity_y_m_s:.4f})m/s "
        f"root_drift={result.root_drift_m:.4f}m "
        f"root_z={result.final_root_height_m:.4f}m "
        f"saturation={result.saturation_steps}"
    )


def main() -> int:
    best_by_axis = {}
    for axis, title in (("x", "lateral / roll"), ("y", "forward / pitch")):
        candidates = _axis_sweep(axis)
        print(f"=== CoM feedback sweep: {title} axis; 10 N for 50 ms ===")
        for score, sign, kp, kd, result in candidates[:8]:
            print(
                f"score={score:7.3f} sign={sign:+d} Kp_com={kp:5.1f} "
                f"Kd_com={kd:4.1f} recovered={result.recovered} "
                f"pitch/roll=({math.degrees(result.final_pitch_rad):.2f},"
                f"{math.degrees(result.final_roll_rad):.2f})deg "
                f"CoM=({result.final_com_offset_x_m:.5f},"
                f"{result.final_com_offset_y_m:.5f})m "
                f"v=({result.final_com_velocity_x_m_s:.4f},"
                f"{result.final_com_velocity_y_m_s:.4f})m/s "
                f"drift={result.root_drift_m:.4f}m "
                f"z={result.final_root_height_m:.4f}m"
            )
        best_by_axis[axis] = candidates[0]
        best = candidates[0]
        print(
            f"best {axis}-axis candidate: sign={best[1]:+d}, "
            f"Kp={best[2]:.1f}, Kd={best[3]:.1f}, recovered={best[4].recovered}"
        )

    best_roll = best_by_axis["x"]
    best_pitch = best_by_axis["y"]
    print("\n=== Combined horizontal force sweep with independently tuned gains ===")
    for magnitude in (2.5, 5.0, 7.5, 10.0):
        result = simulate(
            duration_s=2.0,
            com_roll_gain_rad_m=best_roll[2],
            com_roll_rate_gain_rad_s_m=best_roll[3],
            com_pitch_gain_rad_m=best_pitch[2],
            com_pitch_rate_gain_rad_s_m=best_pitch[3],
            com_roll_sign=best_roll[1],
            com_pitch_sign=best_pitch[1],
            disturbance_force_x_n=magnitude,
            disturbance_force_y_n=magnitude,
            disturbance_start_s=0.35,
            disturbance_duration_s=0.05,
            force_at_system_com=True,
        )
        _print_result("combined", magnitude, magnitude, result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
