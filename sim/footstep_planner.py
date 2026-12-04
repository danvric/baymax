"""Low-compute LIPM capture-point footstep planner.

This chooses a geometrically feasible opposite-foot landing point from the
linear inverted-pendulum divergent component of motion. It does not generate
swing trajectories, contact transitions, or a full walking controller.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass


GRAVITY_M_S2 = 9.81
FOOT_HALF_X_M = 0.17
FOOT_HALF_Y_M = 0.20


@dataclass(frozen=True)
class FootstepPlan:
    stance_side: str
    next_side: str
    omega_rad_s: float
    capture_x_m: float
    capture_y_m: float
    target_x_m: float
    target_y_m: float
    step_width_m: float
    step_length_m: float
    clipped_axes: tuple[str, ...]
    capture_point_inside_landing_foot: bool


def plan_capture_step(
    *,
    stance_side: str,
    stance_foot_x_m: float,
    stance_foot_y_m: float,
    com_x_m: float,
    com_y_m: float,
    com_velocity_x_m_s: float,
    com_velocity_y_m_s: float,
    com_height_m: float = 0.6601,
    min_step_width_m: float = 0.25,
    max_step_width_m: float = 0.50,
    max_forward_step_m: float = 0.40,
    max_backward_step_m: float = 0.10,
) -> FootstepPlan:
    """Plan one opposite-foot landing point, clipping to geometric limits.

    Frame: +X left, +Y forward, +Z up. A left stance foot places the next
    right foot to its right (-X); a right stance foot places the next left foot
    to its left (+X). Step length is measured along +Y.
    """
    if stance_side not in ("left", "right"):
        raise ValueError("stance_side must be 'left' or 'right'")
    values = {
        "stance_foot_x_m": stance_foot_x_m,
        "stance_foot_y_m": stance_foot_y_m,
        "com_x_m": com_x_m,
        "com_y_m": com_y_m,
        "com_velocity_x_m_s": com_velocity_x_m_s,
        "com_velocity_y_m_s": com_velocity_y_m_s,
        "com_height_m": com_height_m,
        "min_step_width_m": min_step_width_m,
        "max_step_width_m": max_step_width_m,
        "max_forward_step_m": max_forward_step_m,
        "max_backward_step_m": max_backward_step_m,
    }
    for name, value in values.items():
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if com_height_m <= 0:
        raise ValueError("com_height_m must be greater than zero")
    if min_step_width_m <= 0 or max_step_width_m < min_step_width_m:
        raise ValueError("step width bounds must be positive and ordered")
    if max_forward_step_m <= 0 or max_backward_step_m < 0:
        raise ValueError("step length bounds must be non-negative with positive forward range")

    omega = math.sqrt(GRAVITY_M_S2 / com_height_m)
    capture_x = com_x_m + com_velocity_x_m_s / omega
    capture_y = com_y_m + com_velocity_y_m_s / omega

    if stance_side == "left":
        next_side = "right"
        x_low = stance_foot_x_m - max_step_width_m
        x_high = stance_foot_x_m - min_step_width_m
    else:
        next_side = "left"
        x_low = stance_foot_x_m + min_step_width_m
        x_high = stance_foot_x_m + max_step_width_m

    y_low = stance_foot_y_m - max_backward_step_m
    y_high = stance_foot_y_m + max_forward_step_m

    target_x = min(x_high, max(x_low, capture_x))
    target_y = min(y_high, max(y_low, capture_y))
    clipped = []
    if not math.isclose(target_x, capture_x, abs_tol=1e-12):
        clipped.append("x")
    if not math.isclose(target_y, capture_y, abs_tol=1e-12):
        clipped.append("y")

    inside = (
        target_x - FOOT_HALF_X_M <= capture_x <= target_x + FOOT_HALF_X_M
        and target_y - FOOT_HALF_Y_M <= capture_y <= target_y + FOOT_HALF_Y_M
    )
    return FootstepPlan(
        stance_side=stance_side,
        next_side=next_side,
        omega_rad_s=omega,
        capture_x_m=capture_x,
        capture_y_m=capture_y,
        target_x_m=target_x,
        target_y_m=target_y,
        step_width_m=abs(target_x - stance_foot_x_m),
        step_length_m=target_y - stance_foot_y_m,
        clipped_axes=tuple(clipped),
        capture_point_inside_landing_foot=inside,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Plan one LIPM capture step from CoM position and velocity."
    )
    parser.add_argument("--stance-side", choices=("left", "right"), default="left")
    parser.add_argument("--com-x", type=float, default=-0.16, help="CoM X (m)")
    parser.add_argument("--com-y", type=float, default=0.10, help="CoM Y (m)")
    parser.add_argument("--com-vx", type=float, default=-0.10, help="CoM X velocity (m/s)")
    parser.add_argument("--com-vy", type=float, default=0.40, help="CoM Y velocity (m/s)")
    parser.add_argument("--height", type=float, default=0.6601)
    args = parser.parse_args()
    stance_x = 0.18 if args.stance_side == "left" else -0.18
    plan = plan_capture_step(
        stance_side=args.stance_side,
        stance_foot_x_m=stance_x,
        stance_foot_y_m=0.06,
        com_x_m=args.com_x,
        com_y_m=args.com_y,
        com_velocity_x_m_s=args.com_vx,
        com_velocity_y_m_s=args.com_vy,
        com_height_m=args.height,
    )
    print("=== LIPM capture-step planner (not a walking simulation) ===")
    print(f"stance / swing side: {plan.stance_side} / {plan.next_side}")
    print(f"omega: {plan.omega_rad_s:.3f} rad/s")
    print(f"capture point: ({plan.capture_x_m:.3f}, {plan.capture_y_m:.3f}) m")
    print(f"landing target: ({plan.target_x_m:.3f}, {plan.target_y_m:.3f}) m")
    print(f"step width / length: {plan.step_width_m:.3f} / {plan.step_length_m:.3f} m")
    print(f"clipped axes: {plan.clipped_axes or 'none'}")
    print(f"capture point inside landing foot: {plan.capture_point_inside_landing_foot}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
