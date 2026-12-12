from __future__ import annotations

import pytest

from sim.perturbation_sweep import run


@pytest.mark.parametrize("mode", ["position", "torque"])
@pytest.mark.parametrize(
    ("roll_deg", "pitch_deg", "omega"),
    [
        (3.0, 3.0, (0.10, 0.10, 0.0)),
        (-3.0, -3.0, (-0.10, -0.10, 0.0)),
        (3.0, -3.0, (0.10, -0.10, 0.0)),
        (-3.0, 3.0, (-0.10, 0.10, 0.0)),
    ],
)
def test_standing_feedback_recovers_small_pose_and_rate_disturbances(
    mode: str,
    roll_deg: float,
    pitch_deg: float,
    omega: tuple[float, float, float],
) -> None:
    result = run(
        mode,
        sign_pitch=1,
        sign_roll=1,
        perturb_roll_deg=roll_deg,
        perturb_pitch_deg=pitch_deg,
        initial_omega=omega,
    )
    assert result.success, (
        f"{mode} failed to recover: final roll={result.final_roll:.2f} deg, "
        f"pitch={result.final_pitch:.2f} deg, peak roll={result.peak_roll:.2f} deg, "
        f"peak pitch={result.peak_pitch:.2f} deg, min CoM z={result.min_com_z:.3f} m"
    )
