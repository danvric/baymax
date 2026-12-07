"""Regression tests for the quintic swing-foot trajectory generator."""
import math
import unittest

from sim.swing_trajectory import sample_swing


class SwingTrajectoryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.start = (0.0, 0.0, 0.0)
        self.target = (0.20, 0.30, 0.0)

    def test_start_and_end_positions_match_exactly(self) -> None:
        start = sample_swing(
            start_xyz_m=self.start, target_xyz_m=self.target, phase=0.0
        )
        end = sample_swing(
            start_xyz_m=self.start, target_xyz_m=self.target, phase=1.0
        )
        self.assertAlmostEqual(start.x_m, 0.0)
        self.assertAlmostEqual(start.y_m, 0.0)
        self.assertAlmostEqual(start.z_m, 0.0)
        self.assertAlmostEqual(end.x_m, 0.20)
        self.assertAlmostEqual(end.y_m, 0.30)
        self.assertAlmostEqual(end.z_m, 0.0)

    def test_endpoint_velocity_and_acceleration_are_zero(self) -> None:
        for phase in (0.0, 1.0):
            sample = sample_swing(
                start_xyz_m=self.start, target_xyz_m=self.target, phase=phase
            )
            for field in (
                "vx_m_s", "vy_m_s", "vz_m_s",
                "ax_m_s2", "ay_m_s2", "az_m_s2",
            ):
                self.assertAlmostEqual(getattr(sample, field), 0.0, places=8)

    def test_mid_swing_reaches_requested_clearance(self) -> None:
        clearance = 0.09
        sample = sample_swing(
            start_xyz_m=self.start,
            target_xyz_m=self.target,
            phase=0.5,
            clearance_m=clearance,
        )
        self.assertAlmostEqual(sample.z_m, clearance, places=8)
        self.assertAlmostEqual(sample.vz_m_s, 0.0, places=8)
        self.assertAlmostEqual(sample.az_m_s2, 0.0, places=8)

    def test_horizontal_path_is_monotonic_for_forward_target(self) -> None:
        samples = [
            sample_swing(
                start_xyz_m=self.start,
                target_xyz_m=self.target,
                phase=p,
            )
            for p in (0.0, 0.25, 0.5, 0.75, 1.0)
        ]
        self.assertEqual(
            [x.y_m for x in samples],
            sorted(x.y_m for x in samples),
        )

    def test_invalid_phase_duration_and_clearance_are_rejected(self) -> None:
        with self.assertRaises(ValueError):
            sample_swing(start_xyz_m=self.start, target_xyz_m=self.target, phase=1.1)
        with self.assertRaises(ValueError):
            sample_swing(
                start_xyz_m=self.start,
                target_xyz_m=self.target,
                phase=0.5,
                duration_s=0.0,
            )
        with self.assertRaises(ValueError):
            sample_swing(
                start_xyz_m=self.start,
                target_xyz_m=self.target,
                phase=0.5,
                clearance_m=-0.01,
            )


if __name__ == "__main__":
    unittest.main()
