"""Tests for the 2D analytical LIPM sandbox and XML-derived support regions."""
import unittest

from sim.lipm_balance_2d import simulate, support_region


class LipmBalance2DTests(unittest.TestCase):
    def test_double_support_bounds_match_both_foot_boxes(self) -> None:
        region = support_region("double")
        self.assertAlmostEqual(region.x_min_m, -0.40)
        self.assertAlmostEqual(region.x_max_m, 0.40)
        self.assertAlmostEqual(region.y_min_m, -0.14)
        self.assertAlmostEqual(region.y_max_m, 0.26)

    def test_single_support_uses_one_foot_box(self) -> None:
        left = support_region("left")
        right = support_region("right")
        self.assertAlmostEqual(left.x_min_m, -0.04)
        self.assertAlmostEqual(left.x_max_m, 0.40)
        self.assertAlmostEqual(right.x_min_m, -0.40)
        self.assertAlmostEqual(right.x_max_m, 0.04)
        self.assertAlmostEqual(left.reference_x_m, 0.18)
        self.assertAlmostEqual(right.reference_x_m, -0.18)

    def test_small_double_support_disturbance_is_recovered_in_both_axes(self) -> None:
        result = simulate()
        self.assertTrue(result.recovered)
        self.assertFalse(result.diverged)
        self.assertLess(abs(result.final_com_offset_x_m), 0.01)
        self.assertLess(abs(result.final_com_offset_y_m), 0.01)
        self.assertLess(abs(result.final_velocity_x_m_s), 0.02)
        self.assertLess(abs(result.final_velocity_y_m_s), 0.02)

    def test_small_single_support_disturbance_is_recovered(self) -> None:
        result = simulate(support_phase="left", initial_offset_x_m=0.08)
        self.assertTrue(result.recovered)
        self.assertFalse(result.diverged)

    def test_large_single_support_disturbance_is_flagged_after_saturation(self) -> None:
        result = simulate(support_phase="left", initial_offset_x_m=0.25)
        self.assertTrue(result.diverged)
        self.assertGreater(result.saturation_steps, 0)

    def test_invalid_support_phase_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            support_region("flight")

    def test_invalid_com_height_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            simulate(com_height_m=0.0)


if __name__ == "__main__":
    unittest.main()
