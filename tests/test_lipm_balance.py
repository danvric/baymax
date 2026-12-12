"""Tests for the lightweight analytical LIPM sandbox."""
import unittest

from sim.lipm_balance import simulate


class LipmBalanceTests(unittest.TestCase):
    def test_small_initial_disturbance_is_recovered(self) -> None:
        result = simulate()
        self.assertTrue(result.recovered)
        self.assertFalse(result.diverged)
        self.assertLess(abs(result.final_position_m), 0.01)
        self.assertLess(abs(result.final_velocity_m_s), 0.02)

    def test_large_disturbance_is_flagged_after_support_saturation(self) -> None:
        result = simulate(initial_position_m=0.25)
        self.assertTrue(result.diverged)
        self.assertGreater(result.saturation_steps, 0)

    def test_invalid_com_height_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            simulate(com_height_m=0.0)


if __name__ == "__main__":
    unittest.main()
