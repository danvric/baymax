"""Regression tests for the first low-compute torque attitude recovery baseline."""
import math
import unittest

from sim.torque_balance import simulate


class TorqueBalanceTests(unittest.TestCase):
    def run_case(self, x_nm: float, y_nm: float):
        return simulate(
            duration_s=2.0,
            pitch_kp_nm_rad=400.0,
            pitch_kd_nm_s_rad=24.0,
            roll_kp_nm_rad=400.0,
            roll_kd_nm_s_rad=24.0,
            disturbance_torque_x_nm=x_nm,
            disturbance_torque_y_nm=y_nm,
            disturbance_start_s=0.35,
            disturbance_duration_s=0.05,
            pitch_sign=1,
            roll_sign=1,
        )

    def assert_recovered(self, result) -> None:
        self.assertTrue(result.recovered, msg=f"{result}")
        self.assertLess(
            math.hypot(result.final_pitch_rad, result.final_roll_rad),
            math.radians(3.0),
            msg=f"{result}",
        )
        self.assertLess(result.horizontal_drift_m, 0.05, msg=f"{result}")
        self.assertGreater(result.final_root_height_m, 0.68, msg=f"{result}")
        self.assertTrue(result.left_foot_contact, msg=f"{result}")
        self.assertTrue(result.right_foot_contact, msg=f"{result}")
        self.assertEqual(result.saturation_steps, 0, msg=f"{result}")

    def test_pitch_axis_small_disturbance_is_recovered(self) -> None:
        self.assert_recovered(self.run_case(0.25, 0.0))

    def test_roll_axis_small_disturbance_is_recovered(self) -> None:
        self.assert_recovered(self.run_case(0.0, 0.25))

    def test_combined_small_disturbance_is_recovered(self) -> None:
        self.assert_recovered(self.run_case(0.25, 0.25))

    def test_combined_medium_disturbance_is_recovered(self) -> None:
        self.assert_recovered(self.run_case(0.75, 0.75))

if __name__ == "__main__":
    unittest.main()
