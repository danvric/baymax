"""CoM-aware torque controller regression under small horizontal forces."""
import math
import unittest

from sim.com_balance import simulate


class CoMBalanceTests(unittest.TestCase):
    def run_case(self, force_x_n: float, force_y_n: float):
        return simulate(
            duration_s=2.0,
            com_pitch_gain_rad_m=5.0,
            com_pitch_rate_gain_rad_s_m=0.0,
            com_roll_gain_rad_m=2.0,
            com_roll_rate_gain_rad_s_m=0.5,
            com_pitch_sign=-1,
            com_roll_sign=1,
            disturbance_force_x_n=force_x_n,
            disturbance_force_y_n=force_y_n,
            disturbance_start_s=0.35,
            disturbance_duration_s=0.05,
            force_at_system_com=True,
        )

    def assert_recovered(self, result) -> None:
        self.assertTrue(result.recovered, msg=f"{result}")
        self.assertLess(
            math.hypot(result.final_pitch_rad, result.final_roll_rad),
            math.radians(3.0),
            msg=f"{result}",
        )
        self.assertLess(result.root_drift_m, 0.05, msg=f"{result}")
        self.assertLess(
            math.hypot(result.final_com_offset_x_m, result.final_com_offset_y_m),
            0.05,
            msg=f"{result}",
        )
        self.assertLess(
            math.hypot(
                result.final_com_velocity_x_m_s,
                result.final_com_velocity_y_m_s,
            ),
            0.08,
            msg=f"{result}",
        )
        self.assertTrue(result.left_foot_contact, msg=f"{result}")
        self.assertTrue(result.right_foot_contact, msg=f"{result}")
        self.assertEqual(result.saturation_steps, 0, msg=f"{result}")

    def test_medium_forward_com_push_is_recovered(self) -> None:
        self.assert_recovered(self.run_case(0.0, 5.0))

    def test_medium_combined_com_push_is_recovered(self) -> None:
        self.assert_recovered(self.run_case(7.5, 7.5))

    def test_small_pelvis_body_push_is_recovered(self) -> None:
        result = simulate(
            duration_s=2.0,
            com_pitch_gain_rad_m=5.0,
            com_pitch_rate_gain_rad_s_m=0.0,
            com_roll_gain_rad_m=2.0,
            com_roll_rate_gain_rad_s_m=0.5,
            com_pitch_sign=-1,
            com_roll_sign=1,
            disturbance_force_y_n=2.5,
            disturbance_start_s=0.35,
            disturbance_duration_s=0.05,
            force_at_system_com=False,
        )
        self.assert_recovered(result)


if __name__ == "__main__":
    unittest.main()
