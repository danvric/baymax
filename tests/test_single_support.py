"""Kinematic and support-polygon tests for the one-foot support setup."""
from __future__ import annotations

import unittest
from pathlib import Path

import mujoco

from sim.single_support import prepare_single_support_pose, simulate_single_support


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "sim" / "baymax_torque_17dof.xml"


class SingleSupportPreparationTests(unittest.TestCase):
    def setUp(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)

    def test_left_support_pose_places_com_inside_left_foot_and_lifts_right_foot(self) -> None:
        pose = prepare_single_support_pose(
            self.model, self.data, stance_side="L", lateral_shift_m=0.06
        )
        self.assertTrue(pose.stance_ik.position_reached, msg=f"{pose}")
        self.assertTrue(pose.stance_ik.flat_sole, msg=f"{pose}")
        self.assertTrue(pose.swing_ik.position_reached, msg=f"{pose}")
        self.assertTrue(pose.com_inside_support, msg=f"{pose}")
        self.assertGreater(pose.com_minimum_margin_m, 0.0, msg=f"{pose}")
        self.assertAlmostEqual(pose.stance_foot_bottom_m, 0.0, places=3)
        self.assertGreater(pose.swing_foot_bottom_m, 0.01)

    def test_right_support_pose_is_symmetric(self) -> None:
        pose = prepare_single_support_pose(
            self.model, self.data, stance_side="R", lateral_shift_m=0.06
        )
        self.assertTrue(pose.stance_ik.position_reached, msg=f"{pose}")
        self.assertTrue(pose.stance_ik.flat_sole, msg=f"{pose}")
        self.assertTrue(pose.swing_ik.position_reached, msg=f"{pose}")
        self.assertTrue(pose.com_inside_support, msg=f"{pose}")
        self.assertGreater(pose.com_minimum_margin_m, 0.0, msg=f"{pose}")
        self.assertAlmostEqual(pose.stance_foot_bottom_m, 0.0, places=3)
        self.assertGreater(pose.swing_foot_bottom_m, 0.01)


    def test_left_and_right_one_second_single_support_hold_without_push(self) -> None:
        for side in ("L", "R"):
            with self.subTest(stance_side=side):
                result = simulate_single_support(
                    stance_side=side,
                    lateral_shift_m=0.155,
                    swing_clearance_m=0.10,
                    duration_s=1.0,
                    kp_nm_rad=600.0,
                    kd_nm_s_rad=8.0,
                    attitude_kp_nm_rad=1000.0,
                    attitude_kd_nm_s_rad=24.0,
                    gravity_compensation=False,
                    settling_duration_s=0.05,
                )
                self.assertTrue(result.recovered, msg=f"{result}")
                self.assertEqual(result.stance_contact_steps, 200)
                self.assertEqual(result.swing_contact_steps, 0)
                self.assertLess(result.stance_foot_slip_m, 0.01)
                self.assertLess(result.final_tilt_rad, 0.0872664626)


    def test_bilateral_single_support_recovers_from_adverse_130n_lateral_push(self) -> None:
        for side, force_x in (("L", -130.0), ("R", 130.0)):
            with self.subTest(stance_side=side):
                result = simulate_single_support(
                    stance_side=side,
                    duration_s=1.5,
                    disturbance_force_xyz_n=(force_x, 0.0, 0.0),
                    disturbance_start_s=0.35,
                    disturbance_duration_s=0.05,
                    com_roll_gain_rad_m=2.0,
                    com_pitch_rate_gain_rad_s_m=0.5,
                )
                self.assertTrue(result.recovered, msg=f"{result}")
                self.assertEqual(result.disturbance_applied_steps, 10)
                self.assertEqual(result.stance_contact_steps, 300)
                self.assertEqual(result.swing_contact_steps, 0)
                self.assertGreater(result.minimum_com_support_margin_m, 0.0)

    def test_bilateral_single_support_recovers_from_200n_backward_push(self) -> None:
        for side in ("L", "R"):
            with self.subTest(stance_side=side):
                result = simulate_single_support(
                    stance_side=side,
                    duration_s=1.5,
                    disturbance_force_xyz_n=(0.0, -200.0, 0.0),
                    disturbance_start_s=0.35,
                    disturbance_duration_s=0.05,
                    com_roll_gain_rad_m=2.0,
                    com_pitch_rate_gain_rad_s_m=0.5,
                )
                self.assertTrue(result.recovered, msg=f"{result}")
                self.assertEqual(result.disturbance_applied_steps, 10)
                self.assertEqual(result.stance_contact_steps, 300)
                self.assertEqual(result.swing_contact_steps, 0)
                self.assertGreater(result.minimum_com_support_margin_m, 0.0)



if __name__ == "__main__":
    unittest.main()
