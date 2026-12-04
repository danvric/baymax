"""Kinematic and support-polygon tests for the one-foot support setup."""
from __future__ import annotations

import unittest
from pathlib import Path

import mujoco

from sim.single_support import prepare_single_support_pose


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


if __name__ == "__main__":
    unittest.main()
