"""Zero-disturbance torque-PD hold regression for the corrected model."""
import math
import unittest

from sim.torque_pd import simulate


class TorquePdHoldTests(unittest.TestCase):
    def test_torque_pd_holds_neutral_pose_with_both_feet_on_ground(self) -> None:
        result = simulate(duration_s=2.0)
        self.assertGreater(result.root_height_m, 0.68, msg=f"{result}")
        self.assertLess(result.horizontal_drift_m, 0.005, msg=f"{result}")
        self.assertLess(result.tilt_rad, math.radians(0.75), msg=f"{result}")
        self.assertLess(result.max_joint_angle_rad, math.radians(0.4), msg=f"{result}")
        self.assertTrue(result.left_foot_contact, msg=f"{result}")
        self.assertTrue(result.right_foot_contact, msg=f"{result}")


if __name__ == "__main__":
    unittest.main()
