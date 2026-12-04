"""MuJoCo zero-disturbance neutral-pose contact regression."""
import math
import unittest

from sim.neutral_stance import simulate


class NeutralStanceTests(unittest.TestCase):
    def test_position_model_holds_neutral_pose_with_both_feet_on_ground(self) -> None:
        result = simulate(duration_s=2.0)
        self.assertGreater(result.root_height_m, 0.70, msg=f'neutral simulation result: {result}')
        self.assertLess(result.horizontal_drift_m, 0.02, msg=f'neutral simulation result: {result}')
        self.assertLess(result.tilt_rad, math.radians(2.5), msg=f'neutral simulation result: {result}')
        self.assertLess(result.max_joint_angle_rad, math.radians(1.6), msg=f'neutral simulation result: {result}')
        self.assertTrue(result.left_foot_contact, msg=f'neutral simulation result: {result}')
        self.assertTrue(result.right_foot_contact, msg=f'neutral simulation result: {result}')


if __name__ == "__main__":
    unittest.main()
