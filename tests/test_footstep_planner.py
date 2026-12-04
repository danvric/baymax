"""Regression tests for the LIPM capture-step planner."""
import unittest

from sim.footstep_planner import plan_capture_step


class FootstepPlannerTests(unittest.TestCase):
    def test_left_stance_places_next_foot_to_the_right(self) -> None:
        plan = plan_capture_step(
            stance_side="left",
            stance_foot_x_m=0.18,
            stance_foot_y_m=0.06,
            com_x_m=-0.16,
            com_y_m=0.10,
            com_velocity_x_m_s=-0.10,
            com_velocity_y_m_s=0.40,
        )
        self.assertEqual(plan.next_side, "right")
        self.assertGreaterEqual(plan.step_width_m, 0.25)
        self.assertLessEqual(plan.step_width_m, 0.50)
        self.assertLessEqual(plan.step_length_m, 0.40)
        self.assertGreaterEqual(plan.step_length_m, -0.10)

    def test_right_stance_places_next_foot_to_the_left(self) -> None:
        plan = plan_capture_step(
            stance_side="right",
            stance_foot_x_m=-0.18,
            stance_foot_y_m=0.06,
            com_x_m=0.16,
            com_y_m=0.0,
            com_velocity_x_m=0.10,
            com_velocity_y_m_s=0.0,
        )
        self.assertEqual(plan.next_side, "left")
        self.assertGreater(plan.target_x_m, plan.stance_foot_x_m if hasattr(plan, "stance_foot_x_m") else -0.18)

    def test_capture_point_is_clipped_to_step_limits(self) -> None:
        plan = plan_capture_step(
            stance_side="left",
            stance_foot_x_m=0.18,
            stance_foot_y_m=0.06,
            com_x_m=-1.0,
            com_y_m=1.0,
            com_velocity_x_m_s=-3.0,
            com_velocity_y_m_s=3.0,
        )
        self.assertIn("x", plan.clipped_axes)
        self.assertIn("y", plan.clipped_axes)
        self.assertFalse(plan.capture_point_inside_landing_foot)
        self.assertAlmostEqual(plan.step_width_m, 0.50)
        self.assertAlmostEqual(plan.step_length_m, 0.40)

    def test_invalid_stance_side_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            plan_capture_step(
                stance_side="double",
                stance_foot_x_m=0.0,
                stance_foot_y_m=0.0,
                com_x_m=0.0,
                com_y_m=0.0,
                com_velocity_x_m_s=0.0,
                com_velocity_y_m_s=0.0,
            )

    def test_invalid_height_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            plan_capture_step(
                stance_side="left",
                stance_foot_x_m=0.18,
                stance_foot_y_m=0.06,
                com_x_m=0.0,
                com_y_m=0.0,
                com_velocity_x_m_s=0.0,
                com_velocity_y_m_s=0.0,
                com_height_m=0.0,
            )


if __name__ == "__main__":
    unittest.main()
