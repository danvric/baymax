"""Regression tests for four-joint leg inverse kinematics."""
from __future__ import annotations

import math
import unittest
from pathlib import Path

import mujoco

from sim.leg_ik import solve_leg_ik
from sim.stance import load_neutral_stand


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "sim" / "baymax_torque.xml"


class LegIKTests(unittest.TestCase):
    def setUp(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)
        load_neutral_stand(self.model, self.data)

    def foot_center(self, side: str) -> tuple[float, float, float]:
        geom_id = int(
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_g")
        )
        return tuple(float(v) for v in self.data.geom_xpos[geom_id])

    def test_neutral_target_round_trips_without_joint_motion(self) -> None:
        target = self.foot_center("L")
        result = solve_leg_ik(
            self.model, self.data, side="L", target_xyz_m=target
        )
        self.assertTrue(result.position_reached, msg=f"{result}")
        self.assertTrue(result.sagittal_foot_level, msg=f"{result}")
        self.assertTrue(result.flat_sole, msg=f"{result}")
        self.assertLess(result.position_error_m, 1e-6)

    def test_forward_swing_target_is_reached_with_sagittal_sole_level(self) -> None:
        current = self.foot_center("L")
        target = (current[0], current[1] + 0.04, current[2] + 0.03)
        result = solve_leg_ik(
            self.model, self.data, side="L", target_xyz_m=target
        )
        self.assertTrue(result.position_reached, msg=f"{result}")
        self.assertTrue(result.sagittal_foot_level, msg=f"{result}")
        self.assertLess(result.position_error_m, 5e-4)

    def test_lateral_target_reports_missing_ankle_roll_as_sole_tilt(self) -> None:
        current = self.foot_center("L")
        target = (current[0] - 0.03, current[1], current[2])
        result = solve_leg_ik(
            self.model, self.data, side="L", target_xyz_m=target
        )
        self.assertTrue(result.position_reached, msg=f"{result}")
        self.assertTrue(result.sagittal_foot_level, msg=f"{result}")
        self.assertFalse(
            result.flat_sole,
            msg="lateral movement should expose the missing ankle-roll capability",
        )
        self.assertGreater(result.lateral_normal_error, 0.02)

    def test_17dof_ankle_roll_keeps_sole_flat_during_lateral_foot_shift(self) -> None:
        model_17dof = mujoco.MjModel.from_xml_path(
            str(ROOT / "sim" / "baymax_torque_17dof.xml")
        )
        data_17dof = mujoco.MjData(model_17dof)
        load_neutral_stand(model_17dof, data_17dof)
        foot_id = int(
            mujoco.mj_name2id(model_17dof, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g")
        )
        current = tuple(float(v) for v in data_17dof.geom_xpos[foot_id])
        target = (current[0] - 0.03, current[1], current[2])
        result = solve_leg_ik(
            model_17dof, data_17dof, side="L", target_xyz_m=target
        )
        self.assertTrue(result.has_ankle_roll, msg=f"{result}")
        self.assertTrue(result.position_reached, msg=f"{result}")
        self.assertTrue(result.sagittal_foot_level, msg=f"{result}")
        self.assertTrue(result.flat_sole, msg=f"{result}")
        self.assertLess(result.lateral_normal_error, math.sin(math.radians(2.0)))


if __name__ == "__main__":
    unittest.main()
