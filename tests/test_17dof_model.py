"""Regression tests for the experimental 17-DOF ankle-roll model."""
from __future__ import annotations

import math
import unittest
from pathlib import Path

import mujoco

from sim.stance import load_neutral_stand


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "sim" / "baymax_torque_17dof.xml"
JOINTS_17 = (
    "head_yaw",
    "L_sh_pitch", "L_sh_roll", "L_elbow",
    "R_sh_pitch", "R_sh_roll", "R_elbow",
    "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle_roll", "L_ankle",
    "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle_roll", "R_ankle",
)


class Experimental17DOFModelTests(unittest.TestCase):
    def setUp(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)

    def test_model_adds_two_ankle_roll_actuators_without_changing_mass(self) -> None:
        self.assertEqual(self.model.nu, 17)
        self.assertEqual(self.model.njnt, 18)
        self.assertEqual(self.model.nq, 24)
        self.assertEqual(self.model.nv, 23)
        self.assertAlmostEqual(float(self.model.body_mass.sum()), 34.2, places=3)
        for name in JOINTS_17:
            joint_id = int(
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            )
            actuator_id = int(
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_mj")
            )
            self.assertGreaterEqual(joint_id, 0, name)
            self.assertGreaterEqual(actuator_id, 0, f"{name}_mj")
            self.assertEqual(int(self.model.actuator_trnid[actuator_id, 0]), joint_id)

    def test_neutral_keyframe_retains_both_flat_sole_contacts(self) -> None:
        targets = load_neutral_stand(self.model, self.data)
        self.assertEqual(len(targets), 15)
        floor_id = int(
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        )
        for side in ("L", "R"):
            foot_id = int(
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_g")
            )
            bottom_z = float(
                self.data.geom_xpos[foot_id, 2] - self.model.geom_size[foot_id, 2]
            )
            normal = self.data.geom_xmat[foot_id].reshape(3, 3)[:, 2]
            self.assertAlmostEqual(bottom_z, 0.0, places=3)
            self.assertLess(math.acos(max(-1.0, min(1.0, float(normal[2])))), math.radians(0.1))
            self.assertTrue(any(
                floor_id in (int(self.data.contact[i].geom1), int(self.data.contact[i].geom2))
                and foot_id in (int(self.data.contact[i].geom1), int(self.data.contact[i].geom2))
                for i in range(self.data.ncon)
            ))

    def test_positive_ankle_roll_rotates_sole_normal_laterally(self) -> None:
        load_neutral_stand(self.model, self.data)
        joint_id = int(
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "L_ankle_roll")
        )
        foot_id = int(
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g")
        )
        qpos_address = int(self.model.jnt_qposadr[joint_id])
        self.data.qpos[qpos_address] += 0.10
        mujoco.mj_forward(self.model, self.data)
        normal = self.data.geom_xmat[foot_id].reshape(3, 3)[:, 2]
        self.assertGreater(float(normal[0]), 0.05)


if __name__ == "__main__":
    unittest.main()
