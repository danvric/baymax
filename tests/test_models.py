"""Regression tests for the Baymax MuJoCo models."""
from __future__ import annotations

import math
import unittest
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
MODEL_PATHS = {
    "position": ROOT / "sim" / "baymax.xml",
    "torque": ROOT / "sim" / "baymax_torque.xml",
}
JOINT_NAMES = (
    "head_yaw",
    "L_sh_pitch", "L_sh_roll", "L_elbow",
    "R_sh_pitch", "R_sh_roll", "R_elbow",
    "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle",
    "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle",
)
CONTACT_GEOMS = ("floor", "L_foot_g", "R_foot_g")


def named_id(model: mujoco.MjModel, object_type: mujoco.mjtObj, name: str) -> int:
    return int(mujoco.mj_name2id(model, object_type, name))


class ModelRegressionTests(unittest.TestCase):
    def load_model(self, variant: str) -> mujoco.MjModel:
        path = MODEL_PATHS[variant]
        self.assertTrue(path.is_file(), f"Model file is missing: {path}")
        return mujoco.MjModel.from_xml_path(str(path))

    def test_both_model_variants_compile_from_repository_layout(self) -> None:
        # Loading the XML also verifies that the shared OBJ mesh path resolves.
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                self.assertEqual(model.nu, 15)
                self.assertEqual(model.njnt, 16)  # 15 hinges + floating root
                self.assertEqual(model.nq, 22)    # 15 hinges + free joint
                self.assertEqual(model.nv, 21)

    def test_joint_names_and_actuators_are_complete(self) -> None:
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                for joint_name in JOINT_NAMES:
                    joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                    self.assertGreaterEqual(joint_id, 0, joint_name)

                    actuator_name = f"{joint_name}_mj"
                    actuator_id = named_id(
                        model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name
                    )
                    self.assertGreaterEqual(actuator_id, 0, actuator_name)
                    self.assertEqual(
                        int(model.actuator_trnid[actuator_id, 0]),
                        joint_id,
                        f"Actuator is not connected to {joint_name}",
                    )

    def test_mass_and_nominal_center_of_mass_match_current_baseline(self) -> None:
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)

                self.assertAlmostEqual(float(model.body_mass.sum()), 34.2, places=3)
                com = data.subtree_com[1]
                self.assertTrue(all(math.isfinite(float(v)) for v in com))
                self.assertAlmostEqual(float(com[0]), 0.0, places=3)
                self.assertAlmostEqual(float(com[1]), 0.0, places=3)
                self.assertAlmostEqual(float(com[2]), 0.623, places=3)

    def test_floor_and_both_feet_have_collision_geometries(self) -> None:
        model = self.load_model("torque")
        for geom_name in CONTACT_GEOMS:
            geom_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
            self.assertGreaterEqual(geom_id, 0, geom_name)


if __name__ == "__main__":
    unittest.main()
