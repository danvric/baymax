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
PITCH_JOINTS = (
    "L_sh_pitch", "R_sh_pitch", "L_elbow", "R_elbow",
    "L_hip_pitch", "R_hip_pitch", "L_knee", "R_knee",
    "L_ankle", "R_ankle",
)
ROLL_JOINTS = ("L_sh_roll", "R_sh_roll", "L_hip_roll", "R_hip_roll")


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
                # The two sole inertials share a small +Y offset (0.06 m local),
                # giving the complete model a reproducible 1.4 mm forward CoM offset.
                self.assertAlmostEqual(float(com[1]), 0.0014, places=3)
                self.assertAlmostEqual(float(com[2]), 0.677, places=3)

    def test_positive_single_joint_motion_matches_frame_convention(self) -> None:
        # Positive pitch about +X moves a downward link toward +Y (forward).
        # Positive roll about +Y moves a downward link toward -X.
        pitch_cases = (
            ("L_sh_pitch", "L_el_g"),
            ("R_sh_pitch", "R_el_g"),
            ("L_elbow", "L_el_g"),
            ("R_elbow", "R_el_g"),
            ("L_hip_pitch", "L_foot_g"),
            ("R_hip_pitch", "R_foot_g"),
            ("L_knee", "L_foot_g"),
            ("R_knee", "R_foot_g"),
            ("L_ankle", "L_foot_g"),
            ("R_ankle", "R_foot_g"),
        )
        roll_cases = (
            ("L_sh_roll", "L_el_g"),
            ("R_sh_roll", "R_el_g"),
            ("L_hip_roll", "L_foot_g"),
            ("R_hip_roll", "R_foot_g"),
        )
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                for joint_name, geom_name in pitch_cases:
                    data = mujoco.MjData(model)
                    mujoco.mj_forward(model, data)
                    geom_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
                    joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                    baseline_y = float(data.geom_xpos[geom_id, 1])
                    data.qpos[int(model.jnt_qposadr[joint_id])] = 0.1
                    mujoco.mj_forward(model, data)
                    moved_y = float(data.geom_xpos[geom_id, 1])
                    self.assertGreater(
                        moved_y, baseline_y + 1e-5,
                        f"positive {joint_name} should move its distal link forward (+Y)",
                    )
                for joint_name, geom_name in roll_cases:
                    data = mujoco.MjData(model)
                    mujoco.mj_forward(model, data)
                    geom_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
                    joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                    baseline_x = float(data.geom_xpos[geom_id, 0])
                    data.qpos[int(model.jnt_qposadr[joint_id])] = 0.1
                    mujoco.mj_forward(model, data)
                    moved_x = float(data.geom_xpos[geom_id, 0])
                    self.assertLess(
                        moved_x, baseline_x - 1e-5,
                        f"positive {joint_name} should move its distal link toward -X",
                    )

    def test_neutral_stand_keyframe_places_both_sole_boxes_on_ground(self) -> None:
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                key_id = named_id(model, mujoco.mjtObj.mjOBJ_KEY, "neutral_stand")
                self.assertGreaterEqual(key_id, 0)
                data = mujoco.MjData(model)
                data.qpos[:] = model.key_qpos[key_id]
                mujoco.mj_forward(model, data)
                self.assertAlmostEqual(float(data.qpos[2]), 0.70, places=6)
                for side in ("L", "R"):
                    foot_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_g")
                    bottom_z = float(data.geom_xpos[foot_id, 2] - model.geom_size[foot_id, 2])
                    self.assertAlmostEqual(bottom_z, 0.0, places=3)

    def test_ankle_joint_rotates_foot_without_rotating_shin(self) -> None:
        model = self.load_model("torque")
        key_id = named_id(model, mujoco.mjtObj.mjOBJ_KEY, "neutral_stand")
        self.assertGreaterEqual(key_id, 0)
        data = mujoco.MjData(model)
        data.qpos[:] = model.key_qpos[key_id]
        mujoco.mj_forward(model, data)

        shin_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_shin_g")
        foot_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g")
        ankle_joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, "L_ankle")
        shin_pos_before = data.geom_xpos[shin_id].copy()
        shin_mat_before = data.geom_xmat[shin_id].copy()
        foot_mat_before = data.geom_xmat[foot_id].copy()

        ankle_qadr = int(model.jnt_qposadr[ankle_joint_id])
        data.qpos[ankle_qadr] += 0.10
        mujoco.mj_forward(model, data)

        self.assertTrue(all(
            abs(float(a - b)) < 1e-8
            for a, b in zip(data.geom_xpos[shin_id], shin_pos_before)
        ))
        self.assertTrue(all(
            abs(float(a - b)) < 1e-8
            for a, b in zip(data.geom_xmat[shin_id], shin_mat_before)
        ))
        foot_rotation_change = max(
            abs(float(a - b))
            for a, b in zip(data.geom_xmat[foot_id], foot_mat_before)
        )
        self.assertGreater(foot_rotation_change, 1e-4)

    def test_foot_inertial_center_matches_sole_collision_center(self) -> None:
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                ankle_body_id = named_id(model, mujoco.mjtObj.mjOBJ_BODY, "L_ankle")
                foot_geom_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g")
                inertial = model.body_ipos[ankle_body_id]
                geom_pos = model.geom_pos[foot_geom_id]
                self.assertAlmostEqual(float(model.body_mass[ankle_body_id]), 0.4, places=6)
                for axis in range(3):
                    self.assertAlmostEqual(float(inertial[axis]), float(geom_pos[axis]), places=6)

    def test_leg_kinematic_chain_matches_skeletal_dimension_baseline(self) -> None:
        # Nominal neutral geometry: hip pitch/roll axes co-located, thigh 0.30 m,
        # shin 0.30 m, ankle axis 0.12 m above the sole.
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)

                for side in ("L", "R"):
                    ids = {
                        name: named_id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_{name}")
                        for name in ("hip_pitch", "hip_roll", "knee", "ankle")
                    }
                    anchors = {
                        name: data.xanchor[joint_id]
                        for name, joint_id in ids.items()
                    }
                    distance = lambda a, b: math.sqrt(sum(
                        (float(anchors[a][axis]) - float(anchors[b][axis])) ** 2
                        for axis in range(3)
                    ))
                    self.assertAlmostEqual(distance("hip_pitch", "hip_roll"), 0.0, places=6)
                    self.assertAlmostEqual(distance("hip_roll", "knee"), 0.30, places=6)
                    self.assertAlmostEqual(distance("knee", "ankle"), 0.30, places=6)
                    self.assertAlmostEqual(float(anchors["ankle"][2]), 0.12, places=6)

    def test_pitch_and_roll_axes_match_documented_robot_frame(self) -> None:
        # Robot frame: +X left, +Y forward, +Z up. Pitch rotates about X;
        # lateral roll rotates about Y. Axes are expressed in local body frames,
        # which are aligned with the robot frame in the neutral configuration.
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                for joint_name in PITCH_JOINTS:
                    joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                    self.assertTrue(
                        all(
                            abs(float(a) - expected) < 1e-8
                            for a, expected in zip(model.jnt_axis[joint_id], (1, 0, 0))
                        ),
                        f"{joint_name} must rotate about +X (pitch)",
                    )
                for joint_name in ROLL_JOINTS:
                    joint_id = named_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                    self.assertTrue(
                        all(
                            abs(float(a) - expected) < 1e-8
                            for a, expected in zip(model.jnt_axis[joint_id], (0, 1, 0))
                        ),
                        f"{joint_name} must rotate about +Y (roll)",
                    )

    def test_neutral_pose_feet_touch_ground_without_shin_penetration(self) -> None:
        # Verify the default qpos geometry from world-space bounds. The floor is
        # z=0; each foot box should span [0, 0.10] m and each shin capsule should
        # start above the floor while overlapping the foot by 1 cm.
        for variant in MODEL_PATHS:
            with self.subTest(variant=variant):
                model = self.load_model(variant)
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)

                floor_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
                contact_pairs = {
                    frozenset((int(data.contact[i].geom1), int(data.contact[i].geom2)))
                    for i in range(data.ncon)
                }

                for side in ("L", "R"):
                    foot_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_g")
                    shin_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_shin_g")

                    foot_bottom = float(data.geom_xpos[foot_id, 2] - model.geom_size[foot_id, 2])
                    foot_top = float(data.geom_xpos[foot_id, 2] + model.geom_size[foot_id, 2])
                    shin_extent = float(model.geom_size[shin_id, 0] + model.geom_size[shin_id, 1])
                    shin_bottom = float(data.geom_xpos[shin_id, 2] - shin_extent)

                    self.assertAlmostEqual(foot_bottom, 0.0, places=6)
                    self.assertGreater(shin_bottom, 0.02)
                    self.assertLessEqual(shin_bottom, foot_top)
                    self.assertTrue(
                        any(
                            pair == frozenset((floor_id, foot_id))
                            for pair in contact_pairs
                        ),
                        f"{side} foot should contact the ground in the neutral pose",
                    )

                expected_contact_pairs = {
                    frozenset((floor_id, named_id(model, mujoco.mjtObj.mjOBJ_GEOM, "L_foot_g"))),
                    frozenset((floor_id, named_id(model, mujoco.mjtObj.mjOBJ_GEOM, "R_foot_g"))),
                }
                self.assertEqual(
                    contact_pairs,
                    expected_contact_pairs,
                    "neutral pose must contain only the two intended foot-floor contact pairs; "
                    "simplified body proxies must not self-collide",
                )

    def test_floor_and_both_feet_have_collision_geometries(self) -> None:
        model = self.load_model("torque")
        for geom_name in CONTACT_GEOMS:
            geom_id = named_id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
            self.assertGreaterEqual(geom_id, 0, geom_name)


if __name__ == "__main__":
    unittest.main()
