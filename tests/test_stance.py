"""Regression tests for the shared MuJoCo neutral-stance loader."""
from __future__ import annotations

import unittest
from pathlib import Path

import mujoco

from sim.stance import JOINT_NAMES, load_neutral_stand


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATHS = (
    ROOT / "sim" / "baymax.xml",
    ROOT / "sim" / "baymax_torque.xml",
)


class NeutralStanceLoaderTests(unittest.TestCase):
    def test_both_model_variants_load_the_same_neutral_keyframe(self) -> None:
        for path in MODEL_PATHS:
            with self.subTest(model=path.name):
                model = mujoco.MjModel.from_xml_path(str(path))
                data = mujoco.MjData(model)
                # Prove the loader resets non-neutral state as well.
                data.qpos[0] = 0.5
                data.qvel[:] = 0.2
                targets = load_neutral_stand(model, data)

                key_id = int(
                    mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "neutral_stand")
                )
                self.assertGreaterEqual(key_id, 0)
                self.assertEqual(len(targets), 15)
                self.assertEqual(tuple(targets), JOINT_NAMES)
                for actual, expected in zip(data.qpos, model.key_qpos[key_id]):
                    self.assertAlmostEqual(float(actual), float(expected), places=8)
                self.assertTrue(all(abs(float(v)) < 1e-12 for v in data.qvel))
                self.assertTrue(all(abs(float(v)) < 1e-12 for v in data.ctrl))
                self.assertAlmostEqual(targets["L_hip_pitch"], 0.259, places=6)
                self.assertAlmostEqual(targets["L_knee"], -0.518, places=6)
                self.assertAlmostEqual(targets["L_ankle"], 0.259, places=6)

    def test_missing_neutral_keyframe_is_reported(self) -> None:
        model = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><body name="b"><freejoint/><geom type="sphere" size="0.1"/></body></worldbody></mujoco>'
        )
        data = mujoco.MjData(model)
        with self.assertRaisesRegex(ValueError, "neutral_stand"):
            load_neutral_stand(model, data)


if __name__ == "__main__":
    unittest.main()
