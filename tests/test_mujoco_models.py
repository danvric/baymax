from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco", reason="Install requirements.txt to run MuJoCo model tests")
ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "sim"


@pytest.mark.parametrize("filename", ["baymax.xml", "baymax_torque.xml"])
def test_model_compiles_and_has_expected_topology(filename: str) -> None:
    model = mujoco.MjModel.from_xml_path(str(SIM / filename))
    assert (model.nq, model.nv, model.njnt, model.nu) == (22, 21, 16, 15)
    assert model.body_mass.sum() == pytest.approx(34.2, abs=1e-6)
    assert np.isfinite(model.body_inertia).all()
    assert np.all(model.body_mass[1:] > 0)

    expected_hinges = {
        "head_yaw",
        "L_sh_pitch", "L_sh_roll", "L_elbow",
        "R_sh_pitch", "R_sh_roll", "R_elbow",
        "L_hip_pitch", "L_hip_roll", "L_knee", "L_ankle",
        "R_hip_pitch", "R_hip_roll", "R_knee", "R_ankle",
    }
    actual_hinges = {
        model.joint(i).name
        for i in range(model.njnt)
        if model.joint(i).name != "root"
    }
    assert actual_hinges == expected_hinges

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert np.isfinite(data.subtree_com).all()
    assert 0.35 < data.subtree_com[1, 2] < 0.90


def test_torque_model_has_explicit_symmetric_limits() -> None:
    model = mujoco.MjModel.from_xml_path(str(SIM / "baymax_torque.xml"))
    limits = {
        model.actuator(i).name: model.actuator_ctrlrange[i].copy()
        for i in range(model.nu)
    }
    for actuator, limit in {
        "L_hip_pitch_mj": 180,
        "R_hip_pitch_mj": 180,
        "L_knee_mj": 180,
        "R_knee_mj": 180,
        "L_hip_roll_mj": 120,
        "R_hip_roll_mj": 120,
        "L_ankle_mj": 60,
        "R_ankle_mj": 60,
    }.items():
        np.testing.assert_allclose(limits[actuator], [-limit, limit])


@pytest.mark.parametrize("filename", ["baymax.xml", "baymax_torque.xml"])
def test_model_can_step_without_nonfinite_state(filename: str) -> None:
    model = mujoco.MjModel.from_xml_path(str(SIM / filename))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    for _ in range(500):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all()
    assert np.isfinite(data.qvel).all()
    assert np.isfinite(data.qacc).all()
