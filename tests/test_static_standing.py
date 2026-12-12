from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco", reason="Install requirements.txt to run MuJoCo contact tests")
ROOT = Path(__file__).resolve().parents[1]


def _roll_pitch(quaternion: np.ndarray) -> tuple[float, float]:
    w, x, y, z = quaternion
    pitch = np.arctan2(2 * (w * y + x * z), 1 - 2 * (y * y + z * z))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return float(roll), float(pitch)


def test_position_model_has_only_foot_floor_contacts_and_stays_upright() -> None:
    model = mujoco.MjModel.from_xml_path(str(ROOT / "sim" / "baymax.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    data.qpos[:3] = (0.0, 0.0, 0.72)
    mujoco.mj_forward(model, data)

    def contact_pairs() -> set[tuple[str, str]]:
        pairs: set[tuple[str, str]] = set()
        for i in range(data.ncon):
            first = model.geom(data.contact[i].geom1).name
            second = model.geom(data.contact[i].geom2).name
            pairs.add(tuple(sorted((first, second))))
        return pairs

    initial_pairs = contact_pairs()
    assert data.ncon == 8
    assert initial_pairs == {
        ("L_foot_g", "floor"),
        ("R_foot_g", "floor"),
    }

    for _ in range(2000):
        data.ctrl[:] = 0.0
        mujoco.mj_step(model, data)

    roll, pitch = _roll_pitch(data.qpos[3:7])
    assert data.qpos[2] > 0.70
    assert data.subtree_com[1, 2] > 0.65
    assert abs(np.rad2deg(roll)) < 1.0
    assert abs(np.rad2deg(pitch)) < 1.0
    assert set(name for pair in contact_pairs() for name in pair) <= {
        "L_foot_g", "R_foot_g", "floor"
    }
