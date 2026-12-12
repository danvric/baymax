"""Compile and inspect the 15-DOF primary and 17-DOF experimental model variants."""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np


MODEL_SPECS = (
    ("primary 15-DOF position", "baymax.xml", 15, 22, 21, 16),
    ("primary 15-DOF torque", "baymax_torque.xml", 15, 22, 21, 16),
    ("experimental 17-DOF ankle-roll", "baymax_torque_17dof.xml", 17, 24, 23, 18),
)


def inspect_model(label: str, filename: str, expected: tuple[int, int, int, int]) -> None:
    model_path = Path(__file__).with_name(filename)
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    actual = (model.nu, model.nq, model.nv, model.njnt)
    if actual != expected:
        raise RuntimeError(
            f"{filename}: topology mismatch; expected "
            f"(nu,nq,nv,njnt)={expected}, got {actual}"
        )

    mass = float(np.sum(model.body_mass))
    com = np.asarray(data.subtree_com[1], dtype=float)
    finite_state = (
        np.all(np.isfinite(data.qpos))
        and np.all(np.isfinite(data.qvel))
        and np.all(np.isfinite(data.xpos))
        and np.all(np.isfinite(com))
    )
    if not finite_state:
        raise RuntimeError(f"{filename}: model forward pass produced non-finite state")
    if not np.isfinite(mass) or mass <= 0.0:
        raise RuntimeError(f"{filename}: invalid total body mass {mass!r}")

    helper_bodies = [
        model.body(i).name
        for i in range(1, model.nbody)
        if model.body_mass[i] <= 0.0
    ]
    print(f"=== {label} ({filename}) ===")
    print(
        f"nu={model.nu}, nq={model.nq}, nv={model.nv}, "
        f"njnt={model.njnt}, nbody={model.nbody}"
    )
    print(f"total mass kg: {mass:.3f}")
    print(f"CoM xyz m: {np.round(com, 4)}")
    print(f"mass=0 helper bodies: {helper_bodies}")
    print("forward pass: finite")


def main() -> int:
    for label, filename, nu, nq, nv, njnt in MODEL_SPECS:
        inspect_model(label, filename, (nu, nq, nv, njnt))
    print("all MuJoCo model variants passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
