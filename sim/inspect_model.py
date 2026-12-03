"""Inspect the Baymax MuJoCo model without shadowing Python's inspect module."""
from pathlib import Path

import mujoco
import numpy as np


MODEL_PATH = Path(__file__).with_name("baymax.xml")
model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)

print("nq", model.nq, "nv", model.nv, "nbody", model.nbody, "njnt", model.njnt, "nu", model.nu)
print("total mass kg:", round(float(np.sum(model.body_mass)), 3))

# Center of mass of the robot subtree (the world body is index 0).
com = data.subtree_com[1]
print("CoM xyz:", np.round(com, 3), " CoM height z:", round(float(com[2]), 3))

print("\nbody masses:")
for i in range(model.nbody):
    print(f"  {model.body(i).name:14s} mass={model.body_mass[i]:.2f}")

print("\njoints:")
for i in range(model.njnt):
    print(f"  {model.joint(i).name:14s} type={model.joint(i).type}")

# Surface any non-world bodies with zero mass. Such helper bodies should be
# intentional and documented rather than appearing silently in the model.
bad = [
    model.body(i).name
    for i in range(1, model.nbody)
    if model.body_mass[i] <= 0
]
print("\nmass=0 helper bodies:", bad)
