"""Inspect the Baymax MuJoCo model without shadowing Python's inspect module."""
from pathlib import Path

import mujoco
import numpy as np

try:
    from .stance import load_neutral_stand
except ImportError:  # Running as: python sim/inspect_model.py
    from stance import load_neutral_stand


MODEL_PATH = Path(__file__).with_name("baymax.xml")
model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)

print("nq", model.nq, "nv", model.nv, "nbody", model.nbody, "njnt", model.njnt, "nu", model.nu)
print("total mass kg:", round(float(np.sum(model.body_mass)), 3))

# Center of mass of the robot subtree (the world body is index 0).
com = data.subtree_com[1]
print(
    "default-qpos CoM xyz:",
    np.round(com, 4),
    " CoM height z:",
    round(float(com[2]), 4),
)

neutral_data = mujoco.MjData(model)
load_neutral_stand(model, neutral_data)
neutral_com = neutral_data.subtree_com[1]
print(
    "neutral_stand CoM xyz:",
    np.round(neutral_com, 4),
    " CoM height z:",
    round(float(neutral_com[2]), 4),
)

print("\nbody masses:")
for i in range(model.nbody):
    print(f"  {model.body(i).name:14s} mass={model.body_mass[i]:.2f}")

print("\njoints:")
for i in range(model.njnt):
    axis_text = ""
    if int(model.jnt_type[i]) == int(mujoco.mjtJoint.mjJNT_HINGE):
        axis_text = f" axis={np.round(model.jnt_axis[i], 3)}"
    print(f"  {model.joint(i).name:14s} type={model.joint(i).type}{axis_text}")

# Surface any non-world bodies with zero mass. Such helper bodies should be
# intentional and documented rather than appearing silently in the model.
bad = [
    model.body(i).name
    for i in range(1, model.nbody)
    if model.body_mass[i] <= 0
]
print("\nmass=0 helper bodies:", bad)


# Check neutral-pose foot contact geometry in world coordinates.
print("\nleg kinematic chain:")
for side in ("L", "R"):
    anchors = {}
    for suffix in ("hip_pitch", "hip_roll", "knee", "ankle"):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_{suffix}")
        anchors[suffix] = data.xanchor[joint_id]
    def distance(a, b):
        return float(np.linalg.norm(anchors[a] - anchors[b]))
    print(
        f"  {side} hip pitch/roll axis separation={distance('hip_pitch','hip_roll'):.4f} m; "
        f"thigh={distance('hip_roll','knee'):.4f} m; "
        f"shin={distance('knee','ankle'):.4f} m; "
        f"ankle height={float(anchors['ankle'][2]):.4f} m"
    )

print("\nneutral foot-ground geometry:")
floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
for side in ("L", "R"):
    foot_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_g")
    shin_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_shin_g")
    foot_center_z = float(data.geom_xpos[foot_id, 2])
    foot_half_height = float(model.geom_size[foot_id, 2])
    shin_center_z = float(data.geom_xpos[shin_id, 2])
    shin_extent_z = float(model.geom_size[shin_id, 0] + model.geom_size[shin_id, 1])
    print(
        f"  {side} foot bottom={foot_center_z-foot_half_height:.4f} m, "
        f"top={foot_center_z+foot_half_height:.4f} m; "
        f"shin bottom={shin_center_z-shin_extent_z:.4f} m"
    )

contacts_with_floor = []
for i in range(data.ncon):
    contact = data.contact[i]
    if floor_id in (int(contact.geom1), int(contact.geom2)):
        other_id = int(contact.geom2 if int(contact.geom1) == floor_id else contact.geom1)
        contacts_with_floor.append(model.geom(other_id).name)
print("neutral floor contact geoms:", sorted(set(contacts_with_floor)))
