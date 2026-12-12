from pathlib import Path
import mujoco, numpy as np, sys

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("baymax.xml")))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)

print("nq", model.nq, "nv", model.nv, "nbody", model.nbody, "njnt", model.njnt, "nu", model.nu)
print("total mass kg:", round(sum(model.body_mass), 3))

# center of mass (subtree)
com = data.subtree_com[1]
print("CoM xyz:", np.round(com, 3), " CoM height z:", round(com[2], 3))

print("\nbody masses:")
for i in range(model.nbody):
    print(f"  {model.body(i).name:10s} mass={model.body_mass[i]:.2f}")

print("\njoints:")
for i in range(model.njnt):
    print(f"  {model.joint(i).name:14s} type={model.joint(i).type}")

# check zero-inertia non-base bodies
bad = [model.body(i).name for i in range(1, model.nbody) if model.body_mass[i] <= 0]
print("\nmass=0 helper bodies:", bad)
