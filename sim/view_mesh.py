import numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

mesh = trimesh.load("../model/baymax_mesh.obj")
v = mesh.vertices

fig, ax = plt.subplots(1, 2, figsize=(8, 8))
# 正面 X-Z
ax[0].scatter(v[:,0], v[:,2], s=2, c="gray")
ax[0].set_title("Front (X-Z)"); ax[0].set_aspect("equal")
ax[0].set_xlim(-0.9,0.9); ax[0].set_ylim(-0.05,2.05)
# 侧面 Y-Z
ax[1].scatter(v[:,1], v[:,2], s=2, c="gray")
ax[1].set_title("Side (Y-Z)"); ax[1].set_aspect("equal")
ax[1].set_xlim(-0.7,0.7); ax[1].set_ylim(-0.05,2.05)
plt.tight_layout()
plt.savefig("../model/baymax_views.png", dpi=110)
print("saved ../model/baymax_views.png")
print("bbox:", np.round(mesh.bounds[1]-mesh.bounds[0],3))
